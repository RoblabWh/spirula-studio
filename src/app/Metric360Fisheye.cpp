#include "app/Metric360Fisheye.h"

#include "app/Metric360.h"
#include "app/gui/Subprocess.h"
#include "data/ImageProbe.h"
#include "data/Json.h"
#include "data/JsonWrite.h"
#include "i18n/Message.h"
#include "i18n/catalog/Metric360.h"
#include "sfm/map/Merge.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#if SS_HAVE_SQLITE
#include <sqlite3.h>
#endif

namespace fs = std::filesystem;

namespace app {
namespace {

namespace MM = spirula::i18n::msg::metric360;
using spirula::i18n::format;
using sfm::Mat3;
using sfm::Pose;
using sfm::Vec3;

// Candidates are every third frame (10 Hz at 29.97 fps); the look-ahead picks
// among the next three of them, so a step can move by up to ~0.3 s.
constexpr int kCandidateStride = 3;
constexpr int kLookAhead = 3;
constexpr double kGyroWindow = 0.015;   // s, either side of the frame
constexpr int kMaxFeatures = 8192;
constexpr double kMaxPointError = 4.0;  // px; points behind or beside a fisheye blow up
const char* const kVioModel = "sparse_vio/0";
const char* const kWork = "colmap";
const char* const kLensDir[2] = {"cam0", "cam1"};

// One KB4 lens in COLMAP's pixel convention (centre of the first pixel at 0.5).
struct Kb4 {
    double p[8];   // fx fy cx cy k1 k2 k3 k4
    int w = 0, h = 0;
    Mat3 R_IC{};
    Vec3 p_IC{};
};

std::vector<Kb4> readLenses(const std::string& path) {
    const JsonValue j = json_parse_file(path);
    const JsonValue* v = j.find("value0");
    if (!v || !v->find("intrinsics") || !v->find("T_imu_cam") || !v->find("resolution"))
        throw std::runtime_error(path + ": not a Basalt calibration");
    std::vector<Kb4> out;
    const auto& intr = v->find("intrinsics")->arr;
    for (size_t i = 0; i < intr.size() && i < 2; i++) {
        const JsonValue* t = intr[i].find("camera_type");
        if (!t || t->as_string() != "kb4") throw std::runtime_error(path + ": lens is not kb4");
        const JsonValue* q = intr[i].find("intrinsics");
        Kb4 l;
        static const char* keys[8] = {"fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"};
        for (int k = 0; k < 8; k++) l.p[k] = q->get_double(keys[k], 0);
        // Basalt puts pixel centres at integer coordinates, COLMAP at +0.5.
        l.p[2] += 0.5;
        l.p[3] += 0.5;
        const JsonValue& res = v->find("resolution")->arr.at(i);
        l.w = (int)res.arr.at(0).as_double();
        l.h = (int)res.arr.at(1).as_double();
        const JsonValue& T = v->find("T_imu_cam")->arr.at(i);
        l.R_IC = sfm::quaternionToRotation({T.get_double("qw", 1), T.get_double("qx", 0),
                                            T.get_double("qy", 0), T.get_double("qz", 0)});
        l.p_IC = {T.get_double("px", 0), T.get_double("py", 0), T.get_double("pz", 0)};
        out.push_back(l);
    }
    if (out.size() != 2) throw std::runtime_error(path + ": needs two lenses");
    return out;
}

Vec3 v3(const M360Vec3& a) { return {a[0], a[1], a[2]}; }

// World-from-camera of a lens at a PTS: T_W_cam = T_W_imu(t) * T_imu_cam.
Pose worldFromCam(const M360Trajectory& tj, const Kb4& l, double t) {
    M360Mat3 R;
    M360Vec3 p;
    tj.at(t, R, p);
    return {sfm::mul(R, l.R_IC), v3(p) + sfm::mul(R, l.p_IC)};
}
Pose inverse(const Pose& T) {
    const Mat3 Rt = sfm::transpose(T.R);
    return {Rt, sfm::mul(Rt, T.t) * -1.0};
}
double angleDeg(const Mat3& R) {
    const sfm::Quat q = sfm::rotationToQuaternion(R);
    return 2 * std::atan2(std::sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), std::fabs(q[0])) * 180 / M_PI;
}

// numpy's median and linear percentile.
double percentile(std::vector<double> v, double q) {
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    const double at = q / 100 * (v.size() - 1);
    const size_t lo = (size_t)std::floor(at), hi = std::min(lo + 1, v.size() - 1);
    return v[lo] + (at - lo) * (v[hi] - v[lo]);
}
std::string fixed(double v, int decimals) {
    char b[48];
    std::snprintf(b, sizeof b, "%.*f", decimals, v);
    return b;
}
std::string g17(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}
std::string imageName(int lens, long long k) {
    char b[32];
    std::snprintf(b, sizeof b, "%s/%05lld.jpg", kLensDir[lens], k);
    return b;
}
// "cam1/00675.jpg" -> lens 1, frame 675; false for any other name.
bool parseName(const std::string& name, int& lens, long long& k) {
    if (name.size() < 6 || name.compare(0, 3, "cam") != 0 || name[4] != '/') return false;
    lens = name[3] - '0';
    if (lens < 0 || lens > 1) return false;
    k = std::atoll(name.c_str() + 5);
    return true;
}

// ---- COLMAP text models ----------------------------------------------------

struct TxtImage {
    int id = 0, camera = 0;
    std::string name;
    Pose cw;   // world -> camera
};
std::vector<TxtImage> readImagesTxt(const fs::path& p) {
    std::ifstream f(p);
    if (!f) throw std::runtime_error("cannot open " + p.string());
    std::vector<TxtImage> out;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream s(line);
        TxtImage im;
        sfm::Quat q;
        if (!(s >> im.id >> q[0] >> q[1] >> q[2] >> q[3] >> im.cw.t.x >> im.cw.t.y >> im.cw.t.z >>
              im.camera >> im.name))
            continue;
        im.cw.R = sfm::quaternionToRotation(q);
        out.push_back(im);
        std::getline(f, line);   // POINTS2D[]
    }
    return out;
}
std::string poseTxt(const Pose& cw) {
    const sfm::Quat q = sfm::rotationToQuaternion(cw.R);
    std::string s;
    for (double v : {q[0], q[1], q[2], q[3], cw.t.x, cw.t.y, cw.t.z}) s += g17(v) + " ";
    s.pop_back();
    return s;
}
void writeCamerasTxt(const fs::path& p, const std::vector<Kb4>& lenses, const int ids[2]) {
    std::ofstream f(p, std::ios::trunc);
    f << "# Camera list: CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n";
    for (int i = 0; i < 2; i++) {
        f << ids[i] << " OPENCV_FISHEYE " << lenses[i].w << ' ' << lenses[i].h;
        for (double v : lenses[i].p) f << ' ' << g17(v);
        f << '\n';
    }
    if (!f) throw std::runtime_error("cannot write " + p.string());
}

int runColmap(const M360FisheyeOptions& opt, const std::string& step, const std::vector<std::string>& args) {
    std::vector<std::string> argv = gui::split_args(opt.colmap_launcher);
    argv.push_back(opt.colmap);
    argv.push_back(step);
    argv.insert(argv.end(), args.begin(), args.end());
    const fs::path work = fs::absolute(fs::path(opt.out) / kWork);
    std::ofstream log(work / (step + ".log"), std::ios::app);
    static std::atomic<bool> never{false};
    return gui::run_process(argv, work.string(), [&](const std::string& l) { log << l << '\n'; }, never);
}

std::vector<long long> readKept(const fs::path& csv) {
    std::vector<long long> ks;
    for (const M360Frame& f : m360_read_frames(csv.string())) ks.push_back(f.k);
    if (ks.empty()) throw std::runtime_error(csv.string() + ": no frames");
    return ks;
}

// ---- SQLite ---------------------------------------------------------------

#if SS_HAVE_SQLITE
class Db {
public:
    explicit Db(const fs::path& p) {
        if (sqlite3_open(p.string().c_str(), &_db) != SQLITE_OK)
            throw std::runtime_error("cannot open " + p.string());
    }
    ~Db() { sqlite3_close(_db); }
    Db(const Db&) = delete;
    Db& operator=(const Db&) = delete;
    void exec(const char* sql) {
        char* err = nullptr;
        if (sqlite3_exec(_db, sql, nullptr, nullptr, &err) != SQLITE_OK) {
            const std::string e = err ? err : "sqlite error";
            sqlite3_free(err);
            throw std::runtime_error(e);
        }
    }
    struct Stmt {
        sqlite3_stmt* s = nullptr;
        ~Stmt() { sqlite3_finalize(s); }
    };
    void prepare(Stmt& st, const char* sql) {
        if (sqlite3_prepare_v2(_db, sql, -1, &st.s, nullptr) != SQLITE_OK)
            throw std::runtime_error(sqlite3_errmsg(_db));
    }
    void done(sqlite3_stmt* s) {
        if (sqlite3_step(s) != SQLITE_DONE) throw std::runtime_error(sqlite3_errmsg(_db));
        sqlite3_reset(s);
        sqlite3_clear_bindings(s);
    }

private:
    sqlite3* _db = nullptr;
};

struct DbImage {
    int id = 0, camera = 0;
    std::string name;
};
std::vector<DbImage> dbImages(Db& db) {
    Db::Stmt st;
    db.prepare(st, "SELECT image_id, name, camera_id FROM images ORDER BY image_id");
    std::vector<DbImage> out;
    while (sqlite3_step(st.s) == SQLITE_ROW)
        out.push_back({sqlite3_column_int(st.s, 0),
                       sqlite3_column_int(st.s, 2),
                       reinterpret_cast<const char*>(sqlite3_column_text(st.s, 1))});
    return out;
}
#endif

// ---- KB4 (OPENCV_FISHEYE) -------------------------------------------------

Vec3 kb4Unproject(const double* p, double u, double v) {
    const double mx = (u - p[2]) / p[0], my = (v - p[3]) / p[1], rd = std::hypot(mx, my);
    double th = rd;
    for (int i = 0; i < 10; i++) {   // Newton on d(theta) = rd
        const double t2 = th * th;
        const double f = th * (1 + t2 * (p[4] + t2 * (p[5] + t2 * (p[6] + t2 * p[7])))) - rd;
        const double df = 1 + t2 * (3 * p[4] + t2 * (5 * p[5] + t2 * (7 * p[6] + t2 * 9 * p[7])));
        th -= f / df;
    }
    const double s = rd > 1e-12 ? std::sin(th) / rd : 1.0;
    return {mx * s, my * s, std::cos(th)};
}
bool kb4Project(const double* p, const Vec3& b, double& u, double& v) {
    const double r = std::hypot(b.x, b.y), th = std::atan2(r, b.z), t2 = th * th;
    const double d = th * (1 + t2 * (p[4] + t2 * (p[5] + t2 * (p[6] + t2 * p[7]))));
    const double s = r > 1e-12 ? d / r : 1.0;
    u = p[0] * b.x * s + p[2];
    v = p[1] * b.y * s + p[3];
    return std::isfinite(u) && std::isfinite(v);
}

// eq(n,k) summed as a balanced tree: ffmpeg's parser fails on a flat sum of
// a few hundred terms ("Cannot allocate memory").
std::string selectExpr(const std::vector<long long>& ks, size_t a, size_t b) {
    if (b - a == 1) return "eq(n\\," + std::to_string(ks[a]) + ")";
    const size_t m = a + (b - a) / 2;
    return "(" + selectExpr(ks, a, m) + "+" + selectExpr(ks, m, b) + ")";
}

// Position along the readout, 0 at the first line, and the line count.
double readoutLine(const std::string& kind, double u, double v, int w, int h, int& lines) {
    const bool cols = kind == "ROLLING_LEFT_TO_RIGHT" || kind == "ROLLING_RIGHT_TO_LEFT";
    lines = cols ? w : h;
    if (kind == "ROLLING_BOTTOM_TO_TOP") return h - v;
    if (kind == "ROLLING_RIGHT_TO_LEFT") return w - u;
    return cols ? u : v;
}

}  // namespace

// ----------------------------------------------------------------------------

std::vector<M360Shutter> m360_read_rolling_shutter(const std::string& path) {
    std::vector<M360Shutter> out;
    if (path.empty() || !fs::exists(path)) return out;
    const JsonValue j = json_parse_file(path);
    const JsonValue* lenses = j.find("lenses");
    if (!lenses || !lenses->is_array()) throw std::runtime_error(path + ": no \"lenses\"");
    static const std::set<std::string> kinds = {"ROLLING_TOP_TO_BOTTOM", "ROLLING_BOTTOM_TO_TOP",
                                                "ROLLING_LEFT_TO_RIGHT", "ROLLING_RIGHT_TO_LEFT"};
    for (const JsonValue& l : lenses->arr) {
        M360Shutter s;
        const JsonValue* k = l.find("shutter");
        s.kind = k ? k->as_string() : "";
        s.readout = l.get_double("readout_s", 0);
        if (!kinds.count(s.kind) || !(s.readout > 0))
            throw std::runtime_error(path + ": a lens without shutter/readout_s");
        out.push_back(s);
    }
    if (out.size() != 2) throw std::runtime_error(path + ": needs two lenses");
    return out;
}

bool m360_have_colmap_database() {
#if SS_HAVE_SQLITE
    return true;
#else
    return false;
#endif
}

int m360_fisheye_frames(const M360FisheyeOptions& opt, const M360Log& log) {
    const fs::path out(opt.out);
    const std::vector<Kb4> lenses = readLenses(opt.calibration);
    const M360Trajectory tj = m360_read_tum(opt.trajectory, opt.time_add);
    const JsonValue ex = json_parse_file((fs::path(opt.vio) / "export.json").string());
    const double shift = ex.get_double("t_shift_s", 10.0);
    long long frames = 0;
    if (const JsonValue* f = ex.find("frames"))
        for (const JsonValue& n : f->arr)
            frames = frames ? std::min(frames, (long long)n.as_double()) : (long long)n.as_double();

    struct Cand {
        long long k;
        Vec3 c;
        Mat3 R_cw;
        double rate = INFINITY;
    };
    std::vector<Cand> cand;
    for (long long k = 0; k < frames; k += kCandidateStride) {
        const double t = k / opt.fps;
        if (!tj.covers(t)) continue;
        const Pose wc = worldFromCam(tj, lenses[0], t);
        cand.push_back({k, wc.t, sfm::transpose(wc.R)});
    }
    if (cand.size() < 2) throw std::runtime_error("the trajectory covers fewer than two frames");

    // Motion blur follows the rotation rate: mean |gyro| around each frame, on the
    // export's IMU clock. Frame k is exposed at k / fps + t_shift + the calibration's
    // camera time offset; without it the window misses the exposure by that much.
    {
        const double cam_offset = m360_read_basalt(opt.calibration).cam_time_offset;
        std::ifstream f(fs::path(opt.vio) / "euroc" / "mav0" / "imu0" / "data.csv");
        std::vector<double> ti, wi;
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            double v[4];
            if (std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3]) != 4) continue;
            ti.push_back(v[0] * 1e-9);
            wi.push_back(std::sqrt(v[1] * v[1] + v[2] * v[2] + v[3] * v[3]));
        }
        for (Cand& c : cand) {
            const double t = c.k / opt.fps + shift + cam_offset;
            auto lo = std::lower_bound(ti.begin(), ti.end(), t - kGyroWindow);
            double s = 0;
            long n = 0;
            for (auto it = lo; it != ti.end() && *it <= t + kGyroWindow; ++it, ++n) s += wi[it - ti.begin()];
            if (n) c.rate = s / n;
        }
    }

    auto moved = [&](const Cand& a, const Cand& b) {
        return (b.c - a.c).norm() >= opt.step_m ||
               angleDeg(sfm::mul(b.R_cw, sfm::transpose(a.R_cw))) >= opt.step_deg;
    };
    std::vector<size_t> keep{0};
    for (size_t i = 1; i < cand.size();) {
        if (!moved(cand[keep.back()], cand[i])) {
            i++;
            continue;
        }
        size_t best = i;
        for (size_t j = i; j < std::min(cand.size(), i + kLookAhead); j++)
            if (cand[j].rate < cand[best].rate) best = j;
        keep.push_back(best);
        i = best + 1;
    }
    std::vector<double> kept_rate, all_rate;
    for (const Cand& c : cand) all_rate.push_back(c.rate * 180 / M_PI);
    for (size_t i : keep) kept_rate.push_back(cand[i].rate * 180 / M_PI);
    log(format(MM::fisheye_selected, {(long long)keep.size(), (long long)cand.size(),
                                      fixed(percentile(kept_rate, 50), 0), fixed(percentile(all_rate, 50), 0)}));

    // One ffmpeg per lens picks every kept frame by its index in decode order.
    std::vector<long long> ks;
    for (size_t i : keep) ks.push_back(cand[i].k);
    const std::string select = "select=" + selectExpr(ks, 0, ks.size());
    int mw = 0, mh = 0;
    if (!opt.mask.empty() && !probe_image_size(opt.mask.c_str(), &mw, &mh))
        throw std::runtime_error("cannot read " + opt.mask);
    std::vector<char> have(ks.size(), 1);
    for (int lens = 0; lens < 2; lens++) {
        const fs::path dir = out / "images" / kLensDir[lens], tmp = out / "images" / "_extract";
        fs::remove_all(tmp);
        fs::create_directories(tmp);
        fs::create_directories(dir);
        static std::atomic<bool> never{false};
        std::string last;
        const int rc = gui::run_process(
            {opt.ffmpeg, "-nostdin", "-v", "error", "-i", lens == 0 ? opt.lens10 : opt.lens00, "-map", "0:v:0",
             "-fps_mode", "passthrough", "-vf", select, "-q:v", "2", "-start_number", "0",
             (tmp / "%05d.jpg").string()},
            "", [&](const std::string& l) { last = l; }, never);
        if (rc) throw std::runtime_error("ffmpeg: " + last);
        for (size_t i = 0; i < ks.size(); i++) {
            char src[32];
            std::snprintf(src, sizeof src, "%05zu.jpg", i);
            if (!fs::exists(tmp / src)) {
                have[i] = 0;
                continue;
            }
            const fs::path dst = out / "images" / imageName(lens, ks[i]);
            fs::rename(tmp / src, dst);
            if (opt.mask.empty()) continue;
            int w = 0, h = 0;
            if (!probe_image_size(dst.string().c_str(), &w, &h) || w != mw || h != mh)
                throw std::runtime_error(format(MM::err_mask_size, {opt.mask, dst.string()}));
            const fs::path m = out / "masks" / (imageName(lens, ks[i]) + ".png");
            fs::create_directories(m.parent_path());
            fs::copy_file(opt.mask, m, fs::copy_options::overwrite_existing);
        }
        fs::remove_all(tmp);
    }
    std::ofstream csv(out / "frames.csv", std::ios::trunc);
    csv << "k,name,t_pts\n";
    csv.precision(9);
    long long n = 0;
    for (size_t i = 0; i < ks.size(); i++) {
        if (!have[i]) continue;
        char name[32];
        std::snprintf(name, sizeof name, "%05lld.jpg", ks[i]);
        csv << ks[i] << ',' << name << ',' << ks[i] / opt.fps << '\n';
        n++;
    }
    if (!csv) throw std::runtime_error("cannot write frames.csv");
    return (int)n;
}

int m360_fisheye_vio_model(const M360FisheyeOptions& opt, const M360Log& log) {
    const fs::path out(opt.out), model = out / kVioModel;
    const std::vector<Kb4> lenses = readLenses(opt.calibration);
    const M360Trajectory tj = m360_read_tum(opt.trajectory, opt.time_add);
    const std::vector<long long> ks = readKept(out / "frames.csv");
    fs::create_directories(model);
    const int ids[2] = {1, 2};
    writeCamerasTxt(model / "cameras.txt", lenses, ids);
    std::ofstream im(model / "images.txt", std::ios::trunc);
    im << "# Image list: IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME / POINTS2D[]\n";
    int id = 0;
    double path = 0;
    Vec3 last{};
    for (size_t i = 0; i < ks.size(); i++)
        for (int lens = 0; lens < 2; lens++) {
            const Pose wc = worldFromCam(tj, lenses[lens], ks[i] / opt.fps);
            im << ++id << ' ' << poseTxt(inverse(wc)) << ' ' << ids[lens] << ' ' << imageName(lens, ks[i]) << "\n\n";
            if (lens == 0) {
                if (i) path += (wc.t - last).norm();
                last = wc.t;
            }
        }
    std::ofstream(model / "points3D.txt", std::ios::trunc);
    if (!im) throw std::runtime_error("cannot write " + (model / "images.txt").string());
    log(format(MM::posed, {(long long)ks.size(), fixed(path, 1)}));
    return id;
}

int m360_colmap_features(const M360FisheyeOptions& opt, const M360Log& log) {
#if !SS_HAVE_SQLITE
    (void)opt;
    (void)log;
    throw std::runtime_error(MM::err_no_sqlite.get());
#else
    const fs::path out = fs::absolute(opt.out), work = out / kWork, db_path = work / "database.db";
    fs::create_directories(work);
    for (const char* stale : {"database.db", "pairs.txt", "matched", "init", "tri0", "ba0", "tri1", "ba1", "tri2", "ba2"})
        fs::remove_all(work / stale);
    std::vector<std::string> args{"--database_path", db_path.string(), "--image_path", (out / "images").string(),
                                  "--ImageReader.camera_model", "OPENCV_FISHEYE",
                                  "--ImageReader.single_camera_per_folder", "1",
                                  "--SiftExtraction.max_num_features", std::to_string(kMaxFeatures),
                                  "--SiftExtraction.peak_threshold", "0.004"};
    if (fs::is_directory(out / "masks"))
        args.insert(args.end(), {"--ImageReader.mask_path", (out / "masks").string()});
    if (const int rc = runColmap(opt, "feature_extractor", args)) return rc;

    const std::vector<Kb4> lenses = readLenses(opt.calibration);
    const M360Trajectory tj = m360_read_tum(opt.trajectory, opt.time_add);
    Db db(db_path);
    const std::vector<DbImage> images = dbImages(db);
    db.exec("BEGIN");

    // Each keypoint moves to where it would be at the middle row's time, by the
    // rotation Basalt saw over the readout; the translation in ~22 ms is neglected.
    if (opt.shutter.size() == 2) {
        Db::Stmt rd, wr;
        db.prepare(rd, "SELECT rows, cols, data FROM keypoints WHERE image_id=?");
        db.prepare(wr, "UPDATE keypoints SET data=? WHERE image_id=?");
        std::vector<double> shifts;
        for (const DbImage& im : images) {
            int lens;
            long long k;
            if (!parseName(im.name, lens, k)) continue;
            sqlite3_bind_int(rd.s, 1, im.id);
            if (sqlite3_step(rd.s) != SQLITE_ROW) {
                sqlite3_reset(rd.s);
                continue;
            }
            const int rows = sqlite3_column_int(rd.s, 0), cols = sqlite3_column_int(rd.s, 1);
            std::vector<float> kp((size_t)rows * cols);
            if (rows && cols >= 2 && sqlite3_column_bytes(rd.s, 2) == (int)(kp.size() * sizeof(float)))
                std::memcpy(kp.data(), sqlite3_column_blob(rd.s, 2), kp.size() * sizeof(float));
            else
                kp.clear();
            sqlite3_reset(rd.s);
            if (kp.empty()) continue;
            const Kb4& L = lenses[lens];
            const M360Shutter& S = opt.shutter[lens];
            const double t_mid = k / opt.fps;
            const Mat3 R_mid_t = sfm::transpose(worldFromCam(tj, L, t_mid).R);
            for (int r = 0; r < rows; r++) {
                float* x = &kp[(size_t)r * cols];
                int lines = 0;
                const double s = readoutLine(S.kind, x[0], x[1], L.w, L.h, lines);
                const double t_row = t_mid + (s - lines / 2.0) * (S.readout / lines);
                const Mat3 M = sfm::mul(R_mid_t, worldFromCam(tj, L, t_row).R);   // mid <- row
                double u, v;
                if (!kb4Project(L.p, sfm::mul(M, kb4Unproject(L.p, x[0], x[1])), u, v)) continue;
                shifts.push_back(std::hypot(u - x[0], v - x[1]));
                x[0] = (float)u;
                x[1] = (float)v;
            }
            sqlite3_bind_blob(wr.s, 1, kp.data(), (int)(kp.size() * sizeof(float)), SQLITE_TRANSIENT);
            sqlite3_bind_int(wr.s, 2, im.id);
            db.done(wr.s);
        }
        log(format(MM::rs_keypoints, {(long long)images.size(), (long long)shifts.size(),
                                      fixed(percentile(shifts, 50), 2), fixed(percentile(shifts, 90), 2),
                                      fixed(shifts.empty() ? 0.0 : *std::max_element(shifts.begin(), shifts.end()), 1)}));
    }

    // The calibrated lenses, as a given prior (source 1): without it COLMAP 4
    // marks fisheye pairs degenerate.
    int cam_of[2] = {-1, -1};
    for (const DbImage& im : images) {
        int lens;
        long long k;
        if (!parseName(im.name, lens, k)) continue;
        if (cam_of[lens] >= 0 && cam_of[lens] != im.camera)
            throw std::runtime_error("database: more than one camera for " + std::string(kLensDir[lens]));
        cam_of[lens] = im.camera;
    }
    if (cam_of[0] < 0 || cam_of[1] < 0) throw std::runtime_error("database: a lens has no images");
    {
        Db::Stmt up;
        db.prepare(up, "UPDATE cameras SET model=5, width=?, height=?, params=?, source=1 WHERE camera_id=?");
        for (int lens = 0; lens < 2; lens++) {
            sqlite3_bind_int(up.s, 1, lenses[lens].w);
            sqlite3_bind_int(up.s, 2, lenses[lens].h);
            sqlite3_bind_blob(up.s, 3, lenses[lens].p, sizeof lenses[lens].p, SQLITE_TRANSIENT);
            sqlite3_bind_int(up.s, 4, cam_of[lens]);
            db.done(up.s);
        }
    }
    db.exec("COMMIT");

    // init/: the trajectory's poses under the database's ids.
    std::map<std::string, Pose> vio;
    for (const TxtImage& im : readImagesTxt(out / kVioModel / "images.txt")) vio[im.name] = im.cw;
    fs::create_directories(work / "init");
    writeCamerasTxt(work / "init" / "cameras.txt", lenses, cam_of);
    {
        std::ofstream f(work / "init" / "images.txt", std::ios::trunc);
        for (const DbImage& im : images) {
            auto it = vio.find(im.name);
            if (it == vio.end()) throw std::runtime_error("database image not in the trajectory model: " + im.name);
            f << im.id << ' ' << poseTxt(it->second) << ' ' << im.camera << ' ' << im.name << "\n\n";
        }
        std::ofstream(work / "init" / "points3D.txt", std::ios::trunc);
    }

    // Pairs: the same lens at growing steps along the kept frames, the other
    // lens around the same time, and revisits (near in space, far in time).
    std::vector<std::string> seq[2];
    for (const auto& kv : vio) {
        int lens;
        long long k;
        if (parseName(kv.first, lens, k)) seq[lens].push_back(kv.first);
    }
    auto frameOf = [](const std::string& n) { return std::atoll(n.c_str() + 5); };
    std::set<std::pair<std::string, std::string>> pairs;
    auto add = [&](const std::string& a, const std::string& b) {
        if (a != b) pairs.insert(a < b ? std::make_pair(a, b) : std::make_pair(b, a));
    };
    for (int lens = 0; lens < 2; lens++) {
        const auto& mine = seq[lens];
        const auto& other = seq[1 - lens];
        for (size_t i = 0; i < mine.size(); i++) {
            for (int step : {1, 2, 3, 4, 5, 6, 8, 10, 13, 16, 20})
                if (i + step < mine.size()) add(mine[i], mine[i + step]);
            if (other.empty()) continue;
            const long long k = frameOf(mine[i]);
            size_t j = 0;
            for (size_t m = 1; m < other.size(); m++)
                if (std::llabs(frameOf(other[m]) - k) < std::llabs(frameOf(other[j]) - k)) j = m;
            for (int step : {-4, -2, -1, 0, 1, 2, 4})
                if ((long)j + step >= 0 && (long)j + step < (long)other.size()) add(mine[i], other[j + step]);
        }
    }
    std::vector<std::string> names;
    std::vector<Vec3> centre;
    for (const auto& kv : vio) {
        names.push_back(kv.first);
        centre.push_back(sfm::cameraCenter(kv.second));
    }
    for (size_t i = 0; i < names.size(); i++) {
        int nth = 0;
        for (size_t j = 0; j < names.size(); j++)
            if ((centre[j] - centre[i]).norm() < 0.75 && std::llabs(frameOf(names[j]) - frameOf(names[i])) > 90 &&
                nth++ % 4 == 0)
                add(names[i], names[j]);
    }
    std::ofstream pf(work / "pairs.txt", std::ios::trunc);
    for (const auto& p : pairs) pf << p.first << ' ' << p.second << '\n';
    if (!pf) throw std::runtime_error("cannot write pairs.txt");
    log(format(MM::colmap_database, {(long long)images.size(), (long long)pairs.size()}));
    return 0;
#endif
}

int m360_colmap_match(const M360FisheyeOptions& opt, const M360Log&) {
    const fs::path work = fs::absolute(fs::path(opt.out) / kWork);
    const int rc = runColmap(opt, "matches_importer",
                             {"--database_path", (work / "database.db").string(), "--match_list_path",
                              (work / "pairs.txt").string(), "--match_type", "pairs"});
    if (!rc) std::ofstream(work / "matched", std::ios::trunc);
    return rc;
}

int m360_colmap_refine(const M360FisheyeOptions& opt, const M360Log&) {
    const fs::path out = fs::absolute(opt.out), work = out / kWork;
    const std::vector<std::string> ba_fixed{
        "--BundleAdjustment.refine_focal_length", "0", "--BundleAdjustment.refine_principal_point", "0",
        "--BundleAdjustment.refine_extra_params", "0", "--BundleAdjustment.refine_sensor_from_rig", "0"};
    const std::vector<std::string> tri_fixed{
        "--refine_intrinsics", "0", "--Mapper.ba_refine_focal_length", "0", "--Mapper.ba_refine_extra_params", "0",
        "--Mapper.ba_refine_sensor_from_rig", "0"};
    // Round 0 triangulates against the trajectory's poses, which can be off by
    // many pixels; later rounds use COLMAP's default thresholds.
    const std::vector<std::string> loose{
        "--Mapper.tri_create_max_angle_error", "4", "--Mapper.tri_continue_max_angle_error", "4",
        "--Mapper.tri_merge_max_reproj_error", "12", "--Mapper.tri_complete_max_reproj_error", "12",
        "--Mapper.filter_max_reproj_error", "12", "--Mapper.filter_min_tri_angle", "1"};
    fs::path prev = work / "init";
    for (int round = 0; round < 3; round++) {
        const fs::path tri = work / ("tri" + std::to_string(round)), ba = work / ("ba" + std::to_string(round));
        fs::create_directories(tri);
        fs::create_directories(ba);
        std::vector<std::string> a{"--database_path", (work / "database.db").string(), "--image_path",
                                   (out / "images").string(), "--input_path", prev.string(), "--output_path",
                                   tri.string()};
        a.insert(a.end(), tri_fixed.begin(), tri_fixed.end());
        if (round == 0) a.insert(a.end(), loose.begin(), loose.end());
        if (const int rc = runColmap(opt, "point_triangulator", a)) return rc;
        a = {"--input_path", tri.string(), "--output_path", ba.string()};
        a.insert(a.end(), ba_fixed.begin(), ba_fixed.end());
        if (const int rc = runColmap(opt, "bundle_adjuster", a)) return rc;
        if (const int rc = runColmap(opt, "model_converter", {"--input_path", ba.string(), "--output_path",
                                                              ba.string(), "--output_type", "TXT"}))
            return rc;
        prev = ba;
    }
    return 0;
}

int m360_fisheye_export(const M360FisheyeOptions& opt, const M360Log& log) {
    const fs::path out(opt.out), model = out / kWork / "ba2", dst = out / "sparse" / "0";
    const std::vector<Kb4> lenses = readLenses(opt.calibration);
    const M360Trajectory tj = m360_read_tum(opt.trajectory, opt.time_add);
    std::map<std::string, Pose> vio;
    for (const TxtImage& im : readImagesTxt(out / kVioModel / "images.txt")) vio[im.name] = im.cw;
    std::vector<TxtImage> ref = readImagesTxt(model / "images.txt");
    if (ref.empty()) throw std::runtime_error(format(MM::err_missing, {(model / "images.txt").string()}));
    std::sort(ref.begin(), ref.end(), [](const TxtImage& a, const TxtImage& b) { return a.name < b.name; });
    std::vector<Vec3> c_ref, c_vio;
    for (const TxtImage& im : ref) {
        auto it = vio.find(im.name);
        if (it == vio.end()) throw std::runtime_error("refined image not in the trajectory model: " + im.name);
        c_ref.push_back(sfm::cameraCenter(im.cw));
        c_vio.push_back(sfm::cameraCenter(it->second));
    }
    // The refined model onto the trajectory's camera centres: keeps the metric VIO world.
    sfm::Sim3 S;
    if (!sfm::estimateSim3(c_ref, c_vio, S)) throw std::runtime_error("cannot align the refined model");

    fs::create_directories(dst);
    const int ids[2] = {1, 2};
    writeCamerasTxt(dst / "cameras.txt", lenses, ids);
    std::vector<double> moved, turned;
    std::vector<std::pair<std::string, Pose>> posed;
    {
        std::ofstream f(dst / "images.txt", std::ios::trunc);
        f << "# Image list: IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME / POINTS2D[]\n";
        int id = 0;
        for (size_t i = 0; i < ref.size(); i++) {
            int lens;
            long long k;
            if (!parseName(ref[i].name, lens, k)) continue;
            const Mat3 R_cw = sfm::mul(ref[i].cw.R, sfm::transpose(S.R));
            const Vec3 c_w = sfm::transformPoint(S, c_ref[i]);
            const Pose cw{R_cw, sfm::mul(R_cw, c_w) * -1.0};
            moved.push_back(100 * (c_w - c_vio[i]).norm());
            turned.push_back(angleDeg(sfm::mul(R_cw, sfm::transpose(vio[ref[i].name].R))));
            f << ++id << ' ' << poseTxt(cw) << ' ' << ids[lens] << ' ' << ref[i].name << "\n\n";
            posed.emplace_back(ref[i].name, cw);
        }
        if (!f) throw std::runtime_error("cannot write " + (dst / "images.txt").string());
    }
    long long n_pts = 0;
    {
        std::ifstream in(model / "points3D.txt");
        std::ofstream f(dst / "points3D.txt", std::ios::trunc);
        f << "# 3D point list: POINT3D_ID, X, Y, Z, R, G, B, ERROR\n";
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream s(line);
            long long id;
            Vec3 X;
            int r, g, b;
            std::string err;
            if (!(s >> id >> X.x >> X.y >> X.z >> r >> g >> b >> err) || std::atof(err.c_str()) > kMaxPointError)
                continue;
            const Vec3 W = sfm::transformPoint(S, X);
            char buf[160];
            std::snprintf(buf, sizeof buf, "%lld %.5f %.5f %.5f %d %d %d %s\n", id, W.x, W.y, W.z, r, g, b, err.c_str());
            f << buf;
            n_pts++;
        }
    }
    log(format(MM::fisheye_registered, {(long long)posed.size(), (long long)vio.size(), fixed(S.scale, 4)}));
    log(format(MM::fisheye_pose_change,
               {fixed(percentile(moved, 50), 1), fixed(percentile(moved, 90), 1),
                fixed(*std::max_element(moved.begin(), moved.end()), 1), fixed(percentile(turned, 50), 2),
                fixed(*std::max_element(turned.begin(), turned.end()), 2)}));
    log(format(MM::refined, {(long long)posed.size(), (long long)vio.size(), n_pts, fixed(percentile(moved, 50), 1)}));

    // Each refined pose is the middle row's; the first and last rows are
    // readout/2 earlier and later, moved by the motion Basalt saw meanwhile.
    if (opt.shutter.size() == 2) {
        std::ofstream f(dst / "rolling_shutter.txt", std::ios::trunc);
        f << "# NAME SHUTTER  first row: QW QX QY QZ TX TY TZ  last row: QW QX QY QZ TX TY TZ (world-to-camera)\n";
        long long n = 0, outside = 0;
        auto fmt = [](const Pose& P) {
            sfm::Quat q = sfm::rotationToQuaternion(P.R);
            if (q[0] < 0)
                for (double& v : q) v = -v;
            std::string s;
            char b[32];
            for (double v : {q[0], q[1], q[2], q[3], P.t.x, P.t.y, P.t.z}) {
                std::snprintf(b, sizeof b, " %.9g", v);
                s += b;
            }
            return s;
        };
        for (const auto& [name, cw] : posed) {
            int lens;
            long long k;
            parseName(name, lens, k);
            const M360Shutter& sh = opt.shutter[lens];
            const double tm = k / opt.fps, ts = tm - sh.readout / 2, te = tm + sh.readout / 2;
            if (!tj.covers(ts) || !tj.covers(te)) {
                outside++;
                continue;
            }
            const Pose mid = worldFromCam(tj, lenses[lens], tm);
            const Pose first = sfm::composePose(inverse(worldFromCam(tj, lenses[lens], ts)), sfm::composePose(mid, cw));
            const Pose last = sfm::composePose(inverse(worldFromCam(tj, lenses[lens], te)), sfm::composePose(mid, cw));
            f << name << ' ' << sh.kind << fmt(first) << fmt(last) << '\n';
            n++;
        }
        if (!f) throw std::runtime_error("cannot write rolling_shutter.txt");
        log(format(MM::rs_sidecar, {n, fixed(opt.shutter[0].readout * 1e3, 3), fixed(opt.shutter[1].readout * 1e3, 3),
                                    outside}));
    }

    // transforms.json: the same poses for whoever reads nerfstudio (OpenGL
    // camera-to-world); training reads sparse/0.
    JsonWriter jw;
    jw.object();
    jw.key("frames").array();
    for (const auto& [name, cw] : posed) {
        int lens;
        long long k;
        parseName(name, lens, k);
        const Kb4& L = lenses[lens];
        const Pose wc = inverse(cw);
        std::ostringstream m;
        m << "[";
        for (int r = 0; r < 3; r++) {
            const double gl[3] = {wc.R[3 * r], -wc.R[3 * r + 1], -wc.R[3 * r + 2]};
            m << "[" << json_number_exact(gl[0]) << ", " << json_number_exact(gl[1]) << ", "
              << json_number_exact(gl[2]) << ", " << json_number_exact((&wc.t.x)[r]) << "], ";
        }
        m << "[0, 0, 0, 1]]";
        jw.object();
        jw.field("file_path", "images/" + name);
        if (fs::exists(out / "masks" / (name + ".png"))) jw.field("mask_path", "masks/" + name + ".png");
        jw.field("camera_model", "OPENCV_FISHEYE");
        jw.field("w", (long long)L.w);
        jw.field("h", (long long)L.h);
        static const char* keys[8] = {"fl_x", "fl_y", "cx", "cy", "k1", "k2", "k3", "k4"};
        for (int i = 0; i < 8; i++) jw.field_raw(keys[i], json_number_exact(L.p[i]));
        jw.field_raw("transform_matrix", m.str());
        jw.field_raw("time_s", json_number_exact(k / opt.fps));
        jw.field("source_frame", k);
        jw.end();
    }
    jw.end();
    jw.end();
    std::ofstream t(out / "transforms.json", std::ios::trunc);
    t << jw.str();
    if (!t) throw std::runtime_error("cannot write transforms.json");
    return (int)posed.size();
}

}  // namespace app
