#include "app/Metric360.h"

#include "app/E57Dataset.h"
#include "data/ImageProbe.h"
#include "data/Json.h"
#include "data/JsonWrite.h"
#include "data/SparseEdit.h"
#include "external/stb_image.h"
#include "i18n/Message.h"
#include "i18n/catalog/Metric360.h"
#include "sfm/core/Model.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace fs = std::filesystem;
namespace MM = spirula::i18n::msg::metric360;
using spirula::i18n::format;

namespace app {
namespace {

M360Mat3 mul(const M360Mat3& a, const M360Mat3& b) {
    M360Mat3 r{};
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++) r[3 * i + j] += a[3 * i + k] * b[3 * k + j];
    return r;
}
M360Vec3 mul(const M360Mat3& a, const M360Vec3& v) {
    return {a[0] * v[0] + a[1] * v[1] + a[2] * v[2], a[3] * v[0] + a[4] * v[1] + a[5] * v[2],
            a[6] * v[0] + a[7] * v[1] + a[8] * v[2]};
}
M360Mat3 tr(const M360Mat3& a) {
    return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]};
}
M360Vec3 add(const M360Vec3& a, const M360Vec3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
M360Vec3 sub(const M360Vec3& a, const M360Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double norm(const M360Vec3& a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

// Quaternion (x y z w) <-> rotation matrix.
M360Mat3 quatToMat(const std::array<double, 4>& q0) {
    double n = std::sqrt(q0[0] * q0[0] + q0[1] * q0[1] + q0[2] * q0[2] + q0[3] * q0[3]);
    const double x = q0[0] / n, y = q0[1] / n, z = q0[2] / n, w = q0[3] / n;
    return {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
            2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
            2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)};
}
std::array<double, 4> matToQuat(const M360Mat3& m) {
    std::array<double, 4> q;
    const double t = m[0] + m[4] + m[8];
    if (t > 0) {
        const double s = std::sqrt(t + 1.0) * 2;
        q = {(m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s, 0.25 * s};
    } else if (m[0] > m[4] && m[0] > m[8]) {
        const double s = std::sqrt(1.0 + m[0] - m[4] - m[8]) * 2;
        q = {0.25 * s, (m[1] + m[3]) / s, (m[2] + m[6]) / s, (m[7] - m[5]) / s};
    } else if (m[4] > m[8]) {
        const double s = std::sqrt(1.0 + m[4] - m[0] - m[8]) * 2;
        q = {(m[1] + m[3]) / s, 0.25 * s, (m[5] + m[7]) / s, (m[2] - m[6]) / s};
    } else {
        const double s = std::sqrt(1.0 + m[8] - m[0] - m[4]) * 2;
        q = {(m[2] + m[6]) / s, (m[5] + m[7]) / s, 0.25 * s, (m[3] - m[1]) / s};
    }
    return q;
}

// Sign-aligned average, then normalised: rotations a few degrees apart.
M360Mat3 meanRotation(const std::vector<M360Mat3>& Rs) {
    std::array<double, 4> acc{0, 0, 0, 0}, ref = matToQuat(Rs.front());
    for (const M360Mat3& R : Rs) {
        std::array<double, 4> q = matToQuat(R);
        const double d = q[0] * ref[0] + q[1] * ref[1] + q[2] * ref[2] + q[3] * ref[3];
        for (int i = 0; i < 4; i++) acc[i] += d < 0 ? -q[i] : q[i];
    }
    return quatToMat(acc);
}

// OpenCV camera frame <-> nerfstudio's OpenGL camera-to-world.
const M360Mat3 kCvToGl{1, 0, 0, 0, -1, 0, 0, 0, -1};

M360Mat3 readMat3(const JsonValue* v) {
    M360Mat3 m{};
    if (!v || !v->is_array() || v->arr.size() != 3) throw std::runtime_error("bad 3x3 matrix");
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[3 * i + j] = v->arr[i].arr.at(j).as_double();
    return m;
}

struct Posed {
    std::string file;   // images/<name>
    double t = 0;
    long long k = 0;
    M360Mat3 R_wc{};    // OpenCV camera -> world
    M360Vec3 c{};
};

std::string matrixJson(const M360Mat3& R_wc, const M360Vec3& c) {
    const M360Mat3 G = mul(R_wc, kCvToGl);
    std::ostringstream s;
    s << "[";
    for (int i = 0; i < 3; i++)
        s << "[" << json_number_exact(G[3 * i]) << ", " << json_number_exact(G[3 * i + 1]) << ", "
          << json_number_exact(G[3 * i + 2]) << ", " << json_number_exact(c[i]) << "], ";
    s << "[0, 0, 0, 1]]";
    return s.str();
}

void writeTransforms(const fs::path& path, const std::vector<Posed>& frames, int w, int h,
                     const std::string& ply) {
    JsonWriter jw;
    jw.object();
    jw.field("camera_model", "EQUIRECTANGULAR");
    jw.field("w", (long long)w);
    jw.field("h", (long long)h);
    jw.field_raw("fl_x", json_number_exact(w / (2 * M_PI)));
    jw.field_raw("fl_y", json_number_exact(w / (2 * M_PI)));
    jw.field_raw("cx", json_number_exact(w / 2.0));
    jw.field_raw("cy", json_number_exact(h / 2.0));
    if (!ply.empty()) jw.field("ply_file_path", ply);
    jw.key("frames").array();
    for (const Posed& f : frames) {
        jw.object();
        jw.field("file_path", f.file);
        jw.field_raw("transform_matrix", matrixJson(f.R_wc, f.c));
        jw.field_raw("time_s", json_number_exact(f.t));
        jw.field("source_frame", f.k);
        jw.end();
    }
    jw.end();
    jw.end();
    std::ofstream o(path, std::ios::trunc);
    o << jw.str();
    if (!o) throw std::runtime_error("cannot write " + path.string());
}

std::vector<Posed> readTransforms(const fs::path& path, int& w, int& h, std::string* ply = nullptr) {
    const JsonValue j = json_parse_file(path.string());
    w = (int)j.get_double("w", 0);
    h = (int)j.get_double("h", 0);
    if (ply) *ply = j.find("ply_file_path") ? j.find("ply_file_path")->as_string() : "";
    std::vector<Posed> out;
    const JsonValue* fr = j.find("frames");
    if (!fr) throw std::runtime_error(path.string() + ": no frames");
    for (const JsonValue& f : fr->arr) {
        Posed p;
        p.file = f.find("file_path")->as_string();
        p.t = f.get_double("time_s", 0);
        p.k = (long long)f.get_double("source_frame", 0);
        const JsonValue* T = f.find("transform_matrix");
        M360Mat3 G;
        for (int i = 0; i < 3; i++) {
            for (int c = 0; c < 3; c++) G[3 * i + c] = T->arr[i].arr[c].as_double();
            p.c[i] = T->arr[i].arr[3].as_double();
        }
        p.R_wc = mul(G, kCvToGl);
        out.push_back(p);
    }
    return out;
}

// Equirect pixel centre <-> unit bearing, OpenCV axes: azimuth from +z toward
// +x, elevation toward -y (sfm/core/Camera.h, Equirect).
M360Vec3 eqBearing(double u, double v, int w, int h) {
    const double lon = (u + 0.5) / w * 2 * M_PI - M_PI, lat = M_PI / 2 - (v + 0.5) / h * M_PI;
    return {std::cos(lat) * std::sin(lon), -std::sin(lat), std::cos(lat) * std::cos(lon)};
}
bool eqPixel(const M360Vec3& d, int w, int h, int& u, int& v) {
    const double lon = std::atan2(d[0], d[2]), lat = std::atan2(-d[1], std::hypot(d[0], d[2]));
    u = (int)std::floor((lon + M_PI) / (2 * M_PI) * w);
    v = (int)std::floor((M_PI / 2 - lat) / M_PI * h);
    if (u >= w) u -= w;
    return u >= 0 && v >= 0 && v < h;
}

std::string fixed(double v, int decimals) {
    char b[48];
    std::snprintf(b, sizeof b, "%.*f", decimals, v);
    return b;
}

double median(std::vector<double> v) {
    if (v.empty()) return NAN;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

}  // namespace

// ----------------------------------------------------------------------------

M360Calibration m360_read_basalt(const std::string& path) {
    const JsonValue j = json_parse_file(path);
    const JsonValue* v = j.find("value0");
    if (!v || !v->find("T_imu_cam")) throw std::runtime_error(path + ": not a Basalt calibration");
    M360Calibration c;
    for (const JsonValue& T : v->find("T_imu_cam")->arr) {
        M360Lens l;
        l.R_IC = quatToMat({T.get_double("qx", 0), T.get_double("qy", 0), T.get_double("qz", 0),
                            T.get_double("qw", 1)});
        l.p_IC = {T.get_double("px", 0), T.get_double("py", 0), T.get_double("pz", 0)};
        c.lenses.push_back(l);
    }
    c.cam_time_offset = v->get_double("cam_time_offset_ns", 0) * 1e-9;
    if (c.lenses.empty()) throw std::runtime_error(path + ": no cameras");
    return c;
}

M360Trajectory m360_read_tum(const std::string& path, double time_add) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open " + path);
    M360Trajectory tj;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream s(line);
        double t;
        M360Vec3 p;
        std::array<double, 4> q;
        if (!(s >> t >> p[0] >> p[1] >> p[2] >> q[0] >> q[1] >> q[2] >> q[3])) continue;
        t -= time_add;
        if (!tj.t.empty() && t <= tj.t.back() + 1e-6) continue;
        tj.t.push_back(t);
        tj.p.push_back(p);
        tj.q.push_back(q);
    }
    if (tj.t.size() < 2) throw std::runtime_error(path + ": fewer than two poses");
    return tj;
}

void M360Trajectory::at(double tq, M360Mat3& R, M360Vec3& p_out) const {
    tq = std::clamp(tq, t.front(), t.back());
    size_t i = std::upper_bound(t.begin(), t.end(), tq) - t.begin();
    i = std::clamp<size_t>(i, 1, t.size() - 1);
    const double a = (tq - t[i - 1]) / (t[i] - t[i - 1]);
    for (int k = 0; k < 3; k++) p_out[k] = p[i - 1][k] + a * (p[i][k] - p[i - 1][k]);
    std::array<double, 4> q0 = q[i - 1], q1 = q[i];
    double d = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
    if (d < 0) {
        for (double& v : q1) v = -v;
        d = -d;
    }
    double w0 = 1 - a, w1 = a;
    if (d < 0.9995) {
        const double th = std::acos(d), s = std::sin(th);
        w0 = std::sin((1 - a) * th) / s;
        w1 = std::sin(a * th) / s;
    }
    std::array<double, 4> qi;
    for (int k = 0; k < 4; k++) qi[k] = w0 * q0[k] + w1 * q1[k];
    R = quatToMat(qi);
}

std::vector<M360Frame> m360_read_frames(const std::string& csv) {
    std::ifstream f(csv);
    if (!f) throw std::runtime_error("cannot open " + csv);
    std::vector<M360Frame> out;
    std::string line;
    std::getline(f, line);   // header k,name,t_pts[,...]
    while (std::getline(f, line)) {
        std::istringstream s(line);
        std::string k, name, t;
        if (!std::getline(s, k, ',') || !std::getline(s, name, ',') || !std::getline(s, t, ','))
            continue;
        out.push_back({std::stoll(k), name, std::stod(t)});
    }
    return out;
}

int m360_write_vio_poses(const M360PoseOptions& opt, const std::function<void(const std::string&)>& log) {
    const fs::path out(opt.out);
    const M360Calibration cal = m360_read_basalt(opt.calibration);
    const M360Trajectory tj = m360_read_tum(opt.trajectory, opt.time_add);
    const JsonValue ex = json_parse_file((out / "eq_extrinsic.json").string());
    const M360Mat3 R_EI = readMat3(ex.find("R_EI"));
    // The sphere's centre: midway between the lens centres.
    M360Vec3 p_IE{0, 0, 0};
    for (const M360Lens& l : cal.lenses)
        for (int k = 0; k < 3; k++) p_IE[k] += l.p_IC[k] / cal.lenses.size();
    std::vector<Posed> frames;
    int w = 0, h = 0;
    for (const M360Frame& fr : m360_read_frames((out / "frames.csv").string())) {
        if (!tj.covers(fr.t) || !fs::exists(out / "images" / fr.name)) continue;
        if (!w && !::probe_image_size((out / "images" / fr.name).string().c_str(), &w, &h))
            throw std::runtime_error("cannot read " + (out / "images" / fr.name).string());
        M360Mat3 R_WI;
        M360Vec3 p_WI;
        tj.at(fr.t, R_WI, p_WI);
        Posed p;
        p.file = "images/" + fr.name;
        p.t = fr.t;
        p.k = fr.k;
        p.R_wc = mul(R_WI, tr(R_EI));
        p.c = add(p_WI, mul(R_WI, p_IE));
        frames.push_back(p);
    }
    if (frames.size() < 2) throw std::runtime_error("the trajectory covers fewer than two keyframes");
    writeTransforms(out / "transforms_vio.json", frames, w, h, "");
    std::ofstream ip(out / "init_poses.txt", std::ios::trunc);
    ip.precision(10);
    for (const Posed& p : frames) {
        const M360Mat3 R_cw = tr(p.R_wc);
        const M360Vec3 t = mul(R_cw, M360Vec3{-p.c[0], -p.c[1], -p.c[2]});
        const std::array<double, 4> q = matToQuat(R_cw);
        ip << fs::path(p.file).filename().string() << ' ' << q[3] << ' ' << q[0] << ' ' << q[1]
           << ' ' << q[2] << ' ' << t[0] << ' ' << t[1] << ' ' << t[2] << '\n';
    }
    double path = 0;
    for (size_t i = 1; i < frames.size(); i++) path += norm(sub(frames[i].c, frames[i - 1].c));
    log(format(MM::posed, {(long long)frames.size(), fixed(path, 1)}));
    return (int)frames.size();
}

int m360_write_ba_poses(const std::string& out_s, const std::function<void(const std::string&)>& log) {
    const fs::path out(out_s);
    int w = 0, h = 0;
    std::vector<Posed> vio = readTransforms(out / "transforms_vio.json", w, h);
    const sfm::Reconstruction rec = sfm::Reconstruction::readBinary((out / "sparse" / "0").string());
    std::map<std::string, const sfm::Image*> byStem;
    for (const auto& kv : rec.images)
        if (kv.second.registered) byStem[fs::path(kv.second.name).stem().string()] = &kv.second;
    std::vector<M360Mat3> Rba(vio.size()), Rdelta;
    std::vector<M360Vec3> cba(vio.size());
    std::vector<bool> got(vio.size(), false);
    M360Vec3 m0{0, 0, 0}, m1{0, 0, 0};
    size_t n = 0;
    for (size_t i = 0; i < vio.size(); i++) {
        auto it = byStem.find(fs::path(vio[i].file).stem().string());
        if (it == byStem.end()) continue;
        const sfm::Pose& P = it->second->pose;
        M360Mat3 R_cw;
        for (int k = 0; k < 9; k++) R_cw[k] = P.R[k];
        Rba[i] = tr(R_cw);
        cba[i] = mul(Rba[i], M360Vec3{-P.t.x, -P.t.y, -P.t.z});
        got[i] = true;
        Rdelta.push_back(mul(vio[i].R_wc, tr(Rba[i])));   // VIO world <- BA world
        m0 = add(m0, vio[i].c);
        m1 = add(m1, cba[i]);
        n++;
    }
    if (n < 2) throw std::runtime_error("the refined model holds fewer than two keyframes");
    for (int k = 0; k < 3; k++) {
        m0[k] /= n;
        m1[k] /= n;
    }
    const M360Mat3 Ra = meanRotation(Rdelta);
    double moved = 0;
    std::vector<double> shifts;
    for (size_t i = 0; i < vio.size(); i++) {
        if (!got[i]) continue;   // not registered: keeps its trajectory pose
        const M360Vec3 c = add(mul(Ra, sub(cba[i], m1)), m0);
        shifts.push_back(norm(sub(c, vio[i].c)));
        vio[i].R_wc = mul(Ra, Rba[i]);
        vio[i].c = c;
    }
    moved = median(shifts);
    writeTransforms(out / "transforms_ba.json", vio, w, h, "");
    std::ofstream sa(out / "sparse_anchor.txt", std::ios::trunc);
    sa.precision(10);
    for (int k = 0; k < 9; k++) sa << Ra[k] << ' ';
    for (int k = 0; k < 3; k++) sa << m0[k] << ' ' << m1[k] << ' ';
    sa << '\n';
    log(format(MM::refined, {(long long)n, (long long)vio.size(), (long long)rec.points3D.size(),
                             fixed(100 * moved, 1)}));
    return (int)n;
}

double m360_write_seed(const M360SeedOptions& opt, const std::function<void(const std::string&)>& log) {
    const fs::path out(opt.out);
    int W = 0, H = 0;
    const std::vector<Posed> frames = readTransforms(out / opt.transforms, W, H);
    // The refined points in the transforms' frame (sparse_anchor.txt: the rigid move).
    const sfm::Reconstruction rec = sfm::Reconstruction::readBinary((out / "sparse" / "0").string());
    M360Mat3 Ra{1, 0, 0, 0, 1, 0, 0, 0, 1};
    M360Vec3 m0{0, 0, 0}, m1{0, 0, 0};
    {
        std::ifstream sa(out / "sparse_anchor.txt");
        for (double& v : Ra) sa >> v;
        for (int k = 0; k < 3; k++) sa >> m0[k] >> m1[k];
    }
    std::map<std::string, uint32_t> idOf;
    for (const auto& kv : rec.images) idOf[fs::path(kv.second.name).stem().string()] = kv.first;
    std::unordered_map<uint32_t, std::vector<M360Vec3>> seen;   // image id -> points it observes
    for (const auto& kv : rec.points3D) {
        const sfm::Vec3& X = kv.second.xyz;
        const M360Vec3 Xw = add(mul(Ra, sub(M360Vec3{X.x, X.y, X.z}, m1)), m0);
        for (const sfm::TrackElement& e : kv.second.track) seen[e.image_id].push_back(Xw);
    }

    const size_t n = frames.size();
    std::vector<double> raw(n, NAN);
    std::vector<int> anchors(n, 0);
    auto depthOf = [&](size_t i, int& dw, int& dh) {
        const fs::path p = out / "depths" / (fs::path(frames[i].file).stem().string() + ".png");
        int ch;
        stbi_us* d = stbi_load_16(p.string().c_str(), &dw, &dh, &ch, 1);
        std::vector<uint16_t> v;
        if (d) {
            v.assign(d, d + (size_t)dw * dh);
            stbi_image_free(d);
        }
        return v;
    };
    for (size_t i = 0; i < n; i++) {
        auto id = idOf.find(fs::path(frames[i].file).stem().string());
        if (id == idOf.end() || !seen.count(id->second)) continue;
        int dw = 0, dh = 0;
        const std::vector<uint16_t> D = depthOf(i, dw, dh);
        if (D.empty()) continue;
        const M360Mat3 R_cw = tr(frames[i].R_wc);
        std::vector<double> r;
        for (const M360Vec3& X : seen[id->second]) {
            const M360Vec3 d = mul(R_cw, sub(X, frames[i].c));
            int u, v;
            if (!eqPixel(d, dw, dh, u, v)) continue;
            const uint16_t mm = D[(size_t)v * dw + u];
            if (mm) r.push_back(norm(d) / (mm * 1e-3));
        }
        anchors[i] = (int)r.size();
        if ((int)r.size() >= opt.min_anchors) raw[i] = median(r);
    }
    std::vector<double> okv;
    for (double v : raw)
        if (!std::isnan(v)) okv.push_back(v);
    if (okv.empty()) throw std::runtime_error("no keyframe sees enough refined points to scale its depth");
    const double global = median(okv);
    std::vector<double> scale(n);
    for (size_t i = 0; i < n; i++) {
        std::vector<double> win;
        for (long j = (long)i - opt.smooth / 2; j <= (long)i + opt.smooth / 2; j++)
            if (j >= 0 && j < (long)n) win.push_back(std::isnan(raw[j]) ? global : raw[j]);
        scale[i] = median(win);
    }
    {
        std::ofstream sc(out / "scale.csv", std::ios::trunc);
        sc << "k,s_raw,s_smooth,anchors\n";
        for (size_t i = 0; i < n; i++)
            sc << frames[i].k << ',' << raw[i] << ',' << scale[i] << ',' << anchors[i] << '\n';
    }

    // Accumulated per 2 cm voxel as they come: hundreds of keyframes of
    // hundreds of thousands of samples do not fit as one list.
    const double vox = 0.02;
    struct Acc { double x = 0, y = 0, z = 0, r = 0, g = 0, b = 0; int n = 0; };
    std::unordered_map<int64_t, Acc> grid;
    auto key = [&](const M360Vec3& p) {
        const int64_t a = (int64_t)std::floor(p[0] / vox) & 0x1fffff;
        const int64_t b = (int64_t)std::floor(p[1] / vox) & 0x1fffff;
        const int64_t c = (int64_t)std::floor(p[2] / vox) & 0x1fffff;
        return (a << 42) | (b << 21) | c;
    };
    for (size_t i = 0; i < n; i++) {
        int dw = 0, dh = 0;
        const std::vector<uint16_t> D = depthOf(i, dw, dh);
        if (D.empty()) continue;
        int iw, ih, ich;
        stbi_uc* img = stbi_load((out / frames[i].file).string().c_str(), &iw, &ih, &ich, 3);
        if (!img) continue;
        for (int v = 0; v < dh; v += opt.stride)
            for (int u = 0; u < dw; u += opt.stride) {
                const uint16_t mm = D[(size_t)v * dw + u];
                if (!mm) continue;
                const double d = mm * 1e-3 * scale[i];
                if (d < 0.1 || d > opt.max_depth) continue;
                const M360Vec3 b = eqBearing(u, v, dw, dh);
                const M360Vec3 X = add(frames[i].c, mul(frames[i].R_wc, M360Vec3{b[0] * d, b[1] * d, b[2] * d}));
                const int su = std::min(iw - 1, (int)((u + 0.5) * iw / dw));
                const int sv = std::min(ih - 1, (int)((v + 0.5) * ih / dh));
                const stbi_uc* px = img + 3 * ((size_t)sv * iw + su);
                Acc& a = grid[key(X)];
                a.x += X[0]; a.y += X[1]; a.z += X[2];
                a.r += px[0]; a.g += px[1]; a.b += px[2];
                a.n++;
            }
        stbi_image_free(img);
    }
    std::vector<double> xyz;
    std::vector<uint8_t> rgb;
    for (const auto& kv : grid) {
        const Acc& a = kv.second;
        if (a.n < 2) continue;   // seen once: a stray depth, not a surface
        xyz.insert(xyz.end(), {a.x / a.n, a.y / a.n, a.z / a.n});
        for (double c : {a.r, a.g, a.b}) rgb.push_back((uint8_t)std::lround(c / a.n));
    }
    if ((long long)xyz.size() / 3 > opt.target_points) thin_to_voxels(xyz, rgb, opt.target_points);
    spirula::write_ply_points((out / "sparse_pc.ply").string(), xyz.data(), rgb.data(),
                              (int64_t)xyz.size() / 3, nullptr);
    log(format(MM::seeded, {(long long)(xyz.size() / 3), fixed(global, 3), (long long)okv.size()}));
    return global;
}

}  // namespace app
