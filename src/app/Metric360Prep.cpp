#include "app/Metric360Prep.h"

#include "app/FfmpegVideo.h"
#include "app/Metric360.h"
#include "app/gui/Subprocess.h"
#include "data/Json.h"
#include "data/JsonWrite.h"
#include "external/stb_image.h"
#include "external/stb_image_write.h"
#include "i18n/Message.h"
#include "i18n/catalog/Metric360.h"
#include "sfm/core/Telemetry.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace fs = std::filesystem;

namespace app {
namespace {

namespace MM = spirula::i18n::msg::metric360;
using spirula::i18n::format;

// Flight IMU noise, ~25x the static Allan figures: estimated from the vibration
// spectrum (Welch, 5-30 Hz) of one flight, not calibrated. On handheld recordings
// Basalt's scale comes out 15 % short with them.
constexpr double kGyroNoise = 3.5e-3, kAccelNoise = 6.0e-2;
constexpr double kGyroWalk = 1.0e-4, kAccelWalk = 3.0e-3;
constexpr double kMinFlightS = 10;
// Low-passed: 25-45 Hz densities in four SMO 360 flights, accel 0.05-0.14, gyro
// 0.002-0.017. Raw, >90% of the shaking lies above 100 Hz.
constexpr double kGyroNoiseLowpassed = 6.0e-3, kAccelNoiseLowpassed = 1.0e-1;
// Rest: accel / gyro std (summed over the axes, 1 s windows) below these; still
// SMO 360 seconds measure 0.02-0.07 and 0.004-0.007, flight 1 and up.
constexpr double kRestAccelStd = 0.3, kRestGyroStd = 0.03, kRestMinS = 2.0;

// The rotation the MediaSDK (optflow, FlowState off) puts its sphere in against
// the SMO 360 / ONE R IMU: measured on four recordings, all within 0.1 deg.
constexpr double kR_EI[9] = {0, 0, 1, 0, -1, 0, 1, 0, 0};

JsonValue* member(JsonValue& o, const std::string& key) {
    for (auto& kv : o.obj)
        if (kv.first == key) return &kv.second;
    o.obj.emplace_back(key, JsonValue{});
    o.type = JsonValue::Type::Object;
    return &o.obj.back().second;
}
JsonValue number(double v) {
    JsonValue j;
    j.type = JsonValue::Type::Number;
    j.num = v;
    return j;
}
JsonValue boolean(bool v) {
    JsonValue j;
    j.type = JsonValue::Type::Bool;
    j.b = v;
    return j;
}
JsonValue array3(double v) {
    JsonValue j;
    j.type = JsonValue::Type::Array;
    j.arr = {number(v), number(v), number(v)};
    return j;
}
void writeJson(const fs::path& p, const JsonValue& v) {
    JsonWriter w;
    json_write(w, v);
    std::ofstream o(p, std::ios::trunc);
    o << w.str();
    if (!o) throw std::runtime_error("cannot write " + p.string());
}

std::vector<std::pair<long long, std::string>> readCamCsv(const fs::path& p) {
    std::ifstream f(p);
    std::vector<std::pair<long long, std::string>> rows;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        const size_t c = line.find(',');
        if (c == std::string::npos) continue;
        std::string name = line.substr(c + 1);
        name.erase(std::remove_if(name.begin(), name.end(), ::isspace), name.end());
        rows.emplace_back(std::stoll(line.substr(0, c)), name);
    }
    return rows;
}

struct ImuRow {
    long long t_ns;
    double v[6];   // gyro xyz [rad/s], accel xyz [m/s^2]
};

std::vector<ImuRow> readImuCsv(const fs::path& p) {
    std::ifstream f(p);
    std::vector<ImuRow> rows;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string cell;
        ImuRow r{};
        int k = 0;
        while (k < 7 && std::getline(ss, cell, ',')) {
            if (k == 0) r.t_ns = std::stoll(cell);
            else r.v[k - 1] = std::stod(cell);
            k++;
        }
        if (k == 7) rows.push_back(r);
    }
    return rows;
}

// 4th-order Butterworth, run forward and backward so the odometry sees no delay.
// A gap over 20 ms starts a new run.
void lowpassZeroPhase(std::vector<ImuRow>& rows, double fc) {
    if (rows.size() < 2 || fc <= 0) return;
    std::vector<long long> dts;
    for (size_t i = 1; i < rows.size(); i++) dts.push_back(rows[i].t_ns - rows[i - 1].t_ns);
    std::nth_element(dts.begin(), dts.begin() + dts.size() / 2, dts.end());
    const double fs = 1e9 / (double)dts[dts.size() / 2];
    if (fc >= 0.45 * fs) return;
    const double K = std::tan(M_PI * fc / fs);
    struct Biquad { double b0, b1, b2, a1, a2; };
    Biquad sos[2];
    const double Qs[2] = {1 / (2 * std::cos(M_PI / 8)), 1 / (2 * std::cos(3 * M_PI / 8))};
    for (int s = 0; s < 2; s++) {
        const double Q = Qs[s], n = 1 / (1 + K / Q + K * K);
        sos[s] = {K * K * n, 2 * K * K * n, K * K * n, 2 * (K * K - 1) * n, (1 - K / Q + K * K) * n};
    }
    auto pass = [&](size_t a, size_t b, int dir) {   // [a, b), dir +1 or -1
        for (int c = 0; c < 6; c++)
            for (const Biquad& q : sos) {
                const size_t first = dir > 0 ? a : b - 1;
                double x1 = rows[first].v[c], x2 = x1, y1 = x1, y2 = x1;   // steady state: no start transient
                for (size_t k = 0; k < b - a; k++) {
                    double& x = rows[dir > 0 ? a + k : b - 1 - k].v[c];
                    const double y = q.b0 * x + q.b1 * x1 + q.b2 * x2 - q.a1 * y1 - q.a2 * y2;
                    x2 = x1, x1 = x, y2 = y1, y1 = y;
                    x = y;
                }
            }
    };
    size_t a = 0;
    for (size_t i = 1; i <= rows.size(); i++)
        if (i == rows.size() || rows[i].t_ns - rows[i - 1].t_ns > 20000000) {
            if (i - a > 8) {
                pass(a, i, +1);
                pass(a, i, -1);
            }
            a = i;
        }
}

// Mean gyro over the rest (>= kRestMinS) nearest to t_ns; false if the IMU never rests.
bool gyroBiasAtRest(const std::vector<ImuRow>& rows, long long t_ns, double bias[3], double& rest_s) {
    struct Win { long long t0, t1; long n; double s[6], q[6]; };
    std::vector<Win> win;
    for (const ImuRow& r : rows) {
        if (win.empty() || r.t_ns - win.back().t0 >= 1000000000LL) win.push_back({r.t_ns, r.t_ns, 0, {}, {}});
        Win& w = win.back();
        w.t1 = r.t_ns;
        w.n++;
        for (int c = 0; c < 6; c++) w.s[c] += r.v[c], w.q[c] += r.v[c] * r.v[c];
    }
    auto still = [&](const Win& w) {
        if (w.n < 100) return false;
        double sg = 0, sa = 0;
        for (int c = 0; c < 6; c++) {
            const double m = w.s[c] / w.n, sd = std::sqrt(std::max(0.0, w.q[c] / w.n - m * m));
            (c < 3 ? sg : sa) += sd;
        }
        return sg < kRestGyroStd && sa < kRestAccelStd;
    };
    const size_t need = (size_t)std::ceil(kRestMinS);
    long long best_dist = -1;
    size_t best_a = 0, best_b = 0;
    for (size_t i = 0; i < win.size();) {
        if (!still(win[i])) { i++; continue; }
        size_t j = i;
        while (j < win.size() && still(win[j])) j++;
        if (j - i >= need) {
            const long long d = t_ns < win[i].t0 ? win[i].t0 - t_ns : t_ns > win[j - 1].t1 ? t_ns - win[j - 1].t1 : 0;
            if (best_dist < 0 || d < best_dist) best_dist = d, best_a = i, best_b = j;
        }
        i = j;
    }
    if (best_dist < 0) return false;
    long n = 0;
    double s[3] = {0, 0, 0};
    for (size_t i = best_a; i < best_b; i++) {
        n += win[i].n;
        for (int c = 0; c < 3; c++) s[c] += win[i].s[c];
    }
    for (int c = 0; c < 3; c++) bias[c] = s[c] / n;
    rest_s = (win[best_b - 1].t1 - win[best_a].t0) * 1e-9;
    return true;
}

double sharpness(const fs::path& png) {
    int w, h, c;
    stbi_uc* g = stbi_load(png.string().c_str(), &w, &h, &c, 1);
    if (!g) return 0;
    // Inside the image circle only: the rim is black in every frame.
    const int r = std::min(w, h) / 3, x0 = w / 2 - r, y0 = h / 2 - r;
    double s = 0, s2 = 0;
    long n = 0;
    for (int y = y0 + 1; y < y0 + 2 * r - 1; y++)
        for (int x = x0 + 1; x < x0 + 2 * r - 1; x++) {
            const double l = 4.0 * g[y * w + x] - g[y * w + x - 1] - g[y * w + x + 1] -
                             g[(y - 1) * w + x] - g[(y + 1) * w + x];
            s += l;
            s2 += l * l;
            n++;
        }
    stbi_image_free(g);
    return n ? s2 / n - (s / n) * (s / n) : 0;
}

int run(const std::vector<std::string>& argv, const M360Log& log) {
    static std::atomic<bool> never{false};
    return gui::run_process(argv, "", log, never);
}

}  // namespace

M360Recording m360_find_recording(const std::string& insv, const std::string& ffmpeg) {
    static const std::regex re(R"((.*_)(00|10)(_\d+\.insv)$)", std::regex::icase);
    std::smatch m;
    const std::string s = fs::path(insv).string();
    if (!std::regex_match(s, m, re)) throw std::runtime_error(insv + ": not an Insta360 _00_/_10_ file");
    M360Recording r;
    r.lens00 = m[1].str() + "00" + m[3].str();
    r.lens10 = m[1].str() + "10" + m[3].str();
    for (const std::string& f : {r.lens00, r.lens10})
        if (!fs::exists(f)) throw std::runtime_error(format(MM::err_missing, {f}));
    VideoFacts vf;
    std::atomic<bool> never{false};
    if (!ffmpeg_probe_video(ffmpeg, r.lens10, vf, never) || vf.fps <= 0)
        throw std::runtime_error("ffmpeg cannot read " + r.lens10);
    r.fps = vf.fps;
    r.frames = vf.frames;
    return r;
}

void m360_export_euroc(const M360Recording& rec, const std::string& vio_s, int width, double t_shift,
                       const std::string& ffmpeg, const M360Log& log, const std::atomic<bool>* cancel) {
    const fs::path mav = fs::path(vio_s) / "euroc" / "mav0";
    // Frame k is at k / fps: Insta360 writes constant-rate video, and the
    // telemetry's clock starts at the first frame (sfm/core/Telemetry.h).
    long long counts[2] = {0, 0};
    for (int c = 0; c < 2; c++) {
        const fs::path dir = mav / (c == 0 ? "cam0" : "cam1");
        if (fs::exists(dir / "data.csv")) {   // an earlier run's frames: only the IMU is redone
            counts[c] = (long long)readCamCsv(dir / "data.csv").size();
            continue;
        }
        fs::create_directories(dir / "data");
        FfmpegFrames ff;
        std::string err;
        const std::string scale = "scale=" + std::to_string(width) + ":" + std::to_string(width) + ":flags=area";
        if (!ff.open({ffmpeg, "-nostdin", "-v", "error", "-i", c == 0 ? rec.lens10 : rec.lens00, "-map", "0:v:0",
                      "-fps_mode", "passthrough", "-vf", scale}, true, err))
            throw std::runtime_error(err);
        std::ofstream csv(dir / "data.csv", std::ios::trunc);
        csv << "#timestamp [ns],filename\n";
        std::vector<uint8_t> px;
        int w = 0, h = 0;
        long long k = 0;
        while (ff.next(px, w, h, err)) {
            if (cancel && cancel->load()) return;
            const long long t_ns = std::llround((k / rec.fps + t_shift) * 1e9);
            const std::string name = std::to_string(t_ns) + ".png";
            stbi_write_png((dir / "data" / name).string().c_str(), w, h, 1, px.data(), w);
            csv << t_ns << ',' << name << '\n';
            if (++k % 500 == 0) log(format(MM::exported, {c == 0 ? "cam0" : "cam1", k}));
        }
        if (!err.empty()) throw std::runtime_error(err);
        counts[c] = k;
    }
    sfm::Telemetry tel;
    std::string err;
    if (!sfm::telemetry_read(rec.lens00, tel, err) || tel.gyro.empty() || tel.accel.size() != tel.gyro.size())
        throw std::runtime_error(rec.lens00 + ": no IMU in its trailer (" + err + ")");
    fs::create_directories(mav / "imu0");
    std::ofstream imu(mav / "imu0" / "data.csv", std::ios::trunc);
    imu << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
           "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
    imu.precision(9);
    long long last = -1;
    for (size_t i = 0; i < tel.gyro.size(); i++) {
        const long long t_ns = std::llround((tel.gyro[i].t + t_shift) * 1e9);
        if (t_ns <= last) continue;   // the trailer repeats a stamp now and then
        last = t_ns;
        // The trailer's own axes, turned 90 deg about z into the frame the
        // calibrations are made in (telemetry-parser's normalised ONE R IMU).
        const auto& g = tel.gyro[i];
        const auto& a = tel.accel[i];
        imu << t_ns << ',' << -g.y << ',' << g.x << ',' << g.z << ',' << -a.y << ',' << a.x << ',' << a.z << '\n';
    }
    std::ofstream ex(fs::path(vio_s) / "export.json", std::ios::trunc);
    ex << "{\"t_shift_s\": " << t_shift << ", \"width\": " << width << ", \"fps\": " << rec.fps
       << ", \"frames\": [" << counts[0] << ", " << counts[1] << "]}\n";
    log(format(MM::exported_done, {counts[0], counts[1], (long long)tel.gyro.size()}));
}

M360FlightWindow m360_flight_window(const std::string& imu_csv, double window_s, double threshold,
                                    double min_s) {
    // Per window: count, sum and sum of squares of the three accelerations.
    struct Acc { long n = 0; double s[3] = {0, 0, 0}, q[3] = {0, 0, 0}; };
    std::vector<Acc> win;
    std::ifstream f(imu_csv);
    std::string line;
    long long first = -1;
    const double w_ns = window_s * 1e9;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        double v[7];
        std::istringstream ss(line);
        std::string cell;
        int k = 0;
        while (k < 7 && std::getline(ss, cell, ',')) v[k++] = std::stod(cell);
        if (k < 7) continue;
        const long long t = (long long)v[0];
        if (first < 0) first = t;
        const size_t i = (size_t)((t - first) / w_ns);
        if (i >= win.size()) win.resize(i + 1);
        win[i].n++;
        for (int a = 0; a < 3; a++) {
            win[i].s[a] += v[4 + a];
            win[i].q[a] += v[4 + a] * v[4 + a];
        }
    }
    std::vector<bool> shaking(win.size(), false);
    for (size_t i = 0; i < win.size(); i++) {
        if (win[i].n < 10) continue;   // a gap in the IMU says nothing
        double var = 0;
        for (int a = 0; a < 3; a++) {
            const double m = win[i].s[a] / win[i].n;
            var += std::max(0.0, win[i].q[a] / win[i].n - m * m);
        }
        shaking[i] = std::sqrt(var) > threshold;
    }
    const size_t need = std::max<size_t>(1, (size_t)std::ceil(min_s / window_s));
    auto run = [&](size_t i) {   // windows i .. i+need-1 all shaking
        if (i + need > shaking.size()) return false;
        for (size_t j = i; j < i + need; j++)
            if (!shaking[j]) return false;
        return true;
    };
    M360FlightWindow fw;
    size_t a = 0, b = 0;
    bool any = false;
    for (size_t i = 0; i < shaking.size(); i++)
        if (run(i)) {
            if (!any) a = i;
            b = i + need;   // one past the last shaking window
            any = true;
        }
    // A bump in a handheld recording shakes like a flight for a second (rec 010:
    // 1 s of 157); the shortest SMO 360 flight runs 42 s.
    if (!any || (b - a) * window_s < kMinFlightS) return fw;
    fw.found = true;
    fw.t0_ns = first + (long long)std::llround(a * w_ns);
    fw.t1_ns = first + (long long)std::llround(b * w_ns);
    return fw;
}

int m360_run_basalt(const M360BasaltOptions& opt, const M360Log& log) {
    const fs::path vio(opt.vio);
    // "both": the two lenses as two cameras without a shared view (patched Basalt,
    // basalt-patches/0001-non-overlapping-cameras.patch); "cam0" / "cam1": that lens alone.
    const bool both = opt.lens == "both";
    const std::vector<int> lenses = both ? std::vector<int>{0, 1} : std::vector<int>{opt.lens == "cam1" ? 1 : 0};
    const JsonValue ex = json_parse_file((vio / "export.json").string());
    const int width = (int)ex.get_double("width", 960);
    const fs::path out = vio / "basalt" / opt.lens;
    fs::remove_all(out);
    for (const char* c : {"cam0", "cam1"}) fs::create_directories(out / "mav0" / c / "data");
    fs::create_directories(out / "mav0" / "imu0");
    // The flight window below reads the raw export: it detects the shaking this removes.
    std::vector<ImuRow> imu = readImuCsv(vio / "euroc" / "mav0" / "imu0" / "data.csv");
    if (imu.empty()) throw std::runtime_error(opt.vio + ": no IMU in the export");
    const M360FlightWindow fw = opt.flight_only ? m360_flight_window((vio / "euroc" / "mav0" / "imu0" / "data.csv").string())
                                                : M360FlightWindow{};
    double gyro_bias[3], rest_s = 0;
    const bool rest = opt.gyro_bias_at_rest &&
                      gyroBiasAtRest(imu, fw.found ? fw.t0_ns : imu.front().t_ns, gyro_bias, rest_s);
    lowpassZeroPhase(imu, opt.imu_lowpass_hz);
    {
        std::ofstream o(out / "mav0" / "imu0" / "data.csv", std::ios::trunc);
        o << "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
             "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
        o.precision(9);
        for (const ImuRow& r : imu) {
            o << r.t_ns;
            for (double x : r.v) o << ',' << x;
            o << '\n';
        }
        if (!o) throw std::runtime_error("cannot write " + (out / "mav0" / "imu0" / "data.csv").string());
    }
    if (opt.imu_lowpass_hz > 0) {
        char hz[32];
        std::snprintf(hz, sizeof hz, "%g", opt.imu_lowpass_hz);
        log(format(MM::imu_lowpass, {hz}));
    }

    // The lenses at the export's width; IMU noise for flight; the time offset
    // goes into the stamps, since basalt_vio does not apply it.
    JsonValue cal = json_parse_file(opt.calibration);
    JsonValue& v = *member(cal, "value0");
    struct Lens {
        double kb[8];   // fx fy cx cy k1..k4 at the export's width
        double r_max;   // radius of theta_deg, pixels
    };
    std::vector<Lens> lens;
    std::vector<JsonValue> intrs, Ts, ress;
    const double th = opt.theta_deg * M_PI / 180, t2 = th * th;
    for (const int i : lenses) {
        const double s = width / member(v, "resolution")->arr.at(i).arr.at(0).as_double();
        JsonValue intr = member(v, "intrinsics")->arr.at(i);
        JsonValue& q = *member(intr, "intrinsics");
        Lens l;
        for (int k = 0; k < 8; k++) {
            static const char* keys[8] = {"fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"};
            l.kb[k] = member(q, keys[k])->as_double();
        }
        l.kb[0] *= s;
        l.kb[1] *= s;
        l.kb[2] = (l.kb[2] + 0.5) * s - 0.5;
        l.kb[3] = (l.kb[3] + 0.5) * s - 0.5;
        for (int k = 0; k < 4; k++) {
            static const char* keys[4] = {"fx", "fy", "cx", "cy"};
            *member(q, keys[k]) = number(l.kb[k]);
        }
        l.r_max = l.kb[0] * th * (1 + t2 * (l.kb[4] + t2 * (l.kb[5] + t2 * (l.kb[6] + t2 * l.kb[7]))));
        lens.push_back(l);
        intrs.push_back(intr);
        Ts.push_back(member(v, "T_imu_cam")->arr.at(i));
        JsonValue res;
        res.type = JsonValue::Type::Array;
        res.arr = {number(width), number(width)};
        ress.push_back(res);
    }
    member(v, "intrinsics")->arr = intrs;
    member(v, "T_imu_cam")->arr = Ts;
    member(v, "resolution")->arr = ress;
    member(v, "vignette")->arr.clear();
    const bool lowpassed = opt.imu_lowpass_hz > 0;
    *member(v, "gyro_noise_std") = array3(lowpassed ? kGyroNoiseLowpassed : kGyroNoise);
    *member(v, "accel_noise_std") = array3(lowpassed ? kAccelNoiseLowpassed : kAccelNoise);
    *member(v, "gyro_bias_std") = array3(kGyroWalk);
    *member(v, "accel_bias_std") = array3(kAccelWalk);
    // The SMO 360's gyro bias moves by up to 0.013 rad/s against its calibration.
    if (rest) {
        JsonValue& gb = *member(v, "calib_gyro_bias");
        for (int c = 0; c < 3 && c < (int)gb.arr.size(); c++) gb.arr[c] = number(gyro_bias[c]);
        char s[4][32];
        std::snprintf(s[0], sizeof s[0], "%.0f", rest_s);
        for (int c = 0; c < 3; c++) std::snprintf(s[c + 1], sizeof s[c + 1], "%.4f", gyro_bias[c]);
        log(format(MM::gyro_bias, {s[0], s[1], s[2], s[3]}));
    } else if (opt.gyro_bias_at_rest) {
        char s[32];
        std::snprintf(s, sizeof s, "%.0f", kRestMinS);
        log(format(MM::no_rest, {s}));
    }
    const long long dt_ns = (long long)member(v, "cam_time_offset_ns")->as_double();
    *member(v, "cam_time_offset_ns") = number(0);
    writeJson(out / "calibration.json", cal);

    JsonValue conf = json_parse_file(opt.config);
    JsonValue& c = *member(conf, "value0");
    *member(c, "config.vio_enforce_realtime") = boolean(false);
    *member(c, "config.optical_flow_detection_grid_size") = number(40);
    if (both) {
        // Each lens finds its own corners; a lens lying on the ground (black) is left out meanwhile.
        // Covered lenses measure below 0.02 (whole square, rim included), a dark but trackable
        // scene from 0.06 (VID_20240320_184234_017); Basalt keeps the brightest lens in any case.
        *member(c, "config.optical_flow_non_overlapping") = boolean(true);
        *member(c, "config.optical_flow_min_mean") = number(0.04);
    }
    if (opt.init_gravity_s > 0) *member(c, "config.vio_init_gravity_window") = number(opt.init_gravity_s);
    writeJson(out / "config.json", conf);

    // Beyond theta the lens sees the other half of the sphere through its rim;
    // that is filled with a heavy blur behind a soft edge, so it makes no corners.
    auto mask = [&](const fs::path& png, const Lens& l, std::vector<uint8_t>& o, int& w, int& h) {
        int ch;
        stbi_uc* g = stbi_load(png.string().c_str(), &w, &h, &ch, 1);
        if (!g) return false;
        // A box blur three times is close enough to the Gaussian of sigma 25 it stands for.
        std::vector<float> a(g, g + (size_t)w * h), b(a.size());
        for (int pass = 0; pass < 3; pass++) {
            const int R = 25;
            for (int y = 0; y < h; y++) {
                double acc = 0;
                for (int x = -R; x <= R; x++) acc += a[y * w + std::clamp(x, 0, w - 1)];
                for (int x = 0; x < w; x++) {
                    b[y * w + x] = (float)(acc / (2 * R + 1));
                    acc += a[y * w + std::min(x + R + 1, w - 1)] - a[y * w + std::max(x - R, 0)];
                }
            }
            for (int x = 0; x < w; x++) {
                double acc = 0;
                for (int y = -R; y <= R; y++) acc += b[std::clamp(y, 0, h - 1) * w + x];
                for (int y = 0; y < h; y++) {
                    a[y * w + x] = (float)(acc / (2 * R + 1));
                    acc += b[std::min(y + R + 1, h - 1) * w + x] - b[std::max(y - R, 0) * w + x];
                }
            }
        }
        o.resize(a.size());
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++) {
                const double d = std::hypot(x - l.kb[2], y - l.kb[3]) - l.r_max;
                const double m = std::clamp(0.5 + d / 12.0, 0.0, 1.0);   // ~2 sigma of 6 px
                o[y * w + x] = (uint8_t)std::lround(g[y * w + x] * (1 - m) + a[y * w + x] * m);
            }
        stbi_image_free(g);
        return true;
    };

    // Basalt reads the names from cam0's list and the same names in every camera's
    // folder. Both exports share the stamps (frame k at k / fps + t_shift); a frame
    // missing in one lens is left out. With one lens, cam1 holds a copy that is not used.
    const std::string src[2] = {"cam" + std::to_string(lenses[0]), "cam" + std::to_string(lenses.back())};
    auto rows = readCamCsv(vio / "euroc" / "mav0" / src[0] / "data.csv");
    if (fw.found) {
        // Camera and IMU stamps share the export's clock (PTS + t_shift).
        std::vector<std::pair<long long, std::string>> in;
        for (const auto& r : rows)
            if (r.first >= fw.t0_ns && r.first <= fw.t1_ns) in.push_back(r);
        rows.swap(in);
        const double shift = ex.get_double("t_shift_s", 10.0);
        char t0[32], t1[32];
        std::snprintf(t0, sizeof t0, "%.1f", fw.t0_ns * 1e-9 - shift);
        std::snprintf(t1, sizeof t1, "%.1f", fw.t1_ns * 1e-9 - shift);
        log(format(MM::flight, {t0, t1, (long long)rows.size()}));
    } else if (opt.flight_only) {
        log(MM::no_flight.get());
    }
    std::ofstream csv0(out / "mav0" / "cam0" / "data.csv"), csv1(out / "mav0" / "cam1" / "data.csv");
    csv0 << "#timestamp [ns],filename\n";
    csv1 << "#timestamp [ns],filename\n";
    // Every frame is masked on its own: spread them over the cores (one core
    // took ~75 s per 1000 frames with both lenses), then write the lists in order.
    std::vector<char> written(rows.size(), 0);
    std::atomic<size_t> next{0};
    std::atomic<long long> done{0};
    std::mutex log_mu;
    auto worker = [&] {
        std::vector<uint8_t> o[2];
        for (size_t r; (r = next.fetch_add(1)) < rows.size();) {
            const std::string& name = rows[r].second;
            int w = 0, h = 0;
            bool ok = true;
            for (size_t j = 0; j < lens.size() && ok; j++)
                ok = mask(vio / "euroc" / "mav0" / src[j] / "data" / name, lens[j], o[j], w, h);
            if (ok) {
                for (int j = 0; j < 2; j++)
                    stbi_write_png((out / "mav0" / (j ? "cam1" : "cam0") / "data" / name).string().c_str(), w, h,
                                   1, o[lens.size() == 1 ? 0 : j].data(), w);
                written[r] = 1;
            }
            const long long d = ++done;
            if (d % 1000 == 0) {
                std::lock_guard<std::mutex> lk(log_mu);
                log(format(MM::masked, {d, (long long)rows.size()}));
            }
        }
    };
    const unsigned n_threads = std::max(1u, std::min(32u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (unsigned i = 0; i < n_threads; i++) pool.emplace_back(worker);
    for (auto& th : pool) th.join();
    for (size_t r = 0; r < rows.size(); r++) {
        if (!written[r]) continue;
        csv0 << rows[r].first + dt_ns << ',' << rows[r].second << '\n';
        csv1 << rows[r].first + dt_ns << ',' << rows[r].second << '\n';
    }
    csv0.close();
    csv1.close();

    std::vector<std::string> argv = gui::split_args(opt.launcher);
    const std::string dir = fs::absolute(out).string();
    argv.insert(argv.end(), {opt.basalt_vio, "--dataset-path", dir, "--dataset-type", "euroc",
                             "--cam-calib", dir + "/calibration.json", "--config-path",
                             dir + "/config.json", "--show-gui", "0", "--save-trajectory", "tum",
                             "--result-path", dir + "/stats.json"});
    // basalt_vio writes trajectory.txt into its working directory.
    const fs::path here = fs::current_path();
    fs::current_path(out);
    const int rc = run(argv, [&](const std::string&) {});
    fs::current_path(here);
    if (rc) return rc;
    if (!fs::exists(out / "trajectory.txt")) return 1;
    fs::copy_file(out / "trajectory.txt", vio / "trajectory.txt", fs::copy_options::overwrite_existing);
    return 0;
}

std::vector<long long> m360_pick_keyframes(const M360KeyframeOptions& opt, const M360Log& log) {
    const M360Trajectory tj = m360_read_tum(opt.trajectory, opt.time_add);
    const fs::path mav = fs::path(opt.vio) / "euroc" / "mav0";
    const auto cam0 = readCamCsv(mav / "cam0" / "data.csv");
    const auto cam1 = readCamCsv(mav / "cam1" / "data.csv");
    const JsonValue ex = json_parse_file((fs::path(opt.vio) / "export.json").string());
    const double shift = ex.get_double("t_shift_s", 10.0);
    std::vector<long long> ks;
    std::vector<double> ts;
    for (size_t k = 0; k < cam0.size(); k++) {
        const double t = cam0[k].first * 1e-9 - shift;
        if (tj.covers(t)) {
            ks.push_back((long long)k);
            ts.push_back(t);
        }
    }
    auto sharp = [&](size_t j) {
        const size_t k = (size_t)ks[j];
        double s = sharpness(mav / "cam0" / "data" / cam0[k].second);
        if (k < cam1.size()) s = std::min(s, sharpness(mav / "cam1" / "data" / cam1[k].second));
        return s;
    };
    std::vector<long long> out;
    M360Mat3 R_last{};
    M360Vec3 p_last{};
    bool have = false;
    for (size_t i = 0; i < ks.size();) {
        M360Mat3 R;
        M360Vec3 p;
        tj.at(ts[i], R, p);
        if (have) {
            const double dp = std::hypot(p[0] - p_last[0], std::hypot(p[1] - p_last[1], p[2] - p_last[2]));
            double tr = 0;   // trace of R_last^T R
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++) tr += R_last[3 * r + c] * R[3 * r + c];
            const double da = std::acos(std::clamp((tr - 1) / 2, -1.0, 1.0)) * 180 / M_PI;
            if (dp < opt.step_m && da < opt.step_deg) {
                i++;
                continue;
            }
        }
        size_t best = i;
        double bs = -1;
        for (size_t j = i; j < std::min(ks.size(), i + (size_t)opt.window); j++) {
            const double s = sharp(j);
            if (s > bs) bs = s, best = j;
        }
        out.push_back(ks[best]);
        tj.at(ts[best], R_last, p_last);
        have = true;
        i = best + 1;
    }
    char span[32];
    std::snprintf(span, sizeof span, "%.1f", ts.empty() ? 0.0 : ts.back() - ts.front());
    log(format(MM::keyframes, {(long long)out.size(), span}));
    return out;
}

std::vector<std::string> m360_sdk_command(const M360SdkOptions& opt, const M360Recording& rec,
                                          const std::vector<long long>& frames,
                                          const std::string& outdir) {
    std::vector<std::string> argv = gui::split_args(opt.launcher);
    const fs::path sdk(opt.sdk);
    std::string list;
    for (long long k : frames) list += (list.empty() ? "" : "-") + std::to_string(k);
    // The enhancement flags are presence-only switches: none is passed, so
    // FlowState and direction lock stay off and the sphere stays body-fixed.
    argv.insert(argv.end(), {"env", "LD_LIBRARY_PATH=" + (sdk / "lib").string(),
                             (sdk / "bin" / "MediaSDKTest").string(), "-inputs", rec.lens00,
                             rec.lens10, "-stitch_type", "optflow", "-image_sequence_dir", outdir,
                             "-image_type", "png", "-export_frame_index", list, "-output_size",
                             opt.size});
    return argv;
}

int m360_stitch(const M360SdkOptions& opt, const M360Recording& rec,
                const std::vector<long long>& frames, const std::string& out_s, const M360Log& log) {
    const fs::path out(out_s), tmp = out / "_sdk";
    if (!fs::exists(fs::path(opt.sdk) / "bin" / "MediaSDKTest"))
        throw std::runtime_error(format(MM::err_no_sdk, {opt.sdk}));
    fs::create_directories(tmp);
    fs::create_directories(out / "images");
    // The SDK can hang on exit after writing every frame (seen for hours, waiting on a futex). Once all
    // keyframes are on disk and none has changed for kSettle seconds, it is stopped and the frames are used.
    constexpr int kSettle = 120;
    std::atomic<bool> stop{false}, finished{false};
    std::thread watchdog([&] {
        while (!finished.load()) {
            for (int i = 0; i < 50 && !finished.load(); ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            if (finished.load()) return;
            std::error_code ec;
            auto newest = fs::file_time_type::min();
            bool all = true;
            for (long long k : frames) {
                const auto t = fs::last_write_time(tmp / (std::to_string(k) + ".png"), ec);
                if (ec) { all = false; break; }
                newest = std::max(newest, t);
            }
            if (all && fs::file_time_type::clock::now() - newest > std::chrono::seconds(kSettle)) {
                stop = true;
                return;
            }
        }
    });
    int rc = gui::run_process(m360_sdk_command(opt, rec, frames, fs::absolute(tmp).string()), "",
                              [&](const std::string&) {}, stop);
    finished = true;
    watchdog.join();
    if (stop.load()) {
        log(format(MM::sdk_hung, {(long long)kSettle}));
        rc = 0;
    }
    if (rc) return rc;
    std::ofstream csv(out / "frames.csv", std::ios::trunc);
    csv << "k,name,t_pts\n";
    csv.precision(9);
    long long n = 0;
    for (long long k : frames) {
        const fs::path src = tmp / (std::to_string(k) + ".png");
        if (!fs::exists(src)) continue;
        char name[32];
        std::snprintf(name, sizeof name, "eq_%05lld.png", k);
        fs::rename(src, out / "images" / name);
        csv << k << ',' << name << ',' << k / rec.fps << '\n';
        n++;
    }
    fs::remove_all(tmp);
    if (!fs::exists(out / "eq_extrinsic.json")) {
        std::ofstream e(out / "eq_extrinsic.json", std::ios::trunc);
        e << "{\"R_EI\": [[" << kR_EI[0] << ", " << kR_EI[1] << ", " << kR_EI[2] << "], [" << kR_EI[3]
          << ", " << kR_EI[4] << ", " << kR_EI[5] << "], [" << kR_EI[6] << ", " << kR_EI[7] << ", "
          << kR_EI[8] << "]], \"source\": \"MediaSDK optflow, FlowState off, SMO 360 / ONE R\"}\n";
    }
    log(format(MM::stitched, {n, (long long)frames.size()}));
    return n ? 0 : 1;
}

}  // namespace app
