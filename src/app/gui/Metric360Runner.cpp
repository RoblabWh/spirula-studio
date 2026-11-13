#include "app/gui/Metric360Runner.h"

#include "app/AppPaths.h"
#include "app/Tools.h"
#include "app/gui/Subprocess.h"
#include "i18n/Locale.h"
#include "i18n/Message.h"
#include "i18n/catalog/Log.h"
#include "i18n/catalog/Metric360.h"

#include <cstdio>
#include <string>
#include <vector>

namespace gui {
namespace {

namespace MM = spirula::i18n::msg::metric360;
namespace lmsg = spirula::i18n::msg::log;

// Where each stage starts on the bar, without and with training: odometry, the
// stitch and depth take most of a run, training dwarfs everything when asked for.
struct StageMark {
    const spirula::i18n::Msg* label;
    float at, at_train;
};
const StageMark kStages[] = {
    {&MM::stage_export, 0.00f, 0.00f}, {&MM::stage_vio, 0.15f, 0.05f},
    {&MM::stage_stitch, 0.35f, 0.12f}, {&MM::stage_poses, 0.50f, 0.18f},
    {&MM::stage_sfm, 0.52f, 0.19f},    {&MM::stage_ba, 0.62f, 0.22f},
    {&MM::stage_depth, 0.64f, 0.23f},  {&MM::stage_seed, 0.90f, 0.32f},
    {&MM::stage_fisheye_frames, 0.15f, 0.05f}, {&MM::stage_fisheye_poses, 0.25f, 0.08f},
    {&MM::stage_colmap_features, 0.27f, 0.09f}, {&MM::stage_colmap_match, 0.40f, 0.13f},
    {&MM::stage_colmap_refine, 0.60f, 0.20f},   {&MM::stage_fisheye_align, 0.95f, 0.33f},
    {&MM::stage_train, 0.98f, 0.35f},
};

std::string num(float v) {
    char b[32];
    std::snprintf(b, sizeof b, "%g", v);
    return b;
}

}  // namespace

std::vector<std::string> metric360_args(const Metric360Job& job) {
    std::vector<std::string> a = {app::kToolMetric360, job.recording, "--calib", job.calibration};
    auto opt = [&](const char* flag, const std::string& v) {
        if (!v.empty()) a.insert(a.end(), {flag, v});
    };
    opt("--mode", job.mode);
    opt("--out", job.output);
    opt("--basalt", job.basalt);
    opt("--vio-launcher", job.vio_launcher);
    opt("--vio-lens", job.vio_lens);
    opt("--insta360-sdk", job.sdk);
    opt("--sdk-launcher", job.sdk_launcher);
    a.insert(a.end(), {"--step-m", num(job.step_m), "--step-deg", num(job.step_deg)});
    if (job.train) a.push_back("--train");
    return a;
}

Metric360Runner::~Metric360Runner() {
    _cancel = true;
    if (_worker.joinable()) _worker.join();
}

void Metric360Runner::start(const Metric360Job& job) {
    if (_worker.joinable()) _worker.join();
    {
        std::lock_guard<std::mutex> lk(_mu);
        _error.clear();
        _stage.clear();
        _output.clear();
        _log.clear();
    }
    _progress = -1.0f;
    _train = job.train;
    _cancel = false;
    _run_id.fetch_add(1);
    _state = State::Running;
    _worker = std::thread([this, job] { run(job); });
}

void Metric360Runner::cancel() { _cancel = true; }

std::string Metric360Runner::stage() {
    std::lock_guard<std::mutex> lk(_mu);
    return _stage;
}
std::string Metric360Runner::error() {
    std::lock_guard<std::mutex> lk(_mu);
    return _error;
}
std::string Metric360Runner::output_path() {
    std::lock_guard<std::mutex> lk(_mu);
    return _output;
}

void Metric360Runner::log(const std::string& line) {
    std::lock_guard<std::mutex> lk(_mu);
    _log.push_back(line);
    if (_log.size() > 4000) _log.erase(_log.begin(), _log.begin() + 1000);
}

std::vector<std::string> Metric360Runner::drain_log() {
    std::lock_guard<std::mutex> lk(_mu);
    std::vector<std::string> out;
    out.swap(_log);
    return out;
}

void Metric360Runner::note_line(const std::string& line) {
    std::vector<std::string> got;
    if (spirula::i18n::scan(MM::done, line, got) && got.size() == 1) {
        std::lock_guard<std::mutex> lk(_mu);
        _output = got[0];
        return;
    }
    if (!spirula::i18n::scan(MM::stage, line, got) || got.size() != 1) return;
    for (const StageMark& s : kStages)
        if (got[0] == s.label->get()) {
            _progress = _train ? s.at_train : s.at;
            std::lock_guard<std::mutex> lk(_mu);
            _stage = got[0];
            return;
        }
}

void Metric360Runner::run(Metric360Job job) {
    std::vector<std::string> argv = {app::exe_path(), "--lang",
                                     spirula::i18n::code(spirula::i18n::current())};
    for (const std::string& a : metric360_args(job)) argv.push_back(a);
    std::string cmd = "$";
    for (const std::string& a : argv) cmd += " " + a;
    log(cmd);
    const int rc = run_process(argv, "", [this](const std::string& l) {
        log(l);
        note_line(l);
    }, _cancel);
    std::lock_guard<std::mutex> lk(_mu);
    if (rc == 0 && !_output.empty()) {
        _progress = 1.0f;
        _state = State::Done;
        return;
    }
    if (rc == kCancelled || _cancel.load()) {
        _error = lmsg::err_cancelled.get();
        _state = State::Cancelled;
    } else {
        _error = rc == kSpawnFailed ? std::string(lmsg::err_spawn_recon.get())
                                    : spirula::i18n::format(MM::gui_failed, {(long long)rc});
        _state = State::Failed;
    }
}

}  // namespace gui
