#pragma once

// Metric360Runner -- `spirula metric360` from the GUI, as a child process like
// MeshRunner: odometry, the Insta360 MediaSDK and the solves each want their
// own process, and the child is this same executable. Progress comes from the
// child's "[metric360] <stage>" lines (catalog/Metric360.h).

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace gui {

struct Metric360Job {
    std::string recording;      // the _00_ or _10_ .insv
    std::string calibration;    // Basalt calibration.json
    std::string output;         // dataset folder; empty = beside the recording
    std::string basalt;         // Basalt checkout; empty = ~/basalt
    std::string vio_launcher;   // e.g. "distrobox enter ros2-22-04 --"
    std::string vio_lens = "both";   // both, cam0 or cam1
    std::string sdk;            // the user's Insta360 MediaSDK folder
    std::string sdk_launcher;
    std::string mode = "equirect";   // the panel drives the MediaSDK stitch; fisheye needs COLMAP
    float step_m = 1.0f, step_deg = 15.0f;
    bool train = false;
};

// The command the runner starts, apart from the executable and --lang.
std::vector<std::string> metric360_args(const Metric360Job& job);

class Metric360Runner {
public:
    enum class State { Idle, Running, Done, Failed, Cancelled };

    ~Metric360Runner();

    void start(const Metric360Job& job);
    void cancel();

    State state() const { return _state.load(); }
    bool busy() const { return _state.load() == State::Running; }
    uint64_t run_id() const { return _run_id.load(); }
    std::string stage();
    std::string error();
    // The dataset folder, valid once state() == Done.
    std::string output_path();
    // 0..1 over the stages, -1 before the first one.
    float progress() const { return _progress.load(); }
    std::vector<std::string> drain_log();

private:
    void run(Metric360Job job);
    void log(const std::string& line);
    void note_line(const std::string& line);

    std::thread _worker;
    std::atomic<State> _state{State::Idle};
    std::atomic<bool> _cancel{false};
    std::atomic<uint64_t> _run_id{0};
    std::atomic<float> _progress{-1.0f};
    bool _train = false;
    std::mutex _mu;
    std::string _stage, _error, _output;
    std::vector<std::string> _log;
};

}  // namespace gui
