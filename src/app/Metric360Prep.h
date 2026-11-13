#pragma once

// The stages of `spirula metric360` before a trajectory exists: an Insta360
// dual-lens recording as a EuRoC dataset for visual-inertial odometry, the
// odometry run through an outside launcher, keyframes picked along its path,
// and those keyframes stitched to equirect by the Insta360 MediaSDK, which is
// not shipped and is called as the user's own installed program.

#include <atomic>
#include <functional>
#include <string>
#include <vector>

namespace app {

using M360Log = std::function<void(const std::string&)>;

// The two lens files of a recording from either one: VID_x_00_n / VID_x_10_n.
struct M360Recording {
    std::string lens00, lens10;   // lens 10 looks along IMU +x (cam0), lens 00 along -x (cam1)
    double fps = 0;
    long long frames = 0;
};
M360Recording m360_find_recording(const std::string& insv, const std::string& ffmpeg);

// <vio>/euroc/mav0/{cam0,cam1,imu0} with stamps = PTS + t_shift, frames at
// `width` grey, the IMU from the 00 file's trailer; <vio>/export.json.
void m360_export_euroc(const M360Recording& rec, const std::string& vio, int width, double t_shift,
                       const std::string& ffmpeg, const M360Log& log,
                       const std::atomic<bool>* cancel = nullptr);

// Basalt VIO on both lenses as two cameras without a shared view (needs the
// patched Basalt: optical_flow_non_overlapping), or on one lens alone (mono);
// pre-masked beyond `theta_deg`, stamps moved by the calibration's time offset.
struct M360BasaltOptions {
    std::string vio;           // the export above
    std::string calibration;   // Basalt calibration.json of the camera
    std::string lens = "both";   // "both", "cam0" (lens 10) or "cam1" (lens 00)
    double theta_deg = 70;
    std::string basalt_vio = "basalt_vio";   // the executable, as the launcher sees it
    std::string launcher;      // prefix, e.g. "distrobox enter ros2-22-04 --"; empty = direct
    std::string config;        // Basalt's euroc_config.json to start from; empty = built in
};
// Writes <vio>/basalt/<lens>/ and runs it; the trajectory (TUM, stamps = PTS +
// t_shift + time offset) lands in <vio>/trajectory.txt. Returns the exit code.
int m360_run_basalt(const M360BasaltOptions& opt, const M360Log& log);

// Keyframes along the trajectory: a new one once the IMU moved `step_m` or
// turned `step_deg`, the sharpest of the next `window` frames.
struct M360KeyframeOptions {
    std::string vio, trajectory, out;
    double time_add = 10.0;
    double step_m = 1.0, step_deg = 15.0;
    int window = 4;
};
std::vector<long long> m360_pick_keyframes(const M360KeyframeOptions& opt, const M360Log& log);

// The Insta360 MediaSDK's MediaSDKTest: <sdk>/bin/MediaSDKTest with
// <sdk>/lib on the library path, optionally under a launcher.
struct M360SdkOptions {
    std::string sdk;           // the unpacked MediaSDK folder (bin/, lib/, models/)
    std::string launcher;
    std::string size = "3840x1920";
};
// The command line, separate from running it, so it can be checked without the SDK.
std::vector<std::string> m360_sdk_command(const M360SdkOptions& opt, const M360Recording& rec,
                                          const std::vector<long long>& frames,
                                          const std::string& outdir);
// Stitches `frames` into <out>/images/eq_<k>.png; writes <out>/frames.csv and,
// when absent, <out>/eq_extrinsic.json with the rotation this SDK puts the sphere in.
int m360_stitch(const M360SdkOptions& opt, const M360Recording& rec,
                const std::vector<long long>& frames, const std::string& out, const M360Log& log);

}  // namespace app
