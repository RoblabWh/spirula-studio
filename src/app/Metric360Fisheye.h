#pragma once

// The fisheye mode of `spirula metric360`: both lenses of frames picked along
// the Basalt trajectory, posed from it, refined by an outside COLMAP with the
// calibrated KB4 lenses held fixed, Sim(3)-aligned back onto the trajectory,
// and a rolling-shutter sidecar for the trainer. docs/metric360.md has the
// stages and the dataset layout.

#include "app/Metric360Prep.h"

#include <string>
#include <vector>

namespace app {

// One lens's readout: first to last row (or column), seconds. `kind` is the
// sidecar's word (ROLLING_TOP_TO_BOTTOM, ...); empty = global shutter.
struct M360Shutter {
    std::string kind;
    double readout = 0;
};
// Per lens in calibration order; a missing file reads as none (global shutter).
std::vector<M360Shutter> m360_read_rolling_shutter(const std::string& path);

// Whether this build can edit a COLMAP database (SQLite).
bool m360_have_colmap_database();

struct M360FisheyeOptions {
    std::string out;            // the dataset folder
    std::string vio;            // the EuRoC export: imu0/data.csv, export.json
    std::string calibration;    // Basalt calibration.json, two KB4 lenses at full resolution
    std::string trajectory;     // TUM, IMU poses
    double time_add = 10.0;     // trajectory stamp = PTS + time_add
    std::string lens10, lens00; // cam0, cam1
    std::string ffmpeg = "ffmpeg";
    double fps = 0;             // frame k at PTS k / fps
    double step_m = 1.0, step_deg = 15.0;
    std::string mask;           // grey PNG at full resolution, 255 = keep; empty = none
    std::vector<M360Shutter> shutter;   // empty = global shutter
    std::string colmap = "colmap";
    std::string colmap_launcher;
};

// Frames every kCandidateStride along the trajectory, one kept per step of
// cam0 (the calmest by IMU rate), both lenses written to images/cam{0,1}/ with
// masks/; frames.csv last. Returns the kept count.
int m360_fisheye_frames(const M360FisheyeOptions& opt, const M360Log& log);
// sparse_vio/0: the kept images posed from the trajectory (COLMAP text).
int m360_fisheye_vio_model(const M360FisheyeOptions& opt, const M360Log& log);
// COLMAP SIFT into colmap/database.db, keypoints moved to the middle row's time,
// the calibrated lenses written into it, pairs.txt and init/ from the trajectory.
int m360_colmap_features(const M360FisheyeOptions& opt, const M360Log& log);
int m360_colmap_match(const M360FisheyeOptions& opt, const M360Log& log);
// Three rounds of point_triangulator + bundle_adjuster, intrinsics fixed.
int m360_colmap_refine(const M360FisheyeOptions& opt, const M360Log& log);
// sparse/0 in the trajectory's world (+ rolling_shutter.txt) and transforms.json.
int m360_fisheye_export(const M360FisheyeOptions& opt, const M360Log& log);

}  // namespace app
