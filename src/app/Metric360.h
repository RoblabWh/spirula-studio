#pragma once

// A metric 360 dataset from a drone flight: equirect keyframes posed by a
// visual-inertial trajectory, refined against each other with that trajectory
// as the prior (sfm --init-poses), and a seed cloud from monocular depth whose
// scale is anchored to the refined points. docs/metric360.md has the pipeline.

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace app {

using M360Mat3 = std::array<double, 9>;   // row-major
using M360Vec3 = std::array<double, 3>;

// One lens of a Basalt calibration (calibration.json, "value0"): the camera
// pose in the IMU frame, x_imu = R_IC x_cam + p_IC.
struct M360Lens {
    M360Mat3 R_IC{};
    M360Vec3 p_IC{};
};
struct M360Calibration {
    std::vector<M360Lens> lenses;
    double cam_time_offset = 0;   // seconds, t_imu = t_cam + offset
};
M360Calibration m360_read_basalt(const std::string& path);

// A TUM trajectory of the IMU (t x y z qx qy qz qw), read with its stamps moved
// by -time_add so that they are the video's PTS.
struct M360Trajectory {
    std::vector<double> t;
    std::vector<M360Vec3> p;
    std::vector<std::array<double, 4>> q;   // x y z w
    bool covers(double t_pts) const { return !t.empty() && t_pts >= t.front() && t_pts <= t.back(); }
    // R_WI and p_WI at a PTS, slerp and lerp between the neighbouring stamps.
    void at(double t_pts, M360Mat3& R, M360Vec3& p_out) const;
};
M360Trajectory m360_read_tum(const std::string& path, double time_add);

// A keyframe: its source frame index, image file and PTS (frames.csv).
struct M360Frame {
    long long k = 0;
    std::string name;
    double t = 0;
};
std::vector<M360Frame> m360_read_frames(const std::string& csv);

struct M360PoseOptions {
    std::string out;           // the dataset folder: images/, frames.csv, eq_extrinsic.json
    std::string calibration;   // Basalt calibration.json
    std::string trajectory;    // TUM, IMU poses
    double time_add = 10.0;    // t_file = pts + time_add
};
// transforms_vio.json (EQUIRECTANGULAR, OpenGL camera-to-world) and
// init_poses.txt (world -> camera) for every keyframe the trajectory covers.
int m360_write_vio_poses(const M360PoseOptions& opt, const std::function<void(const std::string&)>& log);

// sparse/0 of `sfm auto --init-poses` back into the trajectory's frame as
// transforms_ba.json: rotation from the mean per-image rotation, translation
// from the centroids, because the solve leaves its gauge free.
int m360_write_ba_poses(const std::string& out, const std::function<void(const std::string&)>& log);

struct M360SeedOptions {
    std::string out;
    std::string transforms = "transforms_ba.json";
    int stride = 3;            // depth-map pixels between samples
    double max_depth = 20.0;   // metres, after scaling
    int min_anchors = 20;
    int smooth = 7;            // keyframes in the median over the per-image scale
    long long target_points = 4000000;
};
// sparse_pc.ply from depths/ (ray depth, mm) scaled per image by the BA points
// it observes; writes scale.csv and returns the median MoGe-to-metric factor.
double m360_write_seed(const M360SeedOptions& opt, const std::function<void(const std::string&)>& log);

}  // namespace app
