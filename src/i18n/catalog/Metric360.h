#pragma once

// What `spirula metric360` says: its --help and every line a run prints.
// Flag names and file names stay as they are in every language.

#include "i18n/BeginCatalog.h"

namespace spirula {
namespace i18n {
namespace msg {
namespace metric360 {

SS_MSG_EN(tagline, "A metric 360 dataset from a drone flight: trajectory from visual-inertial "
                   "odometry, frames of both lenses refined against it");
SS_MSG_EN(usage_line, "{0} RECORDING_00.insv|DATASET --calib CALIBRATION.json [options]");
SS_MSG_EN(usage_dataset,
          "From a recording every stage runs: frames and IMU, Basalt odometry (or --trajectory), "
          "keyframes stitched by the Insta360 MediaSDK, refinement, depth, seed, and with --train "
          "the splat. A DATASET folder that already holds images/ (equirect keyframes), "
          "frames.csv (k,name,t_pts) and eq_extrinsic.json starts at the refinement.");
SS_MSG_EN(opt_out, "Where the dataset goes when the input is a recording (default: beside it)");
SS_MSG_EN(opt_basalt, "Basalt checkout: build/basalt_vio and data/euroc_config.json are used "
                      "(default ~/basalt)");
SS_MSG_EN(opt_vio_launcher, "Command put in front of basalt_vio, e.g. \"distrobox enter ros2-22-04 --\"");
SS_MSG_EN(opt_vio_lens, "Lenses for the odometry: both (default; needs the patched Basalt), cam0 or cam1 alone");
SS_MSG_EN(opt_vio_flight, "Part of the recording the odometry runs on: auto (default) = the flight, "
                          "found in the IMU, without the time on the ground; all = everything");
SS_MSG_EN(opt_vio_imu_lowpass, "Low-pass the IMU for the odometry at this frequency (e.g. 50) against "
                               "propeller vibration, with matching noise values; 0 (default) = raw");
SS_MSG_EN(opt_vio_gyro_rest, "Gyro bias from the rest nearest the flight instead of the calibration's");
SS_MSG_EN(opt_vio_init_gravity, "Seconds of accelerometer averaged for the initial gravity; 0 (default) "
                                "= one sample. Needs Basalt with basalt-patches/0002");
SS_MSG_EN(opt_sdk, "Folder of the Insta360 MediaSDK (bin/MediaSDKTest, lib/), installed by you: "
                   "it is not shipped with Spirula Studio");
SS_MSG_EN(opt_sdk_launcher, "Command put in front of MediaSDKTest, e.g. a distrobox with the "
                            "Ubuntu libraries it needs");
SS_MSG_EN(opt_step_m, "Keyframe spacing along the path, metres (default 1; 0.4 for tight spaces)");
SS_MSG_EN(opt_step_deg, "Keyframe spacing in heading, degrees (default 15)");
SS_MSG_EN(stage_export, "frames and IMU from the recording");
SS_MSG_EN(stage_vio, "visual-inertial odometry (Basalt)");
SS_MSG_EN(stage_stitch, "keyframes stitched to equirect (Insta360 MediaSDK)");
SS_MSG_EN(opt_calib, "Basalt calibration.json of the camera (lens poses in the IMU frame)");
SS_MSG_EN(opt_trajectory, "TUM trajectory of the IMU (t x y z qx qy qz qw), metres, z up");
SS_MSG_EN(opt_time_add, "Seconds the trajectory's stamps are ahead of the video's PTS (default: 10 + the calibration's cam_time_offset)");
SS_MSG_EN(opt_depth_model, "Monocular depth model for the seed");
SS_MSG_EN(opt_max_depth, "Farthest depth taken into the seed, metres");
SS_MSG_EN(opt_train, "Train the splat when the dataset is ready (fisheye: 3DGUT on the COLMAP "
                     "model; equirect: the 360-camera preset)");
SS_MSG_EN(opt_cap_max, "Splat budget of the training: most Gaussians (default 3000000)");
SS_MSG_EN(opt_num_iterations, "Training steps (default 30000)");
SS_MSG_EN(opt_redo, "Run every stage again, even those whose output exists");
SS_MSG_EN(stage, "[metric360] {0}");
SS_MSG_EN(stage_skip, "[metric360] {0}: already done");
SS_MSG_EN(stage_poses, "posing keyframes from the trajectory");
SS_MSG_EN(stage_sfm, "refining the poses against each other (sfm --init-poses)");
SS_MSG_EN(stage_ba, "bringing the refined poses back into the trajectory's frame");
SS_MSG_EN(stage_depth, "monocular depth");
SS_MSG_EN(stage_seed, "metric seed cloud");
SS_MSG_EN(stage_train, "training");
SS_MSG_EN(posed, "[metric360] {0} keyframes posed from the trajectory, path {1} m");
SS_MSG_EN(refined, "[metric360] {0} of {1} keyframes refined, {2} points; median change {3} cm "
                   "against the trajectory");
SS_MSG_EN(seeded, "[metric360] seed: {0} points; monocular depth scaled by {1} (median of {2} "
                  "anchored keyframes)");
SS_MSG_EN(failed, "[metric360] {0}: {1}");
SS_MSG_EN(stage_failed, "[metric360] {0} failed (exit code {1})");
SS_MSG_EN(done, "[metric360] done: {0}");
SS_MSG_EN(err_missing, "missing {0}");
SS_MSG_EN(err_no_sdk, "no Insta360 MediaSDK at {0} (bin/MediaSDKTest): it is not shipped with "
                      "Spirula Studio; download it from Insta360's developer site and pass "
                      "its folder with --insta360-sdk");
SS_MSG_EN(exported, "[metric360] {0}: {1} frames");
SS_MSG_EN(exported_done, "[metric360] exported {0} + {1} frames and {2} IMU samples");
SS_MSG_EN(flight, "[metric360] flight from {0} s to {1} s of the recording (IMU); the odometry "
                  "runs on these {2} frames");
SS_MSG_EN(no_flight, "[metric360] no flight in the IMU (the drone never shook for a second); the "
                     "odometry runs on the whole recording");
SS_MSG_EN(masked, "[metric360] masked {0} of {1} frames for the odometry");
SS_MSG_EN(imu_lowpass, "[metric360] IMU low-passed at {0} Hz for the odometry (propeller vibration)");
SS_MSG_EN(gyro_bias, "[metric360] gyro bias from {0} s at rest: {1} {2} {3} rad/s");
SS_MSG_EN(no_rest, "[metric360] the IMU never rests for {0} s; the gyro bias stays the calibration's");
SS_MSG_EN(keyframes, "[metric360] {0} keyframes over {1} s");
SS_MSG_EN(stitched, "[metric360] stitched {0} of {1} keyframes");
SS_MSG_EN(sdk_hung, "[metric360] the MediaSDK wrote every keyframe but did not exit; stopped after {0} s");
SS_MSG_EN(gui_failed, "spirula metric360 stopped with exit code {0}; the log has why");
SS_MSG_EN(gui_home, "Metric 360 from a drone flight");
SS_MSG_EN(gui_home_help, "An Insta360 / SMO 360 recording with its IMU into a dataset in metres: "
                         "visual-inertial odometry, keyframes stitched to equirect, poses refined "
                         "against the odometry, and a seed from monocular depth");
SS_MSG_EN(gui_title, "Metric 360 dataset from a drone flight");
SS_MSG_EN(gui_section_input, "Recording");
SS_MSG_EN(gui_section_tools, "Outside tools");
SS_MSG_EN(gui_section_keyframes, "Keyframes");
SS_MSG_EN(gui_recording, "Recording (.insv)");
SS_MSG_EN(gui_recording_help, "The _00_ or _10_ file of a dual-lens recording; the other lens is "
                              "found beside it. Only flights with nothing of the drone in view");
SS_MSG_EN(gui_calib, "Calibration (Basalt)");
SS_MSG_EN(gui_output, "Dataset folder");
SS_MSG_EN(gui_basalt, "Basalt");
SS_MSG_EN(gui_vio_launcher, "Basalt launcher");
SS_MSG_EN(gui_vio_lens, "Odometry lenses");
SS_MSG_EN(gui_sdk, "Insta360 MediaSDK");
SS_MSG_EN(gui_sdk_launcher, "SDK launcher");
SS_MSG_EN(gui_sdk_hint, "The Insta360 MediaSDK is not part of Spirula Studio and is licensed by "
                        "Insta360: request it from Insta360's developer site, unpack it, and "
                        "choose its folder (it holds bin/MediaSDKTest). Spirula only starts it.");
SS_MSG_EN(gui_step_m, "Spacing (m)");
SS_MSG_EN(gui_step_deg, "Spacing (deg)");
SS_MSG_EN(gui_train, "Train the splat afterwards");
SS_MSG_EN(gui_start, "Build metric dataset");
SS_MSG_EN(gui_cancel, "Cancel");
SS_MSG_EN(gui_running, "Building the metric dataset...");
SS_MSG_EN(gui_done, "Metric dataset ready:");
SS_MSG_EN(gui_open, "Open dataset");
SS_MSG_EN(gui_failed_title, "The metric dataset could not be built");
SS_MSG_EN(err_no_dataset, "no DATASET given; see --help");
SS_MSG_EN(opt_mode, "fisheye (default): both lenses as they are, refined by COLMAP; equirect: "
                    "keyframes stitched by the Insta360 MediaSDK, depth seed");
SS_MSG_EN(opt_mask, "Fisheye: lens mask, grey PNG at full resolution, 255 = keep (default: "
                    "<calibration>_mask.png beside the calibration)");
SS_MSG_EN(opt_rs_calib, "Fisheye: rolling-shutter readout per lens, JSON (default: "
                        "<calibration>_rolling_shutter.json beside it; missing = global shutter)");
SS_MSG_EN(opt_colmap, "Fisheye: the COLMAP executable, as the launcher sees it (default colmap)");
SS_MSG_EN(opt_colmap_launcher, "Command put in front of colmap, e.g. \"docker run --rm --gpus all "
                               "-v /data:/data colmap/colmap:latest\"");
SS_MSG_EN(usage_fisheye,
          "In fisheye mode (the default) the stages are: frames and IMU, Basalt odometry (or "
          "--trajectory), frames picked by spacing at full resolution, poses from the trajectory, "
          "COLMAP features (rolling-shutter corrected), matching, refinement, alignment back onto "
          "the trajectory, and with --train a 3DGUT splat on the COLMAP model.");
SS_MSG_EN(stage_fisheye_frames, "frames picked by spacing, both lenses at full resolution");
SS_MSG_EN(stage_fisheye_poses, "posing both lenses from the trajectory");
SS_MSG_EN(stage_colmap_features, "features (COLMAP), rolling-shutter corrected");
SS_MSG_EN(stage_colmap_match, "matching the trajectory's pairs (COLMAP)");
SS_MSG_EN(stage_colmap_refine, "refining the poses (COLMAP, lenses fixed)");
SS_MSG_EN(stage_fisheye_align, "aligning the refined poses onto the trajectory");
SS_MSG_EN(fisheye_selected, "[metric360] {0} of {1} candidate frames kept; gyro rate of the kept "
                            "frames median {2} deg/s, all {3} deg/s");
SS_MSG_EN(rs_keypoints, "[metric360] rolling-shutter keypoint correction: {0} images, {1} keypoints; "
                        "shift median {2} px, p90 {3} px, max {4} px");
SS_MSG_EN(colmap_database, "[metric360] database: {0} images, calibrated lenses; {1} pairs; init "
                           "model with the trajectory's poses");
SS_MSG_EN(fisheye_registered, "[metric360] {0} of {1} images registered; Sim(3) scale {2} (COLMAP -> "
                              "trajectory)");
SS_MSG_EN(fisheye_pose_change, "[metric360] pose change against the trajectory: position median {0} cm, "
                               "p90 {1} cm, max {2} cm; rotation median {3} deg, max {4} deg");
SS_MSG_EN(rs_sidecar, "[metric360] rolling shutter: {0} images (readout {1} / {2} ms), {3} outside "
                      "the trajectory");
SS_MSG_EN(rs_none, "[metric360] no rolling-shutter calibration at {0}: global shutter");
SS_MSG_EN(mask_none, "[metric360] no lens mask at {0}: every pixel is used");
SS_MSG_EN(err_mask_size, "{0} is not the size of {1}");
SS_MSG_EN(err_no_sqlite, "this build cannot edit a COLMAP database: it was built without SQLite "
                         "(SQLite3 development files)");

}  // namespace metric360
}  // namespace msg
}  // namespace i18n
}  // namespace spirula

#include "i18n/EndCatalog.h"
