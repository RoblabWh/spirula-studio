# metric360: a metric dataset from a 360 drone flight

`spirula metric360 VID_x_00_n.insv --calib calibration.json [--train]` turns an
Insta360 / BetaFPV SMO 360 dual-fisheye recording and its IMU into a dataset in
metres. Both modes share the first two stages:

1. **frames and IMU** (`vio/euroc`, `vio/export.json`): both lenses at 960 px
   grey, frame k at `k / fps + 10 s`, and the IMU from the `_00_` file's trailer.
2. **Basalt VIO** (`vio/trajectory.txt`, TUM, IMU in world, z up), run through
   `--basalt` / `--vio-launcher`; or `--trajectory` to use an existing one.
   Its stamps are `PTS + 10 s + cam_time_offset` (`--time-add`, also the default with `--trajectory`).

cam0 is the `_10_` file (looks along IMU +x), cam1 the `_00_` file.

Every stage is skipped when its product exists; `--redo` runs all again.

## Fisheye mode (default, `--mode fisheye`)

Both lenses are used as they are (COLMAP `OPENCV_FISHEYE` = Basalt KB4 with
`cx, cy + 0.5`), and an outside COLMAP refines the trajectory's poses with the
calibrated lenses held fixed.

| stage | product |
|---|---|
| frames picked by spacing | `images/cam{0,1}/%05d.jpg`, `masks/cam{0,1}/%05d.jpg.png`, `frames.csv` |
| posing both lenses | `sparse_vio/0/` (trajectory poses, COLMAP text) |
| features | `colmap/database.db`, `colmap/init/`, `colmap/pairs.txt` |
| matching | `colmap/matched` |
| refinement | `colmap/ba{0,1,2}/` |
| alignment | `sparse/0/` (+ `rolling_shutter.txt`), `transforms.json` |
| training (`--train`) | `outputs/metric360/` |

- **Selection.** Candidates are every third frame the trajectory covers. A
  candidate is kept once cam0 has moved `--step-m` or turned `--step-deg` since
  the last kept one; of it and the next two candidates the one with the lowest
  mean |gyro| over +-15 ms is taken (motion blur follows the rotation rate). Both
  lenses of a kept frame are extracted at full resolution by ffmpeg (`-q:v 2`).
- **Poses.** `T_W_cam = T_W_imu(k / fps) * T_imu_cam[lens]`.
- **Features.** `feature_extractor` (single camera per folder, the mask, 8192
  SIFT, peak threshold 0.004). With a rolling-shutter calibration every keypoint
  in row v is moved to where it would be at the middle row's time,
  `t_mid + (v - H/2) * readout / H`, by the rotation the trajectory saw (the
  translation over ~22 ms is neglected). Then the calibrated lenses go into the
  database's `cameras` (source 1, a given prior; without it COLMAP 4 marks
  fisheye pairs degenerate), `init/` holds the trajectory's poses under the
  database's ids, and `pairs.txt` lists the same lens at steps 1..20 along the
  kept frames, the other lens at -4..+4 around the same time, and revisits
  (< 0.75 m apart, > 90 frames apart, every fourth).
- **Refinement.** Three rounds of `point_triangulator` + `bundle_adjuster`,
  intrinsics and rig fixed; round 0 with loose thresholds (the trajectory's poses
  can be off by many pixels).
- **Alignment.** The refined camera centres are Sim(3)-aligned (Umeyama) onto
  the trajectory's, so the dataset keeps the metric VIO world; points with a
  reprojection error above 4 px are dropped. The log reports the pose change.
- **Rolling shutter.** `sparse/0/rolling_shutter.txt`, one line per image:
  `NAME KIND QW QX QY QZ TX TY TZ QW QX QY QZ TX TY TZ`, world-to-camera of the
  first and the last row: the refined (middle-row) pose moved by the trajectory's
  motion over -readout/2 and +readout/2.
- **Training.** `spirula train --data-format colmap --primitive 3dgut` on
  `sparse/0`, seeded by its points; mask files mean "ignore these pixels".

Files beside the calibration `<name>_calibration.json` are found by default:

- `<name>_mask.png` (`--mask`): grey, full resolution, 255 = keep.
- `<name>_rolling_shutter.json` (`--rs-calib`), per lens in calibration order:
  `{"lenses": [{"shutter": "ROLLING_TOP_TO_BOTTOM", "readout_s": 0.0222}, ...]}`.
  Missing: global shutter, no keypoint correction, no sidecar.

COLMAP is the user's own (`--colmap`, default `colmap`; tested with 4.3.0.dev0),
optionally behind `--colmap-launcher`, e.g.
`docker run --rm --gpus all --user 1000:1000 -v /data:/data colmap/colmap:latest`
(every path metric360 passes is absolute). Editing the database needs SQLite:
CMake links the system SQLite3 when it finds it (`SS_HAVE_SQLITE`); a build
without it runs the equirect mode only.

## Equirect mode (`--mode equirect`)

Keyframes along the trajectory (sharpest of the next four frames per step) are
stitched to equirect by the Insta360 MediaSDK (`--insta360-sdk`, not shipped),
posed from the trajectory, refined by `spirula sfm --init-poses`, brought back
into the trajectory's frame (`transforms_ba.json`), and seeded from MoGe-2
monocular depth scaled per keyframe by the refined points (`sparse_pc.ply`).
`--train` uses the 360-camera preset with depth supervision.
