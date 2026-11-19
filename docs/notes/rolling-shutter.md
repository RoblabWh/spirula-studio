# Rolling shutter (3DGUT, CUDA)

A rolling-shutter camera exposes its rows one after another, so a moving
camera sees each row from a slightly different pose. `--primitive 3dgut`
renders every pixel row at its own pose when the dataset says how the camera
moved during the readout.

## Input

A COLMAP model may carry `rolling_shutter.txt` beside `images.txt`
(`sparse/0/rolling_shutter.txt`), one line per image, `#` comments allowed:

```
NAME SHUTTER QW QX QY QZ TX TY TZ QW QX QY QZ TX TY TZ
```

`NAME` is the image name exactly as in `images.txt`. `SHUTTER` is one of
`ROLLING_TOP_TO_BOTTOM`, `ROLLING_LEFT_TO_RIGHT`, `ROLLING_BOTTOM_TO_TOP`,
`ROLLING_RIGHT_TO_LEFT`, `GLOBAL`. The two poses are world-to-camera (COLMAP
convention, OpenCV axes) at the first and at the last exposed row; the pose in
`images.txt` is the middle row's. Images without a line keep a global shutter.
LichtFeld Studio reads the same file.

`--rolling-shutter auto` (default) uses the file when it is there, `off`
ignores it.

## How it is rendered

The parser stores each endpoint as a camera-frame delta `D` with
`T_row = D * T_mid` (`ParsedDataset::rolling_shutter`), so centring and any
rigid change of the world frame leave it valid; `--relative-scale` scales its
translation. The trainer appends the 16-float block to the camera's
distortion row (`kCameraRowWithShutter` in `core/Common.cuh`), which is how it
reaches every kernel through the existing per-camera plumbing, sub-batching
included. A run without the file keeps 8-float rows and is unchanged.

- **Raster forward and backward** (`RasterizationEval3D*_kernel.cuh`): each
  pixel's ray uses the pose at its relative frame time `s` (row / (H - 1) for
  top-to-bottom, as gsplat's `shutter_relative_frame_time`): rotation slerped,
  translation lerped between the two endpoint poses. 3DGUT's gradients flow
  through these world-space rays, so the backward is exact for the
  interpolated pose.
- **Projection** (`Vanilla3DGUT::project`) only decides culling, tiles and
  depth order. It projects at the mid, first and last pose and widens the
  footprint to the union AABB and a conservative ellipse
  (`rs_merge_footprints`, `core/RollingShutter.cuh`). Depth, SH view
  direction and the projection backward use the mid pose.

## Limits

- CUDA only. The Vulkan build refuses a 3dgut run that would use the file
  (`--rolling-shutter off` trains it with a global shutter).
- Other primitives ignore the file with a warning.
- Cameras split into pinhole faces, re-distorted, or turned by EXIF train
  with a global shutter (their readout direction no longer matches the
  image rows); uniform downscaling is fine.
- A splat visible only at an endpoint pose (it is culled at the mid pose)
  gets no opacity gradient through the projection backward.
- Camera-pose gradients (`v_viewmats`) assume the mid pose.
