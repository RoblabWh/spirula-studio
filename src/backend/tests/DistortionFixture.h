#pragma once

// Camera-distortion inputs shared by the backend parity tools: the compiled
// (camera model, tier) set and one coefficient row per (tier, camera).

#include <core/Common.cuh>

#include <cmath>
#include <cstdint>
#include <vector>

namespace dist_fixture {

inline const char* const kTierNames[3] = {"NONE", "OPENCV", "THIN_PRISM"};

// Tiers compiled for each camera model, in CameraModelType order; see
// camera_distortion_is_compiled in core/CameraModel.h. Rows are padded with
// tier 0 so a fixed-width table indexes cleanly -- read only kNumTiers[m].
inline constexpr int kNumTiers[4] = {3, 3, 3, 1};
inline constexpr int kTiers[4][3] = {
    {0, 1, 2},   // PINHOLE
    {0, 1, 2},   // FISHEYE
    {0, 1, 2},   // EQUISOLID
    {0, 0, 0},   // EQUIRECTANGULAR
};

// [tier][camera][kCameraDistortionParams], each row in ITS OWN tier's slot
// order and filling the terms the cheaper tiers cannot express. Magnitudes stay
// mild: a strong lens flips borderline culls and rewrites whole comparison rows.
inline std::vector<float> distortion_rows(int64_t C) {
    static const float row[3][kCameraDistortionParams] = {
        {},
        {0.05f, -0.01f, 0.0012f, -0.0020f},
        {0.05f, -0.01f, 0.0020f, -0.0005f,
         0.0012f, -0.0020f, 0.0015f, -0.0008f},
    };
    std::vector<float> out((size_t)3 * C * kCameraDistortionParams, 0.0f);
    for (int t = 0; t < 3; t++)
        for (int64_t c = 0; c < C; c++) {
            const float s = 1.0f - 0.3f * (float)(c % 3);
            for (int k = 0; k < kCameraDistortionParams; k++)
                out[((size_t)t * C + c) * kCameraDistortionParams + k] =
                    s * row[t][k];
        }
    return out;
}

// Offset in floats of camera `c`'s row under `tier`, into distortion_rows(C).
inline int64_t row_offset(int tier, int64_t C, int64_t c = 0) {
    return ((int64_t)tier * C + c) * kCameraDistortionParams;
}

// distortion_rows(C) widened to kCameraRowWithShutter: even cameras read top to
// bottom over a mild turn and shift, odd ones keep a global shutter (type 0).
inline std::vector<float> shutter_rows(int64_t C) {
    const std::vector<float> base = distortion_rows(C);
    const float h = 0.015f, n = 1.0f / std::sqrt(1.09f);
    const float ax = 0.3f * n, ay = n;
    std::vector<float> out((size_t)3 * C * kCameraRowWithShutter, 0.0f);
    for (int64_t r = 0; r < 3 * C; r++) {
        float* o = out.data() + r * kCameraRowWithShutter;
        for (int k = 0; k < kCameraDistortionParams; k++)
            o[k] = base[r * kCameraDistortionParams + k];
        if (r % C % 2) continue;
        float* rs = o + kCameraDistortionParams;
        rs[0] = (float)RollingShutterType::TopToBottom;
        const float tail[2][7] = {
            {std::cos(h), ax * std::sin(h), ay * std::sin(h), 0.0f, 0.02f, -0.01f, 0.005f},
            {std::cos(h), -ax * std::sin(h), -ay * std::sin(h), 0.0f, -0.02f, 0.01f, -0.005f},
        };
        for (int k = 0; k < 2; k++)
            for (int i = 0; i < 7; i++) rs[1 + 7 * k + i] = tail[k][i];
    }
    return out;
}

inline int64_t shutter_row_offset(int tier, int64_t C) {
    return (int64_t)tier * C * kCameraRowWithShutter;
}

}  // namespace dist_fixture
