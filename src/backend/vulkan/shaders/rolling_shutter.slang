#pragma once

// Rolling-shutter camera rows, core/RollingShutter.cuh on this backend: the
// pose a pixel was exposed at, and the screen footprint a splat sweeps over
// the readout. Layout: core/Common.cuh (kRollingShutterParams);
// docs/notes/rolling-shutter.md.
//
// Include after dist_spec.slang and shaders/projection_utils.slang.

struct RsRow {
    int type;      // RollingShutterType
    float4 q[2];   // first / last row, w2c delta rotation (w, x, y, z)
    float3 t[2];   // first / last row, delta translation, camera frame
};

// False for a global-shutter camera, including every row of an 8-float table.
[ForceInline]
bool rs_load(float* dist_coeffs, uint stride, uint cid, out RsRow r) {
    r.type = 0;
    r.q[0] = float4(1.0f, 0.0f, 0.0f, 0.0f);
    r.q[1] = r.q[0];
    r.t[0] = float3(0.0f);
    r.t[1] = float3(0.0f);
    if (stride != uint(kCameraRowWithShutter) || is_null(dist_coeffs))
        return false;
    float* p = dist_coeffs + stride * cid + kDistCoeffRow;
    if (p[0] == 0.0f) return false;
    r.type = int(p[0]);
    [ForceUnroll]
    for (int k = 0; k < 2; k++) {
        r.q[k] = float4(p[1 + 7 * k], p[2 + 7 * k], p[3 + 7 * k], p[4 + 7 * k]);
        r.t[k] = float3(p[5 + 7 * k], p[6 + 7 * k], p[7 + 7 * k]);
    }
    return true;
}

[ForceInline]
float3x3 rs_quat_to_rotmat(float4 q) {
    float w = q.x, x = q.y, y = q.z, z = q.w;
    return float3x3(
        1.0f - 2.0f * (y * y + z * z), 2.0f * (x * y - w * z), 2.0f * (x * z + w * y),
        2.0f * (x * y + w * z), 1.0f - 2.0f * (x * x + z * z), 2.0f * (y * z - w * x),
        2.0f * (x * z - w * y), 2.0f * (y * z + w * x), 1.0f - 2.0f * (x * x + y * y));
}

// Shortest-arc slerp; nlerp where the arc is too short for acos to resolve.
[ForceInline]
float4 rs_slerp(float4 a, float4 b, float s) {
    float d = dot(a, b);
    if (d < 0.0f) { b = -b; d = -d; }
    float wa = 1.0f - s, wb = s;
    if (d < 0.9995f) {
        float th = acos(d), inv = 1.0f / sin(th);
        wa = sin(wa * th) * inv;
        wb = sin(wb * th) * inv;
    }
    float4 q = wa * a + wb * b;
    return q * rsqrt(dot(q, q));
}

// Relative frame time of pixel (col, row) in [0, 1], as gsplat's
// shutter_relative_frame_time counts it.
[ForceInline]
float rs_frame_time(int type, int col, int row, uint width, uint height) {
    float h = float(max(int(height) - 1, 1)), w = float(max(int(width) - 1, 1));
    switch (type) {
    case 1: return float(row) / h;
    case 2: return float(col) / w;
    case 3: return float(int(height) - 1 - row) / h;
    case 4: return float(int(width) - 1 - col) / w;
    default: return 0.5f;
    }
}

// World-to-camera at frame time s: rotation slerped and translation lerped
// between the first- and last-row poses, both composed onto the mid pose (R, t).
[ForceInline]
void rs_pose_at(RsRow r, float s, float3x3 R, float3 t,
                out float3x3 R_out, out float3 t_out) {
    float3 t0 = mul(rs_quat_to_rotmat(r.q[0]), t) + r.t[0];
    float3 t1 = mul(rs_quat_to_rotmat(r.q[1]), t) + r.t[1];
    t_out = (1.0f - s) * t0 + s * t1;
    R_out = mul(rs_quat_to_rotmat(rs_slerp(r.q[0], r.q[1], s)), R);
}

[ForceInline]
void rs_endpoint_pose(RsRow r, int k, float3x3 R, float3 t,
                      out float3x3 R_out, out float3 t_out) {
    float3x3 D = rs_quat_to_rotmat(r.q[k]);
    t_out = mul(D, t) + r.t[k];
    R_out = mul(D, R);
}

// One projection of a splat: its AABB (xyxy, unclamped), conic and opacity.
struct RsFootprint {
    float4 aabb;
    float3 conic;
    float opacity;
};

[ForceInline]
bool rs_valid(RsFootprint f) {
    return f.aabb.z > f.aabb.x && f.aabb.w > f.aabb.y;
}

// Widen mid-row footprint fp[0] over fp[1], fp[2] (first, last row), as
// rs_merge_footprints in core/RollingShutter.cuh. Returns the footprint
// depth/colour come from, -1 if none is valid.
[ForceInline]
int rs_merge_footprints(RsFootprint fp[3], inout float4 aabb, inout float3 conic,
                        inout float opacity) {
    int ref = -1;
    float4 U = float4(1e30f, 1e30f, -1e30f, -1e30f);
    [ForceUnroll]
    for (int k = 0; k < 3; k++) {
        if (!rs_valid(fp[k])) continue;
        if (ref < 0) ref = k;
        U.xy = min(U.xy, fp[k].aabb.xy);
        U.zw = max(U.zw, fp[k].aabb.zw);
    }
    if (ref < 0) return -1;
    aabb = U;
    opacity = fp[ref].opacity;
    conic = fp[ref].conic;
    if (!(opacity > ALPHA_THRESHOLD)) return ref;

    // gamma = largest eigenvalue of Sigma_k * conic_ref: gamma * Sigma_ref contains every shape.
    float3 cr = fp[ref].conic;
    float det_r = cr.x * cr.z - cr.y * cr.y;
    if (!(det_r > 0.0f)) return ref;
    float sa = cr.z / det_r, sb = -cr.y / det_r, sc = cr.x / det_r;
    float gamma = 1.0f;
    float ux = 0.5f * (U.x + U.z), uy = 0.5f * (U.y + U.w);
    float rx = 0.0f, ry = 0.0f;
    [ForceUnroll]
    for (int k = 0; k < 3; k++) {
        if (!rs_valid(fp[k])) continue;
        rx = max(rx, abs(0.5f * (fp[k].aabb.x + fp[k].aabb.z) - ux));
        ry = max(ry, abs(0.5f * (fp[k].aabb.y + fp[k].aabb.w) - uy));
        if (k == ref) continue;
        float3 ck = fp[k].conic;
        float dk = ck.x * ck.z - ck.y * ck.y;
        if (!(dk > 0.0f)) continue;
        // eigenvalues of Sigma_k * conic_ref: trace and det of the product
        float ka = ck.z / dk, kb = -ck.y / dk, kc = ck.x / dk;
        float tr = ka * cr.x + 2.0f * kb * cr.y + kc * cr.z;
        float de = det_r / dk;
        gamma = max(gamma, 0.5f * (tr + sqrt(max(tr * tr - 4.0f * de, 0.0f))));
    }
    // Level set the culling tests use: x^T conic x <= L.
    float L = 2.0f * log(opacity / ALPHA_THRESHOLD);
    sa *= gamma * L; sb *= gamma * L; sc *= gamma * L;
    float da = 2.0f * rx * rx, dc = 2.0f * ry * ry;
    float trD = da + dc, trA = sa + sc;
    if (trD > 1e-8f * trA) {
        float pp = sqrt(trD / trA);
        sa = (1.0f + 1.0f / pp) * sa + (1.0f + pp) * da;
        sb = (1.0f + 1.0f / pp) * sb;
        sc = (1.0f + 1.0f / pp) * sc + (1.0f + pp) * dc;
    }
    float det = sa * sc - sb * sb;
    if (!(det > 0.0f)) return ref;
    conic = float3(L * sc / det, -L * sb / det, L * sa / det);
    return ref;
}
