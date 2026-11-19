// Rolling-shutter camera rows on the device: the pose a pixel was exposed at,
// and the screen footprint a splat sweeps over the readout. Layout and units:
// core/Common.cuh (kRollingShutterParams); docs/notes/rolling-shutter.md.
#pragma once

#include "core/Common.cuh"

#ifdef __CUDACC__

struct RsQuat { float w, x, y, z; };

struct RollingShutterRow {
    int type;          // RollingShutterType
    RsQuat q[2];       // first / last row, delta w2c rotation applied after the mid pose
    float3 t[2];       // first / last row, delta translation, camera frame
};

__device__ __forceinline__ RollingShutterRow rs_load_row(const float* rs) {
    RollingShutterRow r;
    r.type = (int)rs[0];
    for (int k = 0; k < 2; k++) {
        const float* p = rs + 1 + 7 * k;
        r.q[k] = {p[0], p[1], p[2], p[3]};
        r.t[k] = make_float3(p[4], p[5], p[6]);
    }
    return r;
}

__device__ __forceinline__ float3x3 rs_quat_to_rotmat(RsQuat q) {
    const float w = q.w, x = q.x, y = q.y, z = q.z;
    float3x3 R;
    R[0] = make_float3(1.f - 2.f * (y * y + z * z), 2.f * (x * y - w * z), 2.f * (x * z + w * y));
    R[1] = make_float3(2.f * (x * y + w * z), 1.f - 2.f * (x * x + z * z), 2.f * (y * z - w * x));
    R[2] = make_float3(2.f * (x * z - w * y), 2.f * (y * z + w * x), 1.f - 2.f * (x * x + y * y));
    return R;
}

// Shortest-arc slerp; nlerp where the arc is too short for acos to resolve.
__device__ __forceinline__ RsQuat rs_slerp(RsQuat a, RsQuat b, float s) {
    float d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (d < 0.f) { b = {-b.w, -b.x, -b.y, -b.z}; d = -d; }
    float wa = 1.f - s, wb = s;
    if (d < 0.9995f) {
        const float th = acosf(d), inv = 1.f / sinf(th);
        wa = sinf(wa * th) * inv;
        wb = sinf(wb * th) * inv;
    }
    RsQuat q = {wa * a.w + wb * b.w, wa * a.x + wb * b.x,
                wa * a.y + wb * b.y, wa * a.z + wb * b.z};
    const float n = rsqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w * n, q.x * n, q.y * n, q.z * n};
}

__device__ __forceinline__ float3x3 rs_matmul(const float3x3& A, const float3x3& B) {
    float3x3 C;
    for (int r = 0; r < 3; r++)
        C[r] = make_float3(
            A[r].x * B[0].x + A[r].y * B[1].x + A[r].z * B[2].x,
            A[r].x * B[0].y + A[r].y * B[1].y + A[r].z * B[2].y,
            A[r].x * B[0].z + A[r].y * B[1].z + A[r].z * B[2].z);
    return C;
}

__device__ __forceinline__ float3 rs_matvec(const float3x3& A, float3 v) {
    return make_float3(A[0].x * v.x + A[0].y * v.y + A[0].z * v.z,
                       A[1].x * v.x + A[1].y * v.y + A[1].z * v.z,
                       A[2].x * v.x + A[2].y * v.y + A[2].z * v.z);
}

// Relative frame time of pixel (col, row) in [0, 1], the time of the row (or
// column) as gsplat's shutter_relative_frame_time counts it.
__device__ __forceinline__ float rs_frame_time(int type, int col, int row,
                                               uint32_t width, uint32_t height) {
    const float h = (float)max((int)height - 1, 1), w = (float)max((int)width - 1, 1);
    switch (type) {
    case 1: return (float)row / h;
    case 2: return (float)col / w;
    case 3: return (float)((int)height - 1 - row) / h;
    case 4: return (float)((int)width - 1 - col) / w;
    default: return 0.5f;
    }
}

// World-to-camera at frame time s: rotation slerped and translation lerped
// between the first- and last-row poses, both composed onto the mid pose (R, t).
__device__ __forceinline__ void rs_pose_at(const RollingShutterRow& r, float s,
                                           const float3x3& R, float3 t,
                                           float3x3& R_out, float3& t_out) {
    const float3 t0 = rs_matvec(rs_quat_to_rotmat(r.q[0]), t);
    const float3 t1 = rs_matvec(rs_quat_to_rotmat(r.q[1]), t);
    t_out = make_float3(
        (1.f - s) * (t0.x + r.t[0].x) + s * (t1.x + r.t[1].x),
        (1.f - s) * (t0.y + r.t[0].y) + s * (t1.y + r.t[1].y),
        (1.f - s) * (t0.z + r.t[0].z) + s * (t1.z + r.t[1].z));
    R_out = rs_matmul(rs_quat_to_rotmat(rs_slerp(r.q[0], r.q[1], s)), R);
}

__device__ __forceinline__ void rs_endpoint_pose(const RollingShutterRow& r, int k,
                                                 const float3x3& R, float3 t,
                                                 float3x3& R_out, float3& t_out) {
    const float3x3 D = rs_quat_to_rotmat(r.q[k]);
    const float3 Dt = rs_matvec(D, t);
    t_out = make_float3(Dt.x + r.t[k].x, Dt.y + r.t[k].y, Dt.z + r.t[k].z);
    R_out = rs_matmul(D, R);
}

// One projection of a splat: its AABB (xyxy, unclamped), conic and opacity.
struct RsFootprint {
    float4 aabb;
    float3 conic;
    float opacity;
    __device__ bool valid() const { return aabb.z > aabb.x && aabb.w > aabb.y; }
};

// Widen mid-row footprint fp[0] over fp[1], fp[2] (first, last row): the largest shape
// Minkowski-summed ((1+1/p)A + (1+p)B) with the box of centre offsets, centred on the
// union AABB. Returns the footprint depth/colour come from, -1 if none is valid.
__device__ __forceinline__ int rs_merge_footprints(const RsFootprint fp[3],
                                                   float4& aabb, float3& conic,
                                                   float& opacity) {
    int ref = -1;
    float4 U = make_float4(1e30f, 1e30f, -1e30f, -1e30f);
    for (int k = 0; k < 3; k++) {
        if (!fp[k].valid()) continue;
        if (ref < 0) ref = k;
        U.x = fminf(U.x, fp[k].aabb.x); U.y = fminf(U.y, fp[k].aabb.y);
        U.z = fmaxf(U.z, fp[k].aabb.z); U.w = fmaxf(U.w, fp[k].aabb.w);
    }
    if (ref < 0) return -1;
    aabb = U;
    opacity = fp[ref].opacity;
    conic = fp[ref].conic;
    if (!(opacity > ALPHA_THRESHOLD)) return ref;

    // gamma = largest eigenvalue of Sigma_k * conic_ref: gamma * Sigma_ref contains every shape.
    const float3 cr = fp[ref].conic;
    const float det_r = cr.x * cr.z - cr.y * cr.y;
    if (!(det_r > 0.f)) return ref;
    float sa = cr.z / det_r, sb = -cr.y / det_r, sc = cr.x / det_r;
    float gamma = 1.f;
    const float ux = 0.5f * (U.x + U.z), uy = 0.5f * (U.y + U.w);
    float rx = 0.f, ry = 0.f;
    for (int k = 0; k < 3; k++) {
        if (!fp[k].valid()) continue;
        rx = fmaxf(rx, fabsf(0.5f * (fp[k].aabb.x + fp[k].aabb.z) - ux));
        ry = fmaxf(ry, fabsf(0.5f * (fp[k].aabb.y + fp[k].aabb.w) - uy));
        if (k == ref) continue;
        const float3 ck = fp[k].conic;
        const float dk = ck.x * ck.z - ck.y * ck.y;
        if (!(dk > 0.f)) continue;
        // eigenvalues of Sigma_k * conic_ref: trace and det of the product
        const float ka = ck.z / dk, kb = -ck.y / dk, kc = ck.x / dk;
        const float tr = ka * cr.x + 2.f * kb * cr.y + kc * cr.z;
        const float de = det_r / dk;
        gamma = fmaxf(gamma, 0.5f * (tr + sqrtf(fmaxf(tr * tr - 4.f * de, 0.f))));
    }
    // Level set the culling tests use: x^T conic x <= L.
    const float L = 2.f * __logf(opacity / ALPHA_THRESHOLD);
    sa *= gamma * L; sb *= gamma * L; sc *= gamma * L;
    const float da = 2.f * rx * rx, dc = 2.f * ry * ry;
    const float trD = da + dc, trA = sa + sc;
    if (trD > 1e-8f * trA) {
        const float p = sqrtf(trD / trA);
        sa = (1.f + 1.f / p) * sa + (1.f + p) * da;
        sb = (1.f + 1.f / p) * sb;
        sc = (1.f + 1.f / p) * sc + (1.f + p) * dc;
    }
    const float det = sa * sc - sb * sb;
    if (!(det > 0.f)) return ref;
    conic = make_float3(L * sc / det, -L * sb / det, L * sa / det);
    return ref;
}

#endif  // __CUDACC__
