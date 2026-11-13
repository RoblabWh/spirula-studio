// A metric trajectory (visual-inertial odometry) as a prior source: the poses
// the images were given at start (--init-poses) are held to each other, not
// to where they are. Consecutive images keep their relative rotation and their
// displacement in the first one's camera frame, which is what carries the
// odometry's scale, and every image its up. The images may correct the drift
// that accumulates along the path -- a loop that closes -- but not the scale.
// The displacement is re-expressed in the world through the current rotation
// on every call, since the mapper asks once per solve.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "sfm/core/PriorSource.h"

namespace sfm {

struct TrajectoryPriorOptions {
    double sigma_rot = 0.3 * M_PI / 180.0;   // radians per step
    double sigma_trans = 0.02;               // metres per step ...
    double sigma_trans_rel = 0.05;           // ... plus this share of its length
    double sigma_up = 0.5 * M_PI / 180.0;    // radians; 0 = no up factors
    int neighbours = 4;                      // steps either side
};

class TrajectoryPriors : public PriorSource {
public:
    // `poses[i]` is image i's odometry pose (world -> camera, world z up);
    // `valid[i]` false for an image the trajectory does not cover.
    TrajectoryPriors(std::vector<Pose> poses, std::vector<bool> valid,
                     TrajectoryPriorOptions opt = {})
        : poses_(std::move(poses)), valid_(std::move(valid)), opt_(opt) {
        for (uint32_t i = 0; i < valid_.size(); i++)
            if (valid_[i]) order_.push_back(i);
    }
    // Poses by image stem, indexed once the run's image order is known (bind).
    TrajectoryPriors(std::map<std::string, Pose> by_stem, TrajectoryPriorOptions opt = {})
        : by_stem_(std::move(by_stem)), opt_(opt) {}

    // Image i is `stems[i]`; returns how many the trajectory poses.
    size_t bind(const std::vector<std::string>& stems) {
        poses_.assign(stems.size(), Pose{});
        valid_.assign(stems.size(), false);
        order_.clear();
        for (uint32_t i = 0; i < stems.size(); i++) {
            auto it = by_stem_.find(stems[i]);
            if (it == by_stem_.end()) continue;
            poses_[i] = it->second;
            valid_[i] = true;
            order_.push_back(i);
        }
        return order_.size();
    }
    const Pose& pose(uint32_t img) const { return poses_[img]; }

    // The odometry's camera centre, for pairing images taken near each other.
    bool position(uint32_t img, Vec3& p) const override {
        if (!has(img)) return false;
        p = cameraCenter(poses_[img]);
        return true;
    }

    bool has(uint32_t img) const override { return img < valid_.size() && valid_[img]; }

    bool relativeRotation(uint32_t i, uint32_t j, Mat3& R_ji, double& sigma) const override {
        if (!has(i) || !has(j)) return false;
        R_ji = mul(poses_[j].R, transpose(poses_[i].R));
        sigma = opt_.sigma_rot * std::sqrt((double)std::max(1, steps(i, j)));
        return true;
    }

    std::vector<uint32_t> neighbours(uint32_t img) const override {
        std::vector<uint32_t> out;
        auto it = std::lower_bound(order_.begin(), order_.end(), img);
        if (it == order_.end() || *it != img) return out;
        const long k = it - order_.begin();
        for (int d = 1; d <= opt_.neighbours; d++)
            for (long s : {k - d, k + d})
                if (s >= 0 && s < (long)order_.size()) out.push_back(order_[s]);
        return out;
    }

    // Consecutive posed images (in image order) get a rotation and a
    // displacement factor, every posed image an up factor.
    PosePriors factors(const std::vector<PosedImage>& imgs) override {
        PosePriors pr;
        pr.up_w = {0, 0, 1};
        std::vector<const PosedImage*> on;
        for (const PosedImage& p : imgs)
            if (has(p.image)) on.push_back(&p);
        std::sort(on.begin(), on.end(),
                  [](const PosedImage* a, const PosedImage* b) { return a->image < b->image; });
        for (size_t k = 0; k + 1 < on.size(); k++) {
            const PosedImage& a = *on[k];
            const PosedImage& b = *on[k + 1];
            const Pose& va = poses_[a.image];
            const Pose& vb = poses_[b.image];
            PriorRotation r;
            r.i = a.image;
            r.j = b.image;
            relativeRotation(a.image, b.image, r.R_ji, r.sigma);
            pr.rotations.push_back(r);
            // b's centre seen from a's camera, then back into the world through
            // a's current rotation: the odometry's step, in this model's frame.
            const Vec3 d_cam = mul(va.R, cameraCenter(vb) - cameraCenter(va));
            PriorCentre c;
            c.n = 2;
            c.img[0] = a.image;
            c.img[1] = b.image;
            c.A[0] = scaled(mat3Identity(), -1.0);
            c.A[1] = mat3Identity();
            c.b = mul(transpose(a.pose.R), d_cam);
            const double s = opt_.sigma_trans + opt_.sigma_trans_rel * d_cam.norm();
            c.sigma = {s, s, s};
            pr.centres.push_back(c);
        }
        if (opt_.sigma_up > 0)
            for (const PosedImage* p : on) {
                PriorUp u;
                u.i = p->image;
                u.u = mul(poses_[p->image].R, pr.up_w);
                u.sigma = opt_.sigma_up;
                pr.ups.push_back(u);
            }
        return pr;
    }

private:
    int steps(uint32_t i, uint32_t j) const {
        auto a = std::lower_bound(order_.begin(), order_.end(), i);
        auto b = std::lower_bound(order_.begin(), order_.end(), j);
        return (int)std::abs(b - a);
    }
    static Mat3 scaled(Mat3 m, double s) {
        for (double& v : m) v *= s;
        return m;
    }

    std::map<std::string, Pose> by_stem_;
    std::vector<Pose> poses_;
    std::vector<bool> valid_;
    std::vector<uint32_t> order_;
    TrajectoryPriorOptions opt_;
};

}  // namespace sfm
