// map/TrajectoryPriors.h on a synthetic odometry path: the factors it states
// hold a model that is the trajectory turned about z (yaw is not observable to
// odometry), and reject the same model scaled, which is what keeps the metric.
//
//   sfm_trajectory_prior_test
//
// Prints FAIL lines and returns the count.
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "sfm/core/Pose.h"
#include "sfm/map/TrajectoryPriors.h"
#include "sfm/tests/TestMain.h"

namespace {
using namespace sfm;

int fails = 0;
void check(bool ok, const std::string& what) {
    std::printf("  %s: %s\n", ok ? "ok  " : "FAIL", what.c_str());
    if (!ok) fails++;
}

Mat3 rotZ(double a) { return {std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1}; }
Mat3 rotX(double a) { return {1, 0, 0, 0, std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a)}; }

// A pose (world -> camera) from a camera-to-world rotation and a centre.
Pose poseAt(const Mat3& R_wc, const Vec3& c) {
    const Mat3 R = transpose(R_wc);
    return {R, mul(R, c) * -1.0};
}

// The residuals of every factor on `poses`, in sigmas, worst one.
double worst(const PosePriors& pr, const std::vector<Pose>& poses) {
    double w = 0;
    for (const PriorRotation& r : pr.rotations) {
        const Mat3 E = mul(transpose(mul(r.R_ji, poses[r.i].R)), poses[r.j].R);
        w = std::max(w, rotationToAngleAxis(E).norm() / r.sigma);
    }
    for (const PriorCentre& c : pr.centres) {
        Vec3 s = c.b * -1.0;
        for (int k = 0; k < c.n; k++) s = s + mul(c.A[k], cameraCenter(poses[c.img[k]]));
        w = std::max({w, std::fabs(s.x) / c.sigma.x, std::fabs(s.y) / c.sigma.y,
                      std::fabs(s.z) / c.sigma.z});
    }
    for (const PriorUp& u : pr.ups) {
        const Vec3 seen = mul(poses[u.i].R, pr.up_w);
        const Vec3 x = seen.cross(u.u);
        w = std::max(w, std::asin(std::min(1.0, x.norm())) / u.sigma);
    }
    return w;
}

int run(int, char**) {
    // A 20-image path along a curve, camera looking forward, tilted 10 deg.
    std::vector<Pose> vio;
    for (int i = 0; i < 20; i++) {
        const double a = 0.15 * i;
        vio.push_back(poseAt(mul(rotZ(a), rotX(1.4)), {3 * std::sin(a), 3 * (1 - std::cos(a)), 1.5}));
    }
    TrajectoryPriors tp(vio, std::vector<bool>(vio.size(), true));
    std::vector<PosedImage> imgs;
    for (uint32_t i = 0; i < vio.size(); i++) imgs.push_back({i, 1, vio[i]});

    PosePriors pr = tp.factors(imgs);
    check(pr.rotations.size() == 19 && pr.centres.size() == 19 && pr.ups.size() == 20,
          "one rotation and one step per neighbouring pair, one up per image");
    check(worst(pr, vio) < 1e-9, "the trajectory itself satisfies every factor");

    // Turned about the vertical and moved: odometry cannot tell, so neither may its priors.
    std::vector<Pose> yawed;
    std::vector<PosedImage> yimgs;
    for (uint32_t i = 0; i < vio.size(); i++) {
        const Mat3 R_wc = mul(rotZ(0.7), transpose(vio[i].R));
        const Vec3 c = mul(rotZ(0.7), cameraCenter(vio[i])) + Vec3{5, -2, 0};
        yawed.push_back(poseAt(R_wc, c));
        yimgs.push_back({i, 1, yawed.back()});
    }
    check(worst(tp.factors(yimgs), yawed) < 1e-9, "a yawed, shifted copy satisfies them as well");

    // Scaled by 1.1: every step is 10 % long, which the step factors must see.
    std::vector<Pose> scaled;
    std::vector<PosedImage> simgs;
    for (uint32_t i = 0; i < vio.size(); i++) {
        scaled.push_back(poseAt(transpose(vio[i].R), cameraCenter(vio[i]) * 1.1));
        simgs.push_back({i, 1, scaled.back()});
    }
    const double ws = worst(tp.factors(simgs), scaled);
    check(ws > 1.0, "a 10 % scaled copy is off by " + std::to_string(ws) + " sigma");

    // Tilted by 5 deg about x: the up factors must object.
    std::vector<Pose> tilted;
    std::vector<PosedImage> timgs;
    for (uint32_t i = 0; i < vio.size(); i++) {
        tilted.push_back(poseAt(mul(rotX(5 * M_PI / 180), transpose(vio[i].R)),
                                mul(rotX(5 * M_PI / 180), cameraCenter(vio[i]))));
        timgs.push_back({i, 1, tilted.back()});
    }
    const double wt = worst(tp.factors(timgs), tilted);
    check(wt > 5.0, "a 5 deg tilt is off by " + std::to_string(wt) + " sigma");

    const std::vector<uint32_t> nb = tp.neighbours(10);
    check(nb.size() == 8 && nb[0] == 9 && nb[1] == 11, "neighbours: nearest first, four each side");
    Mat3 R;
    double sig = 0;
    check(tp.relativeRotation(0, 4, R, sig) && std::fabs(sig - 2 * 0.3 * M_PI / 180) < 1e-12,
          "relative rotation sigma grows with the square root of the steps");

    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails;
}

}  // namespace

int main(int argc, char** argv) { return sfmTestMain(argc, argv, run); }
