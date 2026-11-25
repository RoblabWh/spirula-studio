// spirula metric360 -- a metric 360 dataset from a drone flight (app/Metric360.h).
// Stages that exist on disk are skipped, so an interrupted run resumes; sfm,
// geometry and train run as child processes of this executable.

#include "app/AppPaths.h"
#include "app/Metric360.h"
#include "app/Metric360Fisheye.h"
#include "app/Metric360Prep.h"
#include "app/Tools.h"
#include "app/gui/Subprocess.h"
#include "i18n/Locale.h"
#include "i18n/Message.h"
#include "i18n/catalog/Metric360.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

namespace MM = spirula::i18n::msg::metric360;
using spirula::i18n::format;

void help_row(const char* flags, const std::string& text, int col = 24) {
    std::string left = std::string("    ") + flags;
    if (spirula::i18n::display_width(left) >= col + 4) {
        std::fprintf(stderr, "%s\n", left.c_str());
        left.clear();
    }
    left = spirula::i18n::pad_to(left, col + 4);
    for (const std::string& line : spirula::i18n::wrap(text, 86 - col - 4)) {
        std::fprintf(stderr, "%s%s\n", left.c_str(), line.c_str());
        left.assign((size_t)col + 4, ' ');
    }
}

void usage() {
    const std::string prog = app::program_name();
    std::fprintf(stderr, "%s -- %s\n\n    %s\n\n", prog.c_str(), MM::tagline.get(),
                 format(MM::usage_line, {prog}).c_str());
    for (const auto* m : {&MM::usage_fisheye, &MM::usage_dataset}) {
        for (const std::string& l : spirula::i18n::wrap(m->get(), 80))
            std::fprintf(stderr, "    %s\n", l.c_str());
        std::fprintf(stderr, "\n");
    }
    help_row("--mode fisheye|equirect", MM::opt_mode.get());
    help_row("--out <dir>", MM::opt_out.get());
    help_row("--calib <file>", MM::opt_calib.get());
    help_row("--trajectory <file>", MM::opt_trajectory.get());
    help_row("--time-add <s>", MM::opt_time_add.get());
    help_row("--basalt <dir>", MM::opt_basalt.get());
    help_row("--vio-launcher <cmd>", MM::opt_vio_launcher.get());
    help_row("--vio-lens both|cam0|cam1", MM::opt_vio_lens.get());
    help_row("--vio-flight auto|all", MM::opt_vio_flight.get());
    help_row("--vio-imu-lowpass <hz>", MM::opt_vio_imu_lowpass.get());
    help_row("--vio-gyro-rest", MM::opt_vio_gyro_rest.get());
    help_row("--vio-init-gravity <s>", MM::opt_vio_init_gravity.get());
    help_row("--mask <file>", MM::opt_mask.get());
    help_row("--rs-calib <file>", MM::opt_rs_calib.get());
    help_row("--colmap <exe>", MM::opt_colmap.get());
    help_row("--colmap-launcher <cmd>", MM::opt_colmap_launcher.get());
    help_row("--insta360-sdk <dir>", MM::opt_sdk.get());
    help_row("--sdk-launcher <cmd>", MM::opt_sdk_launcher.get());
    help_row("--step-m <m>", MM::opt_step_m.get());
    help_row("--step-deg <deg>", MM::opt_step_deg.get());
    help_row("--depth-model <id>", MM::opt_depth_model.get());
    help_row("--max-depth <m>", MM::opt_max_depth.get());
    help_row("--train", MM::opt_train.get());
    help_row("--cap-max <n>", MM::opt_cap_max.get());
    help_row("--num-iterations <n>", MM::opt_num_iterations.get());
    help_row("--redo", MM::opt_redo.get());
}

std::string spirula_home() {
    const char* h = std::getenv("HOME");
    return h ? h : ".";
}

void say(const std::string& line) {
    std::printf("%s\n", line.c_str());
    std::fflush(stdout);
}

// This executable again with `args`; its output passes through line by line.
int child(const std::vector<std::string>& args) {
    std::vector<std::string> argv{app::exe_path(), "--lang",
                                  spirula::i18n::code(spirula::i18n::current())};
    argv.insert(argv.end(), args.begin(), args.end());
    static std::atomic<bool> never{false};
    return gui::run_process(argv, "", say, never);
}

// <dir>/<name>_mask.png for <dir>/<name>_calibration.json (or <name>.json).
std::string beside_calibration(const std::string& calib, const char* suffix) {
    std::string stem = fs::path(calib).stem().string();
    const std::string tag = "_calibration";
    if (stem.size() > tag.size() && stem.compare(stem.size() - tag.size(), tag.size(), tag) == 0)
        stem.resize(stem.size() - tag.size());
    return (fs::path(calib).parent_path() / (stem + suffix)).string();
}

// 29.97 as ffmpeg prints it is 30000/1001; the 0.003% matters over a long flight.
double exact_rate(double fps) {
    const double n = std::round(fps * 1.001);
    return std::fabs(fps * 1.001 - n) < 0.01 && std::fabs(fps - n) > 0.01 ? n * 1000 / 1001 : fps;
}

template <class Stage>
int run_fisheye(const app::M360Recording& rec, const fs::path& ds, const fs::path& vio, const std::string& calib,
                const std::string& trajectory, double time_add, double step_m, double step_deg,
                const std::string& mask, const std::string& rs_calib, const std::string& colmap,
                const std::string& colmap_launcher, const std::string& ffmpeg, Stage& stage) {
    app::M360FisheyeOptions o;
    o.out = ds.string();
    o.vio = vio.string();
    o.calibration = calib;
    o.trajectory = trajectory;
    o.time_add = time_add;
    o.lens10 = rec.lens10;
    o.lens00 = rec.lens00;
    o.ffmpeg = ffmpeg;
    o.fps = exact_rate(rec.fps);
    o.step_m = step_m;
    o.step_deg = step_deg;
    o.colmap = colmap;
    o.colmap_launcher = colmap_launcher;
    if (fs::exists(mask)) o.mask = mask;
    else say(format(MM::mask_none, {mask}));
    try {
        o.shutter = app::m360_read_rolling_shutter(rs_calib);
    } catch (const std::exception& e) {
        say(format(MM::failed, {rs_calib, e.what()}));
        return 2;
    }
    if (o.shutter.empty()) say(format(MM::rs_none, {rs_calib}));
    const fs::path work = ds / "colmap";
    int rc = stage(MM::stage_fisheye_frames, ds / "frames.csv", [&] {
        return app::m360_fisheye_frames(o, say) > 1 ? 0 : 1;
    });
    if (!rc) rc = stage(MM::stage_fisheye_poses, ds / "sparse_vio" / "0" / "images.txt", [&] {
        return app::m360_fisheye_vio_model(o, say) > 0 ? 0 : 1;
    });
    if (!rc) rc = stage(MM::stage_colmap_features, work / "pairs.txt", [&] { return app::m360_colmap_features(o, say); });
    if (!rc) rc = stage(MM::stage_colmap_match, work / "matched", [&] { return app::m360_colmap_match(o, say); });
    if (!rc) rc = stage(MM::stage_colmap_refine, work / "ba2" / "images.txt", [&] {
        return app::m360_colmap_refine(o, say);
    });
    if (!rc) rc = stage(MM::stage_fisheye_align, ds / "sparse" / "0" / "images.txt", [&] {
        return app::m360_fisheye_export(o, say) > 0 ? 0 : 1;
    });
    return rc;
}

}  // namespace

int spirula_metric360_main(int argc, char** argv) {
    app::set_program_name(argc > 0 ? argv[0] : nullptr, "spirula metric360");
    std::string dataset, calib, trajectory, depth_model = "moge2-vitl", out;
    std::string basalt = (fs::path(spirula_home()) / "basalt").string(), vio_launcher, sdk, sdk_launcher;
    std::string vio_lens = "both", mode = "fisheye", mask, rs_calib, colmap = "colmap", colmap_launcher;
    bool mask_set = false, rs_set = false;
    bool vio_flight_only = true;
    double vio_imu_lowpass = 0, vio_init_gravity = 0;
    bool vio_gyro_rest = false;
    double time_add = 10.0, max_depth = 20.0, step_m = 1.0, step_deg = 15.0;
    bool time_add_set = false;
    bool train = false, redo = false;
    long long cap_max = 3000000, num_iterations = 0;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
            return argv[++i];
        };
        try {
            if (a == "--help" || a == "-h") { usage(); return 0; }
            else if (a == "--calib") calib = next();
            else if (a == "--trajectory") trajectory = next();
            else if (a == "--time-add") time_add = std::stod(next()), time_add_set = true;
            else if (a == "--out") out = next();
            else if (a == "--basalt") basalt = next();
            else if (a == "--vio-launcher") vio_launcher = next();
            else if (a == "--vio-lens") vio_lens = next();
            else if (a == "--vio-flight") {
                const std::string v = next();
                if (v != "auto" && v != "all") throw std::runtime_error("--vio-flight: auto or all");
                vio_flight_only = v == "auto";
            }
            else if (a == "--vio-imu-lowpass") vio_imu_lowpass = std::stod(next());
            else if (a == "--vio-gyro-rest") vio_gyro_rest = true;
            else if (a == "--vio-init-gravity") vio_init_gravity = std::stod(next());
            else if (a == "--mode") mode = next();
            else if (a == "--mask") mask = next(), mask_set = true;
            else if (a == "--rs-calib") rs_calib = next(), rs_set = true;
            else if (a == "--colmap") colmap = next();
            else if (a == "--colmap-launcher") colmap_launcher = next();
            else if (a == "--insta360-sdk") sdk = next();
            else if (a == "--sdk-launcher") sdk_launcher = next();
            else if (a == "--step-m") step_m = std::stod(next());
            else if (a == "--step-deg") step_deg = std::stod(next());
            else if (a == "--depth-model") depth_model = next();
            else if (a == "--max-depth") max_depth = std::stod(next());
            else if (a == "--train") train = true;
            else if (a == "--cap-max") cap_max = std::stoll(next());
            else if (a == "--num-iterations") num_iterations = std::stoll(next());
            else if (a == "--redo") redo = true;
            else if (!a.empty() && a[0] == '-') { usage(); return 2; }
            else if (dataset.empty()) dataset = a;
            else { usage(); return 2; }
        } catch (const std::exception& e) {
            std::fprintf(stderr, "%s\n", e.what());
            return 2;
        }
    }
    if ((vio_lens != "both" && vio_lens != "cam0" && vio_lens != "cam1") ||
        (mode != "fisheye" && mode != "equirect")) {
        usage();
        return 2;
    }
    if (dataset.empty()) {
        std::fprintf(stderr, "%s\n", MM::err_no_dataset.get());
        return 2;
    }
    // A recording (.insv) runs the stages that make the dataset first.
    const bool from_insv = fs::path(dataset).extension() == ".insv";
    const bool fisheye = mode == "fisheye";
    if (fisheye && !from_insv) {
        std::fprintf(stderr, "%s\n", format(MM::failed, {dataset, format(MM::err_missing, {".insv"})}).c_str());
        return 2;
    }
    const fs::path ds = from_insv ? fs::path(out.empty() ? fs::path(dataset).replace_extension().string() + "_metric360" : out)
                                  : fs::path(dataset);
    if (!from_insv)
        for (const char* need : {"images", "frames.csv", "eq_extrinsic.json"})
            if (!fs::exists(ds / need)) {
                std::fprintf(stderr, "%s\n", format(MM::failed, {dataset, format(MM::err_missing, {need})}).c_str());
                return 2;
            }
    auto stage = [&](const spirula::i18n::Msg& name, const fs::path& product, auto&& body) -> int {
        if (!redo && fs::exists(product)) {
            say(format(MM::stage_skip, {name.get()}));
            return 0;
        }
        say(format(MM::stage, {name.get()}));
        try {
            const int rc = body();
            if (rc) say(format(MM::stage_failed, {name.get(), (long long)rc}));
            return rc;
        } catch (const std::exception& e) {
            say(format(MM::failed, {name.get(), e.what()}));
            return 1;
        }
    };
    // Basalt's stamps carry the export's 10 s shift and the camera time offset, also with --trajectory.
    if (!time_add_set && !calib.empty()) try {
        time_add = 10.0 + app::m360_read_basalt(calib).cam_time_offset;
    } catch (const std::exception& e) {
        say(format(MM::failed, {calib, e.what()}));
        return 2;
    }
    int rc = 0;
    if (from_insv) {
        const std::string ffmpeg = "ffmpeg";
        app::M360Recording rec;
        try {
            if (calib.empty()) throw std::runtime_error(format(MM::err_missing, {"--calib"}));
            rec = app::m360_find_recording(dataset, ffmpeg);
        } catch (const std::exception& e) {
            say(format(MM::failed, {dataset, e.what()}));
            return 2;
        }
        fs::create_directories(ds);
        const fs::path vio = ds / "vio";
        rc = stage(MM::stage_export, vio / "export.json", [&] {
            app::m360_export_euroc(rec, vio.string(), 960, 10.0, ffmpeg, say);
            return 0;
        });
        if (trajectory.empty()) {
            if (!rc) rc = stage(MM::stage_vio, vio / "trajectory.txt", [&] {
                app::M360BasaltOptions o;
                o.vio = vio.string();
                o.calibration = calib;
                o.basalt_vio = (fs::path(basalt) / "build" / "basalt_vio").string();
                o.config = (fs::path(basalt) / "data" / "euroc_config.json").string();
                o.launcher = vio_launcher;
                o.lens = vio_lens;
                o.flight_only = vio_flight_only;
                o.imu_lowpass_hz = vio_imu_lowpass;
                o.gyro_bias_at_rest = vio_gyro_rest;
                o.init_gravity_s = vio_init_gravity;
                return app::m360_run_basalt(o, say);
            });
            trajectory = (vio / "trajectory.txt").string();
        }
        if (fisheye) {
            if (!rc) rc = run_fisheye(rec, ds, vio, calib, trajectory, time_add, step_m, step_deg,
                                      mask_set ? mask : beside_calibration(calib, "_mask.png"),
                                      rs_set ? rs_calib : beside_calibration(calib, "_rolling_shutter.json"),
                                      colmap, colmap_launcher, ffmpeg, stage);
            if (!rc && train)
                rc = stage(MM::stage_train, ds / "outputs" / "metric360", [&] {
                    std::vector<std::string> args{
                        "train", "--data", ds.string(), "--data-format", "colmap", "--colmap-recon-dir",
                        "sparse/0", "--primitive", "3dgut", "--cap-max", std::to_string(cap_max),
                        "--output-dir-prefix", (ds / "outputs").string(), "--output-dir-name", "metric360",
                        "--keep-viewer-alive", "0"};
                    if (num_iterations > 0)
                        args.insert(args.end(), {"--num-iterations", std::to_string(num_iterations)});
                    return child(args);
                });
            if (!rc) say(format(MM::done, {ds.string()}));
            return rc;
        }
        if (!rc) rc = stage(MM::stage_stitch, ds / "frames.csv", [&] {
            app::M360KeyframeOptions ko;
            ko.vio = vio.string();
            ko.trajectory = trajectory;
            ko.time_add = time_add;
            ko.step_m = step_m;
            ko.step_deg = step_deg;
            const std::vector<long long> keys = app::m360_pick_keyframes(ko, say);
            app::M360SdkOptions so;
            so.sdk = sdk;
            so.launcher = sdk_launcher;
            return app::m360_stitch(so, rec, keys, ds.string(), say);
        });
    }
    if (!rc) rc = stage(MM::stage_poses, ds / "init_poses.txt", [&] {
        if (calib.empty() || trajectory.empty())
            throw std::runtime_error(format(MM::err_missing, {"--calib / --trajectory"}));
        app::M360PoseOptions o{ds.string(), calib, trajectory, time_add};
        return app::m360_write_vio_poses(o, say) > 0 ? 0 : 1;
    });
    if (!rc) rc = stage(MM::stage_sfm, ds / "sparse" / "0" / "images.bin", [&] {
        return child({"sfm", "auto", (ds / "images").string(), "-o", ds.string(),
                      "--camera-model", "equirectangular", "--pairs", "sequential",
                      "--init-poses", (ds / "init_poses.txt").string()});
    });
    if (!rc) rc = stage(MM::stage_ba, ds / "transforms_ba.json", [&] {
        return app::m360_write_ba_poses(ds.string(), say) > 0 ? 0 : 1;
    });
    if (!rc) rc = stage(MM::stage_depth, ds / "depths", [&] {
        fs::copy_file(ds / "transforms_ba.json", ds / "transforms.json",
                      fs::copy_options::overwrite_existing);
        return child({"geometry", ds.string(), "--model", depth_model, "--depth", "--depth-units",
                      "mm", "--ray-depth", "yes", "--max-size", "2048", "--face-res", "source"});
    });
    if (!rc) rc = stage(MM::stage_seed, ds / "sparse_pc.ply", [&] {
        app::M360SeedOptions o;
        o.out = ds.string();
        o.max_depth = max_depth;
        app::m360_write_seed(o, say);
        return 0;
    });
    if (!rc) {
        // The trainer reads transforms.json: the refined poses with the seed.
        const std::string t = (ds / "transforms_ba.json").string();
        std::string j;
        {
            std::FILE* f = std::fopen(t.c_str(), "rb");
            if (f) {
                char buf[65536];
                size_t n;
                while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) j.append(buf, n);
                std::fclose(f);
            }
        }
        const size_t at = j.find('{');
        if (at != std::string::npos && j.find("ply_file_path") == std::string::npos)
            j.insert(at + 1, "\n  \"ply_file_path\": \"sparse_pc.ply\",");
        std::FILE* f = std::fopen((ds / "transforms.json").string().c_str(), "wb");
        if (f) {
            std::fwrite(j.data(), 1, j.size(), f);
            std::fclose(f);
        }
    }
    if (!rc && train)
        rc = stage(MM::stage_train, ds / "outputs" / "metric360", [&] {
            std::vector<std::string> args{"train", "360-camera", "--data", ds.string(), "--data-format",
                                          "nerfstudio", "--depth-supervision-weight", "0.05",
                                          "--input-depth-is-ray-depth", "1", "--cap-max", std::to_string(cap_max),
                                          "--output-dir-prefix", (ds / "outputs").string(), "--output-dir-name",
                                          "metric360", "--keep-viewer-alive", "0"};
            // 0: the preset's step count.
            if (num_iterations > 0)
                args.insert(args.end(), {"--num-iterations", std::to_string(num_iterations)});
            return child(args);
        });
    if (!rc) say(format(MM::done, {ds.string()}));
    return rc;
}
