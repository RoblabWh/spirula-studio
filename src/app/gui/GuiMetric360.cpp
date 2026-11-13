// The "metric 360 from a drone flight" screen: the options of
// `spirula metric360`, run as a child by Metric360Runner.

#include "app/gui/GuiApp.h"
#include "app/gui/FileDialog.h"
#include "app/gui/Ui.h"
#include "i18n/catalog/Dataset.h"
#include "i18n/catalog/Gui.h"
#include "i18n/catalog/Metric360.h"

#include <filesystem>
#include <string>

namespace gui {
namespace {

namespace msg = spirula::i18n::msg::gui;
namespace dmsg = spirula::i18n::msg::dataset;
namespace M = spirula::i18n::msg::metric360;
using spirula::i18n::Msg;

const ImVec4 kWarn(0.95f, 0.75f, 0.30f, 1.0f);
const ImVec4 kDim(0.6f, 0.6f, 0.6f, 1.0f);

}  // namespace

void GuiApp::draw_metric360() {
    if (ui::Button(msg::back_home)) request_go_home();
    ImGui::SameLine();
    ui::Text(M::gui_title);

    const bool running = _m360.busy();
    const float log_h = log_height(ImGui::GetContentRegionAvail().y);
    ImGui::BeginChild("##m360body", ImVec2(0, body_height(log_h)));

    ImGui::BeginDisabled(running);
    // A path row is [field][...][label], the field taking what the rest leaves.
    auto path_row = [&](const char* id, std::string* value, const Msg& label, const Msg& help,
                        PickAction pick, FileDialog::Mode mode,
                        std::initializer_list<std::string> ext) {
        const float w = 60.0f + 2.0f * ImGui::GetStyle().ItemSpacing.x + ImGui::CalcTextSize(label.get()).x;
        ImGui::SetNextItemWidth(-w);
        ui::InputTextRaw(id, value);
        ImGui::SameLine();
        ImGui::PushID(id);
        if (ui::ButtonRaw("...", ImVec2(60, 0))) open_pick(pick, label.get(), mode, ext);
        ImGui::PopID();
        ImGui::SameLine();
        ui::Text(label);
        ui::help_on_hover(help);
    };
    ui::SeparatorText(M::gui_section_input);
    path_row("##m360rec", &_m360_job.recording, M::gui_recording, M::gui_recording_help,
             PickAction::M360Recording, FileDialog::Mode::File, {".insv"});
    path_row("##m360cal", &_m360_job.calibration, M::gui_calib, M::opt_calib,
             PickAction::M360Calib, FileDialog::Mode::File, {".json"});
    path_row("##m360out", &_m360_job.output, M::gui_output, M::opt_out, PickAction::M360Output,
             FileDialog::Mode::Folder, {});

    ui::SeparatorText(M::gui_section_tools);
    path_row("##m360basalt", &_m360_job.basalt, M::gui_basalt, M::opt_basalt,
             PickAction::M360Basalt, FileDialog::Mode::Folder, {});
    ImGui::SetNextItemWidth(-ImGui::CalcTextSize(M::gui_vio_launcher.get()).x - 10);
    ui::InputTextRaw("##m360vl", &_m360_job.vio_launcher);
    ImGui::SameLine();
    ui::Text(M::gui_vio_launcher);
    ui::help_on_hover(M::opt_vio_launcher);
    ImGui::SetNextItemWidth(-ImGui::CalcTextSize(M::gui_vio_lens.get()).x - 10);
    if (ui::BeginComboRaw("##m360lens", _m360_job.vio_lens.c_str())) {
        for (const char* l : {"both", "cam0", "cam1"})
            if (ui::SelectableRaw(l, _m360_job.vio_lens == l)) _m360_job.vio_lens = l;
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    ui::Text(M::gui_vio_lens);
    ui::help_on_hover(M::opt_vio_lens);
    path_row("##m360sdk", &_m360_job.sdk, M::gui_sdk, M::opt_sdk, PickAction::M360Sdk,
             FileDialog::Mode::Folder, {});
    ImGui::SetNextItemWidth(-ImGui::CalcTextSize(M::gui_sdk_launcher.get()).x - 10);
    ui::InputTextRaw("##m360sl", &_m360_job.sdk_launcher);
    ImGui::SameLine();
    ui::Text(M::gui_sdk_launcher);
    ui::help_on_hover(M::opt_sdk_launcher);
    // The SDK is Insta360's and licensed by them: the user brings it.
    const bool sdk_ok = !_m360_job.sdk.empty() &&
                        std::filesystem::exists(std::filesystem::path(_m360_job.sdk) / "bin" / "MediaSDKTest");
    ui::TextColoredWrapped(sdk_ok ? kDim : kWarn, M::gui_sdk_hint);

    ui::SeparatorText(M::gui_section_keyframes);
    ImGui::SetNextItemWidth(160);
    ui::InputFloat(M::gui_step_m, &_m360_job.step_m, 0.1f, 0.5f, "%.2f");
    ui::help_on_hover(M::opt_step_m);
    ImGui::SetNextItemWidth(160);
    ui::InputFloat(M::gui_step_deg, &_m360_job.step_deg, 1.0f, 5.0f, "%.0f");
    ui::help_on_hover(M::opt_step_deg);
    ui::Checkbox(M::gui_train, &_m360_job.train);
    ui::help_on_hover(M::opt_train);
    ImGui::EndDisabled();

    ImGui::Spacing();
    if (running) {
        const float p = _m360.progress();
        ui::ProgressBar(p >= 0 ? p : 0.0f, ImVec2(-1, 0), M::gui_running);
        const std::string st = _m360.stage();
        if (!st.empty()) ui::TextDisabledRaw(st);
        if (ui::Button(M::gui_cancel)) _m360.cancel();
    } else {
        const bool ready = !_m360_job.recording.empty() && !_m360_job.calibration.empty() && sdk_ok;
        ImGui::BeginDisabled(!ready || native_work_busy());
        if (ui::Button(M::gui_start, ImVec2(220, 34))) {
            _m360.start(_m360_job);
            save_settings();
        }
        ImGui::EndDisabled();
        switch (_m360.state()) {
            case Metric360Runner::State::Done:
                ui::TextColored(kDim, M::gui_done);
                ui::TextDisabledRaw(_m360.output_path());
                if (ui::Button(M::gui_open)) request_open_dataset(_m360.output_path());
                break;
            case Metric360Runner::State::Failed:
                ui::TextColored(ImVec4(1, 0.5f, 0.5f, 1), M::gui_failed_title);
                ui::TextDisabledRaw(_m360.error());
                break;
            case Metric360Runner::State::Cancelled:
                ui::TextColored(kDim, dmsg::cancelled);
                break;
            default:
                break;
        }
    }
    ImGui::EndChild();
    draw_log_panel(log_h);
}

}  // namespace gui
