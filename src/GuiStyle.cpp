#include "GuiStyle.hpp"

#include <cfloat>
#include <cstdio>
#include <string>

#include "imgui.h"

namespace {

constexpr float kUiScales[GuiScaleState::kNumScales] = {0.90f, 1.00f, 1.15f, 1.25f};
constexpr const char* kUiScaleLabels[GuiScaleState::kNumScales] = {"0.90x", "1.00x", "1.15x", "1.25x"};

constexpr const char* kFontCandidates[] = {
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
    "/usr/share/fonts/TTF/DejaVuSans.ttf",
    "/System/Library/Fonts/Supplemental/Arial.ttf",
    "/System/Library/Fonts/Helvetica.ttc",
    "/mnt/c/Windows/Fonts/segoeui.ttf",
    "/mnt/c/Windows/Fonts/arial.ttf",
    "C:\\Windows\\Fonts\\segoeui.ttf",
    "C:\\Windows\\Fonts\\arial.ttf"
};

bool file_readable(const char* path) {
    FILE* fp = std::fopen(path, "rb");
    if (!fp) return false;
    std::fclose(fp);
    return true;
}

ImVec4 hex_rgb(uint8_t r, uint8_t g, uint8_t b, float a = 1.0f) {
    return ImVec4(static_cast<float>(r) / 255.0f,
                  static_cast<float>(g) / 255.0f,
                  static_cast<float>(b) / 255.0f, a);
}

} // namespace

const char* gui_theme_name(GuiTheme theme) {
    switch (theme) {
        case GuiTheme::DARK:    return "Dark";
        case GuiTheme::CLASSIC: return "Classic";
        case GuiTheme::LIGHT:   return "Light";
        default:                return "Dark";
    }
}

GuiTheme gui_next_theme(GuiTheme theme) {
    switch (theme) {
        case GuiTheme::DARK:    return GuiTheme::CLASSIC;
        case GuiTheme::CLASSIC: return GuiTheme::LIGHT;
        case GuiTheme::LIGHT:   return GuiTheme::DARK;
        default:                return GuiTheme::DARK;
    }
}

void gui_apply_theme(GuiTheme theme) {
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowRounding = 0.0f;
    s.ChildRounding = 3.0f;
    s.FrameRounding = 3.0f;
    s.TabRounding = 3.0f;
    s.FrameBorderSize = 1.0f;
    s.WindowBorderSize = 0.0f;
    s.FramePadding = ImVec2(6.0f, 3.0f);
    s.ItemSpacing = ImVec2(6.0f, 4.0f);

    if (theme == GuiTheme::DARK) {
        ImGui::StyleColorsDark();
        s.Colors[ImGuiCol_Text]          = hex_rgb(232, 236, 242);
        s.Colors[ImGuiCol_WindowBg]      = hex_rgb(24, 27, 32);
        s.Colors[ImGuiCol_ChildBg]       = hex_rgb(31, 35, 42);
        s.Colors[ImGuiCol_PopupBg]       = hex_rgb(34, 38, 46, 0.96f);
        s.Colors[ImGuiCol_FrameBg]       = hex_rgb(42, 47, 56);
        s.Colors[ImGuiCol_FrameBgHovered]= hex_rgb(54, 62, 74);
        s.Colors[ImGuiCol_Button]        = hex_rgb(48, 54, 65);
        s.Colors[ImGuiCol_ButtonHovered] = hex_rgb(64, 74, 90);
        s.Colors[ImGuiCol_ButtonActive]  = hex_rgb(76, 90, 112);
        s.Colors[ImGuiCol_TableHeaderBg] = hex_rgb(40, 46, 56);
        s.Colors[ImGuiCol_TableRowBg]    = hex_rgb(31, 35, 42);
        s.Colors[ImGuiCol_TableRowBgAlt] = hex_rgb(36, 41, 49);
        s.Colors[ImGuiCol_Border]        = hex_rgb(68, 76, 88, 0.85f);
        s.Colors[ImGuiCol_Separator]     = hex_rgb(64, 72, 84, 0.85f);
        s.Colors[ImGuiCol_Tab]           = hex_rgb(38, 43, 52);
        s.Colors[ImGuiCol_TabHovered]    = hex_rgb(58, 68, 84);
        s.Colors[ImGuiCol_TabSelected]   = hex_rgb(52, 62, 78);
    } else if (theme == GuiTheme::CLASSIC) {
        ImGui::StyleColorsLight();
        s.Colors[ImGuiCol_Text]          = hex_rgb(30, 32, 34);
        s.Colors[ImGuiCol_WindowBg]      = hex_rgb(0xDC, 0xDA, 0xD3); // #DCDAD3 warm Trimble gray
        s.Colors[ImGuiCol_ChildBg]       = hex_rgb(0xE5, 0xE3, 0xDC);
        s.Colors[ImGuiCol_PopupBg]       = hex_rgb(0xEC, 0xEA, 0xE4, 0.98f);
        s.Colors[ImGuiCol_FrameBg]       = hex_rgb(0xEC, 0xEA, 0xE4); // #ECEAE4 muted field
        s.Colors[ImGuiCol_FrameBgHovered]= hex_rgb(0xE0, 0xDD, 0xD4);
        s.Colors[ImGuiCol_Button]        = hex_rgb(0xCE, 0xCB, 0xC2);
        s.Colors[ImGuiCol_ButtonHovered] = hex_rgb(0xC0, 0xBD, 0xB3);
        s.Colors[ImGuiCol_ButtonActive]  = hex_rgb(0xB2, 0xAF, 0xA4);
        s.Colors[ImGuiCol_TableHeaderBg] = hex_rgb(0xD2, 0xCF, 0xC6);
        s.Colors[ImGuiCol_TableRowBg]    = hex_rgb(0xEC, 0xEA, 0xE4);
        s.Colors[ImGuiCol_TableRowBgAlt] = hex_rgb(0xE3, 0xE0, 0xD8);
        s.Colors[ImGuiCol_Border]        = hex_rgb(148, 145, 136, 0.90f);
        s.Colors[ImGuiCol_Separator]     = hex_rgb(154, 150, 142, 0.90f);
        s.Colors[ImGuiCol_Tab]           = hex_rgb(0xCC, 0xC9, 0xC0);
        s.Colors[ImGuiCol_TabHovered]    = hex_rgb(0xDB, 0xD8, 0xCF);
        s.Colors[ImGuiCol_TabSelected]   = hex_rgb(0xEC, 0xEA, 0xE4);
    } else {
        ImGui::StyleColorsLight();
        s.Colors[ImGuiCol_WindowBg]      = ImVec4(0.92f, 0.93f, 0.95f, 1.0f);
        s.Colors[ImGuiCol_ChildBg]       = ImVec4(0.98f, 0.99f, 1.00f, 1.0f);
        s.Colors[ImGuiCol_FrameBg]       = ImVec4(1.00f, 1.00f, 1.00f, 1.0f);
        s.Colors[ImGuiCol_TableHeaderBg] = ImVec4(0.86f, 0.89f, 0.93f, 1.0f);
        s.Colors[ImGuiCol_Border]        = ImVec4(0.68f, 0.72f, 0.78f, 0.90f);
        s.Colors[ImGuiCol_Button]        = ImVec4(0.85f, 0.88f, 0.92f, 1.0f);
        s.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.76f, 0.83f, 0.91f, 1.0f);
        s.Colors[ImGuiCol_Tab]           = ImVec4(0.83f, 0.86f, 0.90f, 1.0f);
        s.Colors[ImGuiCol_TabSelected]   = ImVec4(0.98f, 0.99f, 1.00f, 1.0f);
    }
}

GuiPalette gui_get_palette(GuiTheme theme) {
    if (theme == GuiTheme::DARK) {
        return GuiPalette{
            IM_COL32(72, 220, 118, 255),   // in_fix green
            IM_COL32(246, 198, 68, 255),   // tracked amber
            IM_COL32(138, 146, 158, 255),  // idle gray
            IM_COL32(248, 176, 56, 255),   // warn amber
            IM_COL32(240, 88, 88, 255),    // error red
            IM_COL32(110, 190, 255, 255),  // info blue
            IM_COL32(20, 23, 28, 255),     // sky bg
            IM_COL32(70, 80, 94, 255),     // sky grid
            IM_COL32(218, 224, 232, 255),  // sky text
            IM_COL32(112, 172, 236, 255),  // sky visible
            IM_COL32(96, 224, 236, 255)    // sky PCS cyan
        };
    }
    if (theme == GuiTheme::CLASSIC) {
        return GuiPalette{
            IM_COL32(16, 118, 46, 255),    // in_fix deep green
            IM_COL32(158, 98, 0, 255),     // tracked ochre-amber
            IM_COL32(114, 112, 106, 255),  // idle warm gray
            IM_COL32(172, 92, 0, 255),     // warn
            IM_COL32(178, 32, 32, 255),    // error
            IM_COL32(26, 78, 138, 255),    // info navy
            IM_COL32(0xEC, 0xEA, 0xE4, 255),
            IM_COL32(152, 148, 138, 255),
            IM_COL32(34, 36, 38, 255),
            IM_COL32(42, 102, 166, 255),
            IM_COL32(0, 122, 134, 255)
        };
    }
    return GuiPalette{
        IM_COL32(18, 128, 52, 255),
        IM_COL32(178, 118, 0, 255),
        IM_COL32(128, 134, 142, 255),
        IM_COL32(190, 110, 0, 255),
        IM_COL32(192, 36, 36, 255),
        IM_COL32(24, 96, 172, 255),
        IM_COL32(246, 248, 250, 255),
        IM_COL32(168, 178, 190, 255),
        IM_COL32(36, 42, 50, 255),
        IM_COL32(52, 118, 188, 255),
        IM_COL32(0, 132, 146, 255)
    };
}

ImVec4 gui_u32_to_vec4(uint32_t abgr) {
    return ImGui::ColorConvertU32ToFloat4(abgr);
}

void gui_draw_led(float radius, uint32_t fill_col, GuiTheme theme) {
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float line_h = ImGui::GetTextLineHeight();
    const ImVec2 center(p.x + radius + 2.0f, p.y + line_h * 0.5f);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddCircleFilled(center, radius, fill_col, 16);
    const uint32_t ring = (theme == GuiTheme::DARK) ? IM_COL32(204, 212, 224, 145)
                                                    : IM_COL32(64, 68, 74, 165);
    dl->AddCircle(center, radius, ring, 16, 1.2f);
    ImGui::Dummy(ImVec2(radius * 2.0f + 4.0f, line_h));
}

void gui_selectable_value(const char* id, const char* text,
                          const char* extra_label, const char* extra_copy) {
    static ImGuiID s_active_id = 0;
    static std::string s_frozen;

    const char* safe_text = text ? text : "";
    const ImGuiID wid = ImGui::GetID(id);
    const char* disp = (wid == s_active_id) ? s_frozen.c_str() : safe_text;

    char buf[256];
    std::snprintf(buf, sizeof(buf), "%s", disp);

    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
    ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
    ImGui::PushStyleColor(ImGuiCol_FrameBgActive, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0.0f, 0.0f));
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::InputText(id, buf, sizeof(buf), ImGuiInputTextFlags_ReadOnly);
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(3);

    if (ImGui::IsItemActive()) {
        if (s_active_id != wid) {
            s_active_id = wid;
            s_frozen = safe_text;
        }
    } else if (s_active_id == wid) {
        s_active_id = 0;
    }

    if (ImGui::BeginPopupContextItem()) {
        const char* copy_src = (s_active_id == wid) ? s_frozen.c_str() : safe_text;
        if (ImGui::MenuItem("Copy")) ImGui::SetClipboardText(copy_src);
        if (extra_label && extra_copy && ImGui::MenuItem(extra_label)) {
            ImGui::SetClipboardText(extra_copy);
        }
        ImGui::EndPopup();
    }
}

void gui_init_font_and_scale(GuiScaleState& scale) {
    ImGuiIO& io = ImGui::GetIO();
    scale.ttf_loaded = false;
    for (const char* path : kFontCandidates) {
        if (file_readable(path)) {
            if (io.Fonts->AddFontFromFileTTF(path, 17.0f) != nullptr) {
                scale.ttf_loaded = true;
                break;
            }
        }
    }
    if (!scale.ttf_loaded) {
        io.Fonts->AddFontDefault();
        scale.scale_idx = 2; // 1.15x fallback for default bitmap font
    } else {
        scale.scale_idx = 1; // 1.00x for 17 px TTF
    }
    gui_apply_scale(scale);
}

void gui_apply_scale(const GuiScaleState& scale) {
    const int idx = (scale.scale_idx >= 0 && scale.scale_idx < GuiScaleState::kNumScales) ? scale.scale_idx : 1;
    ImGui::GetIO().FontGlobalScale = kUiScales[idx];
}

void gui_cycle_scale(GuiScaleState& scale) {
    scale.scale_idx = (scale.scale_idx + 1) % GuiScaleState::kNumScales;
    gui_apply_scale(scale);
}

void gui_step_scale(GuiScaleState& scale, int delta) {
    int next = scale.scale_idx + delta;
    if (next < 0) next = 0;
    if (next >= GuiScaleState::kNumScales) next = GuiScaleState::kNumScales - 1;
    scale.scale_idx = next;
    gui_apply_scale(scale);
}

void gui_reset_scale(GuiScaleState& scale) {
    scale.scale_idx = 1; // 1.00x
    gui_apply_scale(scale);
}

const char* gui_scale_label(const GuiScaleState& scale) {
    const int idx = (scale.scale_idx >= 0 && scale.scale_idx < GuiScaleState::kNumScales) ? scale.scale_idx : 1;
    return kUiScaleLabels[idx];
}
