#pragma once

#include <cstdint>

struct ImVec4;

enum class GuiTheme : uint8_t {
    DARK    = 0, // High-contrast charcoal instrument theme (default)
    CLASSIC = 1, // Warm muted Trimble gray (#DCDAD3 bg / #ECEAE4 fields)
    LIGHT   = 2  // Crisp light instrument theme
};

struct GuiPalette {
    uint32_t col_in_fix_u32  = 0;
    uint32_t col_tracked_u32 = 0;
    uint32_t col_idle_u32    = 0;
    uint32_t col_warn_u32    = 0;
    uint32_t col_error_u32   = 0;
    uint32_t col_info_u32    = 0;
    uint32_t col_sky_bg_u32  = 0;
    uint32_t col_sky_grid_u32 = 0;
    uint32_t col_sky_text_u32 = 0;
    uint32_t col_sky_vis_u32 = 0;
    uint32_t col_sky_pcs_u32 = 0;
};

struct GuiScaleState {
    static constexpr int kNumScales = 4;
    int scale_idx = 1; // 0=0.90x, 1=1.00x, 2=1.15x, 3=1.25x
    bool ttf_loaded = false;
};

const char* gui_theme_name(GuiTheme theme);
GuiTheme gui_next_theme(GuiTheme theme);
void gui_apply_theme(GuiTheme theme);

GuiPalette gui_get_palette(GuiTheme theme);
ImVec4 gui_u32_to_vec4(uint32_t abgr);
void gui_draw_led(float radius, uint32_t fill_col, GuiTheme theme);
void gui_selectable_value(const char* id, const char* text,
                          const char* extra_label = nullptr, const char* extra_copy = nullptr);

void gui_init_font_and_scale(GuiScaleState& scale);
void gui_apply_scale(const GuiScaleState& scale);
void gui_cycle_scale(GuiScaleState& scale);
void gui_step_scale(GuiScaleState& scale, int delta);
void gui_reset_scale(GuiScaleState& scale);
const char* gui_scale_label(const GuiScaleState& scale);
