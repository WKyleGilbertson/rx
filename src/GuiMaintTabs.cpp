#include "RxshGuiState.hpp"
#include "RxshFormat.hpp"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include "imgui.h"

namespace {

constexpr float kDegToRadF = 3.14159265358979323846f / 180.0f;

void right_text(const char* text) {
    const float dx = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(text).x;
    if (dx > 0.0f) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + dx);
    ImGui::TextUnformatted(text);
}

bool is_prn_tracked_on_chan(const RxshGuiState& st, uint8_t prn, float* out_cn0 = nullptr) {
    const int cnt = std::min<int>(st.ui_chans.num_channels, L1IF_PROTO_MAX_CH);
    for (int c = 0; c < cnt; ++c) {
        const auto& ch = st.ui_chans.channels[c];
        if (ch.prn == prn && std::strncmp(ch.state_str, "IDLE", 4) != 0) {
            if (out_cn0) *out_cn0 = ch.cn0;
            return true;
        }
    }
    return false;
}

void draw_polar_skyplot(const RxshGuiState& st, const GuiPalette& pal) {
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float side = std::max(180.0f, std::min(avail.x, avail.y));
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 center(origin.x + avail.x * 0.5f, origin.y + avail.y * 0.5f);
    const float radius = std::max(60.0f, side * 0.43f);

    ImGui::InvisibleButton("skyplot_canvas", ImVec2(avail.x, std::max(avail.y, side)));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(origin, ImVec2(origin.x + avail.x, origin.y + std::max(avail.y, side)), pal.col_sky_bg_u32, 4.0f);
    dl->AddRect(origin, ImVec2(origin.x + avail.x, origin.y + std::max(avail.y, side)), pal.col_sky_grid_u32, 4.0f);

    // Elevation rings (0, 30, 60 deg)
    const float rings[3] = {1.0f, 2.0f / 3.0f, 1.0f / 3.0f};
    const char* ring_lbls[3] = {"0", "30", "60"};
    for (int i = 0; i < 3; ++i) {
        const float r = radius * rings[i];
        dl->AddCircle(center, r, pal.col_sky_grid_u32, 64, i == 0 ? 1.5f : 1.0f);
        dl->AddText(ImVec2(center.x + 3.0f, center.y - r + 2.0f), pal.col_sky_grid_u32, ring_lbls[i]);
    }
    // Azimuth spokes every 45 deg
    for (int deg = 0; deg < 360; deg += 45) {
        const float a = static_cast<float>(deg) * kDegToRadF;
        dl->AddLine(center, ImVec2(center.x + radius * std::sin(a), center.y - radius * std::cos(a)),
                    pal.col_sky_grid_u32, 1.0f);
    }
    dl->AddText(ImVec2(center.x - 4.0f, center.y - radius - 16.0f), pal.col_sky_text_u32, "N");
    dl->AddText(ImVec2(center.x + radius + 6.0f, center.y - 7.0f), pal.col_sky_text_u32, "E");
    dl->AddText(ImVec2(center.x - 4.0f, center.y + radius + 3.0f), pal.col_sky_text_u32, "S");
    dl->AddText(ImVec2(center.x - radius - 16.0f, center.y - 7.0f), pal.col_sky_text_u32, "W");

    if (!st.has_sky_map || st.sky_map.num_svs == 0U) {
        dl->AddText(ImVec2(origin.x + 10.0f, origin.y + 8.0f), pal.col_idle_u32,
                    "Requesting 0x17 SKY_MAP via 0x23 REQ_QUERY (1 Hz)...");
        return;
    }

    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const bool hovered_canvas = ImGui::IsItemHovered();
    const int cnt = std::min<int>(st.sky_map.num_svs, L1IF_SKY_MAX_SVS);

    for (int i = 0; i < cnt; ++i) {
        const auto& sv = st.sky_map.svs[i];
        if (sv.el_deg < 0.0f) continue;
        const float el_clamped = std::clamp(sv.el_deg, 0.0f, 90.0f);
        const float r = radius * (90.0f - el_clamped) / 90.0f;
        const float az_rad = sv.az_deg * kDegToRadF;
        const ImVec2 pos(center.x + r * std::sin(az_rad), center.y - r * std::cos(az_rad));

        const bool is_sbas = ((sv.flags & L1IF_SKY_FLAG_IS_SBAS) != 0U) || sv.prn >= 120U;
        float cn0 = 0.0f;
        const bool tracked = ((sv.flags & L1IF_SKY_FLAG_TRACKED) != 0U) || is_prn_tracked_on_chan(st, sv.prn, &cn0);
        const bool in_fix = st.is_prn_in_fix(sv.prn);
        const uint32_t col = in_fix ? pal.col_in_fix_u32 : (tracked ? pal.col_tracked_u32 : pal.col_sky_vis_u32);

        if (is_sbas) {
            const float d = 8.0f;
            ImVec2 pts[4] = {{pos.x, pos.y - d}, {pos.x + d, pos.y}, {pos.x, pos.y + d}, {pos.x - d, pos.y}};
            dl->AddConvexPolyFilled(pts, 4, col);
            dl->AddPolyline(pts, 4, pal.col_sky_text_u32, ImDrawFlags_Closed, 1.2f);
        } else {
            dl->AddCircleFilled(pos, 7.0f, col, 16);
            dl->AddCircle(pos, 7.0f, pal.col_sky_text_u32, 16, 1.2f);
        }
        char lbl[8];
        std::snprintf(lbl, sizeof(lbl), "%c%u", is_sbas ? 'W' : 'G', static_cast<unsigned>(sv.prn));
        dl->AddText(ImVec2(pos.x + 9.0f, pos.y - 7.0f), pal.col_sky_text_u32, lbl);

        if (hovered_canvas) {
            const float dx = mouse.x - pos.x, dy = mouse.y - pos.y;
            if ((dx * dx + dy * dy) <= 100.0f) {
                ImGui::BeginTooltip();
                ImGui::Text("%s PRN %u (%s)", is_sbas ? "WAAS GEO" : "GPS MEO",
                            static_cast<unsigned>(sv.prn),
                            in_fix ? "IN FIX" : (tracked ? "TRACKED" : "VISIBLE"));
                ImGui::Text("Az: %.1f deg | El: %.1f deg", sv.az_deg, sv.el_deg);
                if (cn0 > 0.0f) ImGui::Text("C/N0: %.1f dB-Hz", cn0);
                ImGui::Text("Almanac: %s | Ephemeris: %s",
                            (sv.flags & L1IF_SKY_FLAG_HAS_ALM) ? "Yes" : "No",
                            (sv.flags & L1IF_SKY_FLAG_HAS_EPH) ? "Yes" : "No");
                ImGui::EndTooltip();
            }
        }
    }
}

} // namespace

void render_gui_channels_tab(const RxshGuiState& st) {
    const GuiPalette pal = gui_get_palette(st.theme);
    int active_gps = 0, active_waas = 0;
    const int cnt = std::min<int>(st.ui_chans.num_channels > 0 ? st.ui_chans.num_channels : L1IF_PROTO_MAX_CH,
                                  L1IF_PROTO_MAX_CH);
    for (int c = 0; c < cnt; ++c) {
        const auto& ch = st.ui_chans.channels[c];
        if (ch.prn > 0U && std::strncmp(ch.state_str, "IDLE", 4) != 0) {
            if (ch.prn >= 120U) ++active_waas; else ++active_gps;
        }
    }
    ImGui::Text("Active Channels: %d GPS, %d WAAS | Epoch: %llu ms | Search: %u ms%s",
                active_gps, active_waas,
                static_cast<unsigned long long>(st.has_ui_chans ? st.ui_chans.epoch_counter_ms : st.status.epoch_counter_ms),
                static_cast<unsigned>(st.search_ms),
                (st.has_status && st.status.is_scanning) ? " [SCANNING]" : "");
    ImGui::Spacing();

    const ImGuiTableFlags tf = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                               ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY;
    if (ImGui::BeginTable("tbl_channels_8", 12, tf, ImVec2(0.0f, 0.0f))) {
        ImGui::TableSetupColumn("CH", ImGuiTableColumnFlags_WidthFixed, 34.0f);
        ImGui::TableSetupColumn("PRN", ImGuiTableColumnFlags_WidthFixed, 56.0f);
        ImGui::TableSetupColumn("State", ImGuiTableColumnFlags_WidthStretch, 0.10f);
        ImGui::TableSetupColumn("C/N0 (dB-Hz)", ImGuiTableColumnFlags_WidthStretch, 0.11f);
        ImGui::TableSetupColumn("PLI", ImGuiTableColumnFlags_WidthStretch, 0.08f);
        ImGui::TableSetupColumn("Doppler (Hz)", ImGuiTableColumnFlags_WidthStretch, 0.11f);
        ImGui::TableSetupColumn("Code Phase", ImGuiTableColumnFlags_WidthStretch, 0.11f);
        ImGui::TableSetupColumn("Prompt_I", ImGuiTableColumnFlags_WidthStretch, 0.10f);
        ImGui::TableSetupColumn("Prompt_Q", ImGuiTableColumnFlags_WidthStretch, 0.10f);
        ImGui::TableSetupColumn("Mag < A°", ImGuiTableColumnFlags_WidthStretch, 0.10f);
        ImGui::TableSetupColumn("SF", ImGuiTableColumnFlags_WidthFixed, 46.0f);
        ImGui::TableSetupColumn("Parity (P/F)", ImGuiTableColumnFlags_WidthStretch, 0.10f);
        ImGui::TableHeadersRow();

        for (int c = 0; c < cnt; ++c) {
            const auto& ch = st.ui_chans.channels[c];
            const bool idle = (ch.prn == 0U || std::strncmp(ch.state_str, "IDLE", 4) == 0);
            const bool in_fix = !idle && st.is_prn_in_fix(ch.prn);
            const ImVec4 col = gui_u32_to_vec4(idle ? pal.col_idle_u32 :
                                               (in_fix ? pal.col_in_fix_u32 : pal.col_tracked_u32));
            char st_str[10]{}, sf_str[6]{}, pi_buf[20] = "---", pq_buf[20] = "---", mag_buf[24] = "---";
            std::snprintf(st_str, sizeof(st_str), "%.*s", static_cast<int>(strnlen(ch.state_str, sizeof(ch.state_str))), ch.state_str);
            std::snprintf(sf_str, sizeof(sf_str), "%.*s", static_cast<int>(strnlen(ch.sf_str, sizeof(ch.sf_str))), ch.sf_str);
            if (!idle) {
                std::snprintf(pi_buf, sizeof(pi_buf), "%+ld", static_cast<long>(ch.i_prompt));
                std::snprintf(pq_buf, sizeof(pq_buf), "%+ld", static_cast<long>(ch.q_prompt));
                rxsh_format_mag_angle(ch.smooth_mag, ch.smooth_angle_deg, mag_buf, sizeof(mag_buf));
            }

            ImGui::TableNextRow();
            ImGui::PushStyleColor(ImGuiCol_Text, col);
            ImGui::TableNextColumn(); ImGui::Text("%u", static_cast<unsigned>(ch.ch_idx));
            ImGui::TableNextColumn(); if (idle) ImGui::TextUnformatted("---"); else ImGui::Text("%c%02u", ch.prn >= 120U ? 'W' : 'G', static_cast<unsigned>(ch.prn));
            ImGui::TableNextColumn(); ImGui::TextUnformatted(st_str[0] ? st_str : "IDLE");
            ImGui::TableNextColumn(); if (idle) ImGui::TextUnformatted("---"); else ImGui::Text("%5.1f", ch.cn0);
            ImGui::TableNextColumn(); if (idle) ImGui::TextUnformatted("---"); else ImGui::Text("%+.2f", ch.pli);
            ImGui::TableNextColumn(); if (idle) ImGui::TextUnformatted("---"); else ImGui::Text("%+8.1f", ch.doppler);
            ImGui::TableNextColumn(); if (idle) ImGui::TextUnformatted("---"); else ImGui::Text("%8.3f", ch.code_phase);
            ImGui::TableNextColumn(); right_text(pi_buf);
            ImGui::TableNextColumn(); right_text(pq_buf);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(mag_buf);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(sf_str[0] ? sf_str : "-");
            ImGui::TableNextColumn(); ImGui::Text("%u / %u", static_cast<unsigned>(ch.parity_pass),
                                                  static_cast<unsigned>(ch.parity_fail));
            ImGui::PopStyleColor();
        }
        ImGui::EndTable();
    }
}

void render_gui_skyplot_tab(RxshGuiState& st) {
    const auto now = std::chrono::steady_clock::now();
    if (st.last_sky_query_tx.time_since_epoch().count() == 0 ||
        std::chrono::duration_cast<std::chrono::milliseconds>(now - st.last_sky_query_tx).count() >= 1000) {
        st.last_sky_query_tx = now;
        st.send_req_query(PKT_TYPE_SKY_MAP);
    }

    const GuiPalette pal = gui_get_palette(st.theme);
    if (ImGui::BeginTable("sky_split", 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_Resizable, ImVec2(0.0f, 0.0f))) {
        ImGui::TableSetupColumn("Plot", ImGuiTableColumnFlags_WidthStretch, 0.56f);
        ImGui::TableSetupColumn("List", ImGuiTableColumnFlags_WidthStretch, 0.44f);
        ImGui::TableNextRow();

        ImGui::TableNextColumn();
        draw_polar_skyplot(st, pal);

        ImGui::TableNextColumn();
        ImGui::Text("Sky Map (0x17): %u SVs | Green=InFix, Yellow=Trkd, Blue=Vis",
                    st.has_sky_map ? static_cast<unsigned>(st.sky_map.num_svs) : 0U);
        const ImGuiTableFlags tf = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                                   ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY;
        if (ImGui::BeginTable("tbl_sky_list", 6, tf, ImVec2(0.0f, 0.0f))) {
            ImGui::TableSetupColumn("PRN", ImGuiTableColumnFlags_WidthFixed, 48.0f);
            ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 46.0f);
            ImGui::TableSetupColumn("Az", ImGuiTableColumnFlags_WidthStretch, 0.20f);
            ImGui::TableSetupColumn("El", ImGuiTableColumnFlags_WidthStretch, 0.20f);
            ImGui::TableSetupColumn("A/E", ImGuiTableColumnFlags_WidthFixed, 36.0f);
            ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthStretch, 0.32f);
            ImGui::TableHeadersRow();

            const int cnt = st.has_sky_map ? std::min<int>(st.sky_map.num_svs, L1IF_SKY_MAX_SVS) : 0;
            for (int i = 0; i < cnt; ++i) {
                const auto& sv = st.sky_map.svs[i];
                const bool is_sbas = ((sv.flags & L1IF_SKY_FLAG_IS_SBAS) != 0U) || sv.prn >= 120U;
                const bool tracked = ((sv.flags & L1IF_SKY_FLAG_TRACKED) != 0U) || is_prn_tracked_on_chan(st, sv.prn);
                const bool in_fix = st.is_prn_in_fix(sv.prn);
                const ImVec4 col = gui_u32_to_vec4(in_fix ? pal.col_in_fix_u32 :
                                                   (tracked ? pal.col_tracked_u32 : pal.col_sky_vis_u32));
                ImGui::TableNextRow();
                ImGui::PushStyleColor(ImGuiCol_Text, col);
                ImGui::TableNextColumn(); ImGui::Text("%c%02u", is_sbas ? 'W' : 'G', static_cast<unsigned>(sv.prn));
                ImGui::TableNextColumn(); ImGui::TextUnformatted(is_sbas ? "WAAS" : "GPS");
                ImGui::TableNextColumn(); if (sv.el_deg > -89.0f) ImGui::Text("%5.1f", sv.az_deg); else ImGui::TextUnformatted("---");
                ImGui::TableNextColumn(); if (sv.el_deg > -89.0f) ImGui::Text("%4.1f", sv.el_deg); else ImGui::TextUnformatted("---");
                ImGui::TableNextColumn(); ImGui::Text("%c/%c", (sv.flags & L1IF_SKY_FLAG_HAS_ALM) ? 'Y' : '-',
                                                      (sv.flags & L1IF_SKY_FLAG_HAS_EPH) ? 'Y' : '-');
                ImGui::TableNextColumn(); ImGui::TextUnformatted(in_fix ? "IN FIX" : (tracked ? "TRACKED" : "VISIBLE"));
                ImGui::PopStyleColor();
            }
            ImGui::EndTable();
        }
        ImGui::EndTable();
    }
}

void render_gui_sys_log_drawer(RxshGuiState& st) {
    static std::string s_log_buf;
    static bool s_log_active = false;

    if (!s_log_active) {
        s_log_buf.clear();
        for (const auto& entry : st.log_ring) {
            s_log_buf += '[';
            s_log_buf += entry.time_str;
            s_log_buf += "] ";
            s_log_buf += entry.text;
            s_log_buf += '\n';
        }
    }

    char hdr[64];
    std::snprintf(hdr, sizeof(hdr), "%s SYS LOG (0x18) [%zu]###syslog_toggle",
                  st.log_drawer_open ? "v" : ">", st.log_ring.size());
    if (ImGui::Button(hdr)) st.log_drawer_open = !st.log_drawer_open;
    ImGui::SameLine();
    ImGui::Checkbox("Auto-scroll", &st.log_auto_scroll);
    ImGui::SameLine();
    if (ImGui::SmallButton("Copy Log")) ImGui::SetClipboardText(s_log_buf.c_str());
    ImGui::SameLine();
    if (ImGui::SmallButton("Clear")) { st.log_ring.clear(); s_log_buf.clear(); }

    if (!st.log_drawer_open) return;

    const float log_h = ImGui::GetTextLineHeightWithSpacing() * 6.0f + 12.0f;
    const float line_h = ImGui::GetTextLineHeight();
    const float text_h = std::max(log_h - 10.0f, line_h * static_cast<float>(std::max<size_t>(st.log_ring.size(), 1U)) + 8.0f);

    ImGui::BeginChild("sys_log_scroll", ImVec2(0.0f, log_h), ImGuiChildFlags_Borders,
                      ImGuiWindowFlags_HorizontalScrollbar);
    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(2.0f, 2.0f));
    ImGui::InputTextMultiline("##sys_log_text", s_log_buf.data(), s_log_buf.size() + 1U,
                              ImVec2(-FLT_MIN, text_h), ImGuiInputTextFlags_ReadOnly);
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor();
    s_log_active = ImGui::IsItemActive();
    if (ImGui::BeginPopupContextItem()) {
        if (ImGui::MenuItem("Copy Log")) ImGui::SetClipboardText(s_log_buf.c_str());
        ImGui::EndPopup();
    }
    if (st.log_auto_scroll && !s_log_active && ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 8.0f) {
        ImGui::SetScrollHereY(1.0f);
    }
    ImGui::EndChild();
}
