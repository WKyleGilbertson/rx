#include "RxshGuiState.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "imgui.h"

namespace {

constexpr float kDegToRadF = 3.14159265358979323846f / 180.0f;

bool find_tracked_chan(const RxshGuiState& st, uint8_t prn,
                       float* out_cn0 = nullptr, float* out_dop = nullptr) {
    const int cnt = std::min<int>(st.ui_chans.num_channels, L1IF_PROTO_MAX_CH);
    for (int c = 0; c < cnt; ++c) {
        const auto& ch = st.ui_chans.channels[c];
        if (ch.prn == prn && std::strncmp(ch.state_str, "IDLE", 4) != 0) {
            if (out_cn0) *out_cn0 = ch.cn0;
            if (out_dop) *out_dop = ch.doppler;
            return true;
        }
    }
    return false;
}

void format_pcs_status(uint8_t scope, char* out, size_t cap) {
    const unsigned sc = (scope <= 2U) ? static_cast<unsigned>(scope) : 2U;
    std::snprintf(out, cap, "PCS S%u", sc);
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

    const float rings[3] = {1.0f, 2.0f / 3.0f, 1.0f / 3.0f};
    const char* ring_lbls[3] = {"0", "30", "60"};
    for (int i = 0; i < 3; ++i) {
        const float r = radius * rings[i];
        dl->AddCircle(center, r, pal.col_sky_grid_u32, 64, i == 0 ? 1.5f : 1.0f);
        dl->AddText(ImVec2(center.x + 3.0f, center.y - r + 2.0f), pal.col_sky_grid_u32, ring_lbls[i]);
    }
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
        float cn0 = 0.0f, dop = 0.0f;
        const bool on_ch = find_tracked_chan(st, sv.prn, &cn0, &dop);
        const bool tracked = ((sv.flags & L1IF_SKY_FLAG_TRACKED) != 0U) || on_ch;
        const bool in_fix = st.is_prn_in_fix(sv.prn);
        const bool has_pcs = !tracked && ((sv.flags & L1IF_SKY_FLAG_HAS_PCS) != 0U);
        const uint32_t col = in_fix ? pal.col_in_fix_u32 :
                             (tracked ? pal.col_tracked_u32 :
                             (has_pcs ? pal.col_sky_pcs_u32 : pal.col_sky_vis_u32));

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
                char pcs_lbl[12]{};
                if (has_pcs) format_pcs_status(sv.pcs_scope, pcs_lbl, sizeof(pcs_lbl));
                ImGui::BeginTooltip();
                ImGui::Text("%s PRN %u (%s)", is_sbas ? "WAAS GEO" : "GPS MEO",
                            static_cast<unsigned>(sv.prn),
                            in_fix ? "IN FIX" : (tracked ? "TRACKED" : (has_pcs ? pcs_lbl : "SKY VIS")));
                ImGui::Text("Az: %.1f deg | El: %.1f deg", sv.az_deg, sv.el_deg);
                if (on_ch) {
                    ImGui::Text("C/N0: %.1f dB-Hz | Dop: %+.1f Hz", cn0, dop);
                } else if (has_pcs) {
                    ImGui::Text("PCS SNR: %.1f (lin) | Dop: %+.1f Hz", sv.pcs_snr, sv.pcs_doppler_hz);
                }
                ImGui::Text("Almanac: %s | Ephemeris: %s",
                            (sv.flags & L1IF_SKY_FLAG_HAS_ALM) ? "Yes" : "No",
                            (sv.flags & L1IF_SKY_FLAG_HAS_EPH) ? "Yes" : "No");
                ImGui::EndTooltip();
            }
        }
    }
}

} // namespace

void render_gui_skyplot_tab(RxshGuiState& st) {
    const auto now = std::chrono::steady_clock::now();
    if (st.last_sky_query_tx.time_since_epoch().count() == 0 ||
        std::chrono::duration_cast<std::chrono::milliseconds>(now - st.last_sky_query_tx).count() >= 1000) {
        st.last_sky_query_tx = now;
        st.send_req_query(PKT_TYPE_SKY_MAP);
    }

    const GuiPalette pal = gui_get_palette(st.theme);
    if (ImGui::BeginTable("sky_split", 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_Resizable, ImVec2(0.0f, 0.0f))) {
        ImGui::TableSetupColumn("Plot", ImGuiTableColumnFlags_WidthStretch, 0.50f);
        ImGui::TableSetupColumn("List", ImGuiTableColumnFlags_WidthStretch, 0.50f);
        ImGui::TableNextRow();

        ImGui::TableNextColumn();
        draw_polar_skyplot(st, pal);

        ImGui::TableNextColumn();
        ImGui::Text("Sky Map (0x17): %u SVs | Grn=Fix, Yel=Trk, Cyn=PCS, Blu=Vis",
                    st.has_sky_map ? static_cast<unsigned>(st.sky_map.num_svs) : 0U);
        const ImGuiTableFlags tf = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                                   ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY;
        if (ImGui::BeginTable("tbl_sky_list", 8, tf, ImVec2(0.0f, 0.0f))) {
            ImGui::TableSetupColumn("PRN", ImGuiTableColumnFlags_WidthFixed, 44.0f);
            ImGui::TableSetupColumn("Type", ImGuiTableColumnFlags_WidthFixed, 42.0f);
            ImGui::TableSetupColumn("SNR", ImGuiTableColumnFlags_WidthStretch, 0.13f);
            ImGui::TableSetupColumn("Dop", ImGuiTableColumnFlags_WidthStretch, 0.17f);
            ImGui::TableSetupColumn("Az", ImGuiTableColumnFlags_WidthStretch, 0.13f);
            ImGui::TableSetupColumn("El", ImGuiTableColumnFlags_WidthStretch, 0.12f);
            ImGui::TableSetupColumn("A/E", ImGuiTableColumnFlags_WidthFixed, 34.0f);
            ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthStretch, 0.22f);
            ImGui::TableHeadersRow();

            const int cnt = st.has_sky_map ? std::min<int>(st.sky_map.num_svs, L1IF_SKY_MAX_SVS) : 0;
            for (int i = 0; i < cnt; ++i) {
                const auto& sv = st.sky_map.svs[i];
                const bool is_sbas = ((sv.flags & L1IF_SKY_FLAG_IS_SBAS) != 0U) || sv.prn >= 120U;
                float cn0 = 0.0f, dop = 0.0f;
                const bool on_ch = find_tracked_chan(st, sv.prn, &cn0, &dop);
                const bool tracked = ((sv.flags & L1IF_SKY_FLAG_TRACKED) != 0U) || on_ch;
                const bool in_fix = st.is_prn_in_fix(sv.prn);
                const bool has_pcs = !tracked && ((sv.flags & L1IF_SKY_FLAG_HAS_PCS) != 0U);
                const ImVec4 col = gui_u32_to_vec4(in_fix ? pal.col_in_fix_u32 :
                                                   (tracked ? pal.col_tracked_u32 :
                                                   (has_pcs ? pal.col_sky_pcs_u32 : pal.col_sky_vis_u32)));
                char status_buf[16]{};
                if (in_fix) std::snprintf(status_buf, sizeof(status_buf), "IN FIX");
                else if (tracked) std::snprintf(status_buf, sizeof(status_buf), "TRACKED");
                else if (has_pcs) format_pcs_status(sv.pcs_scope, status_buf, sizeof(status_buf));
                else std::snprintf(status_buf, sizeof(status_buf), "SKY VIS");

                ImGui::TableNextRow();
                ImGui::PushStyleColor(ImGuiCol_Text, col);
                ImGui::TableNextColumn(); ImGui::Text("%c%02u", is_sbas ? 'W' : 'G', static_cast<unsigned>(sv.prn));
                ImGui::TableNextColumn(); ImGui::TextUnformatted(is_sbas ? "WAAS" : "GPS");
                ImGui::TableNextColumn();
                if (on_ch) ImGui::Text("%4.1f", cn0);
                else if (has_pcs) ImGui::Text("%4.1f", sv.pcs_snr);
                else ImGui::TextUnformatted("---");
                ImGui::TableNextColumn();
                if (on_ch) ImGui::Text("%+7.1f", dop);
                else if (has_pcs) ImGui::Text("%+7.1f", sv.pcs_doppler_hz);
                else ImGui::TextUnformatted("---");
                ImGui::TableNextColumn(); if (sv.el_deg > -89.0f) ImGui::Text("%5.1f", sv.az_deg); else ImGui::TextUnformatted("---");
                ImGui::TableNextColumn(); if (sv.el_deg > -89.0f) ImGui::Text("%4.1f", sv.el_deg); else ImGui::TextUnformatted("---");
                ImGui::TableNextColumn(); ImGui::Text("%c/%c", (sv.flags & L1IF_SKY_FLAG_HAS_ALM) ? 'Y' : '-',
                                                      (sv.flags & L1IF_SKY_FLAG_HAS_EPH) ? 'Y' : '-');
                ImGui::TableNextColumn(); ImGui::TextUnformatted(status_buf);
                ImGui::PopStyleColor();
            }
            ImGui::EndTable();
        }
        ImGui::EndTable();
    }
}
