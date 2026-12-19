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

void right_text(const char* text) {
    const float dx = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(text).x;
    if (dx > 0.0f) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + dx);
    ImGui::TextUnformatted(text);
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
