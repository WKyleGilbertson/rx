#include "RxshGuiState.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "imgui.h"

namespace {

void section_header(const char* title, const GuiPalette& pal) {
    ImGui::PushStyleColor(ImGuiCol_Text, gui_u32_to_vec4(pal.col_info_u32));
    ImGui::TextUnformatted(title);
    ImGui::PopStyleColor();
    ImGui::Separator();
}

void kv_row(const char* label, const char* value, const ImVec4* val_col = nullptr,
            const char* extra_lbl = nullptr, const char* extra_copy = nullptr) {
    ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextUnformatted(label);
    ImGui::TableNextColumn();
    if (val_col) ImGui::PushStyleColor(ImGuiCol_Text, *val_col);
    ImGui::PushID(label);
    gui_selectable_value("##v", value, extra_lbl, extra_copy);
    ImGui::PopID();
    if (val_col) ImGui::PopStyleColor();
}

void inline_kv(const char* label, const char* id, const char* value) {
    ImGui::TextUnformatted(label); ImGui::SameLine(0.0f, 4.0f); gui_selectable_value(id, value);
}

void ctx_copy_lla(const char* popup_id, bool ok, const char* lla_copy) {
    if (ok && ImGui::BeginPopupContextWindow(popup_id, ImGuiPopupFlags_MouseButtonRight | ImGuiPopupFlags_NoOpenOverItems)) {
        if (ImGui::MenuItem("Copy Lat, Lon, Alt")) ImGui::SetClipboardText(lla_copy);
        ImGui::EndPopup();
    }
}

bool begin_kv_table(const char* id, float k_weight = 0.44f) {
    if (!ImGui::BeginTable(id, 2, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_NoPadOuterX)) return false;
    ImGui::TableSetupColumn("K", ImGuiTableColumnFlags_WidthStretch, k_weight);
    ImGui::TableSetupColumn("V", ImGuiTableColumnFlags_WidthStretch, 1.0f - k_weight);
    return true;
}

void fmt_git(const char* src, size_t max_len, char* dst, size_t dst_len) {
    const size_t n = strnlen(src, max_len);
    std::snprintf(dst, dst_len, n == 0U ? "---" : "%.*s", static_cast<int>(n), src);
}

void render_col1_nav(const RxshGuiState& st, const GuiPalette& pal) {
    const bool fix_ok = st.has_pvt && st.pvt_fresh && st.pvt.nav_state >= L1IF_NAV_STATE_2D;
    const bool vel_ok = fix_ok && ((st.pvt.valid_mask & L1IF_PVT_VALID_HVEL) != 0U);
    const ImVec4 c_ok = gui_u32_to_vec4(pal.col_in_fix_u32);

    const float lh = ImGui::GetTextLineHeightWithSpacing();
    ImGui::BeginChild("mon_time", ImVec2(0.0f, lh * 5.8f + 16.0f), ImGuiChildFlags_Borders);
    section_header("TIME", pal);
    char date_buf[24]{}, time_buf[32]{}, week_buf[24]{}, tow_buf[32]{};
    const double tow = st.has_pvt ? st.pvt.rx_tow_sec : (st.has_sync_obs ? st.sync_obs.rx_tow_sec : 0.0);
    const bool utc_ok = gui_gps_to_utc(st.gps_week, tow, date_buf, sizeof(date_buf), time_buf, sizeof(time_buf));
    std::snprintf(week_buf, sizeof(week_buf), st.gps_week > 0U ? "%u" : "---", st.gps_week);
    if (tow > 0.0) std::snprintf(tow_buf, sizeof(tow_buf), "%.3f s", tow);
    else std::snprintf(tow_buf, sizeof(tow_buf), "---");
    if (begin_kv_table("tbl_time")) {
        kv_row("UTC Time", time_buf, utc_ok ? &c_ok : nullptr); kv_row("UTC Date", date_buf);
        kv_row("GPS Week", week_buf); kv_row("GPS TOW", tow_buf);
        ImGui::EndTable();
    }
    ImGui::EndChild();

    ImGui::BeginChild("mon_vel", ImVec2(0.0f, lh * 6.8f + 16.0f), ImGuiChildFlags_Borders);
    section_header("VELOCITY (ENU)", pal);
    char ve[24] = "---", vn[24] = "---", vu[24] = "---", spd[24] = "---", hdg[24] = "---";
    if (vel_ok) {
        std::snprintf(ve, sizeof(ve), "%+.3f m/s", st.pvt.v_east_mps);
        std::snprintf(vn, sizeof(vn), "%+.3f m/s", st.pvt.v_north_mps);
        std::snprintf(vu, sizeof(vu), "%+.3f m/s", st.pvt.v_up_mps);
        std::snprintf(spd, sizeof(spd), "%.3f m/s", st.pvt.speed_mps);
        std::snprintf(hdg, sizeof(hdg), "%.1f deg", st.pvt.heading_deg);
    }
    if (begin_kv_table("tbl_vel")) {
        kv_row("East", ve); kv_row("North", vn); kv_row("Up", vu);
        kv_row("Ground Speed", spd); kv_row("Heading", hdg);
        ImGui::EndTable();
    }
    ImGui::EndChild();

    ImGui::BeginChild("mon_pos", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders);
    section_header("POSITION (WGS-84)", pal);
    char lat_b[32] = "---", lon_b[32] = "---", alt_b[32] = "---", clk_b[32] = "---", lla_copy[64] = "---";
    if (fix_ok) {
        std::snprintf(lat_b, sizeof(lat_b), "%.6f deg %c", std::fabs(st.pvt.lat_deg), st.pvt.lat_deg >= 0.0 ? 'N' : 'S');
        std::snprintf(lon_b, sizeof(lon_b), "%.6f deg %c", std::fabs(st.pvt.lon_deg), st.pvt.lon_deg >= 0.0 ? 'E' : 'W');
        std::snprintf(alt_b, sizeof(alt_b), "%.2f m HAE", st.pvt.alt_m);
        std::snprintf(clk_b, sizeof(clk_b), "%+.3f us", st.pvt.clock_bias_m / 299.792458);
        std::snprintf(lla_copy, sizeof(lla_copy), "%.6f, %.6f, %.2f", st.pvt.lat_deg, st.pvt.lon_deg, st.pvt.alt_m);
    }
    const char* pos_xlbl = fix_ok ? "Copy Lat, Lon, Alt" : nullptr;
    if (begin_kv_table("tbl_pos")) {
        kv_row("Latitude", lat_b, fix_ok ? &c_ok : nullptr, pos_xlbl, lla_copy);
        kv_row("Longitude", lon_b, fix_ok ? &c_ok : nullptr, pos_xlbl, lla_copy);
        kv_row("Altitude", alt_b, fix_ok ? &c_ok : nullptr, pos_xlbl, lla_copy);
        kv_row("Clock Bias", clk_b, nullptr, pos_xlbl, lla_copy);
        ImGui::EndTable();
    }
    ctx_copy_lla("pos_ctx", fix_ok, lla_copy);
    ImGui::EndChild();
}

void render_col2_status(const RxshGuiState& st, const GuiPalette& pal) {
    const bool fix_ok = st.has_pvt && st.pvt_fresh && st.pvt.nav_state >= L1IF_NAV_STATE_2D;
    const float lh = ImGui::GetTextLineHeightWithSpacing();
    ImGui::BeginChild("mon_mode", ImVec2(0.0f, lh * 6.8f + 16.0f), ImGuiChildFlags_Borders);
    section_header("RECEIVER MODE & STATUS", pal);
    const char* nav_lbl = st.pvt_fresh ? gui_nav_state_str(st.pvt.nav_state) : "NO FIX";
    uint32_t nav_u32 = pal.col_idle_u32;
    if (st.pvt_fresh) {
        nav_u32 = (st.pvt.nav_state == L1IF_NAV_STATE_RAIM || st.pvt.nav_state == L1IF_NAV_STATE_SBAS)
                      ? pal.col_in_fix_u32
                      : (st.pvt.nav_state >= L1IF_NAV_STATE_2D ? pal.col_tracked_u32 : pal.col_error_u32);
    }
    const ImVec4 nav_col = gui_u32_to_vec4(nav_u32);
    char alm_b[24] = "---", waas_b[36], sv_b[24];
    if (st.has_status) {
        std::snprintf(alm_b, sizeof(alm_b), "%u / 32", static_cast<unsigned>(st.status.almanac_count));
        if (st.status.waas_mode >= 2U)
            std::snprintf(waas_b, sizeof(waas_b), "%s (%u SVs)", gui_waas_mode_str(st.status.waas_mode), static_cast<unsigned>(st.status.waas_applied));
        else std::snprintf(waas_b, sizeof(waas_b), "%s", gui_waas_mode_str(st.status.waas_mode));
    } else std::snprintf(waas_b, sizeof(waas_b), "%s", gui_waas_mode_str(st.active_waas_mode));
    std::snprintf(sv_b, sizeof(sv_b), "%u (%u WAAS)", fix_ok ? static_cast<unsigned>(st.pvt.num_sats) : 0U,
                  fix_ok ? static_cast<unsigned>(st.pvt.num_waas) : 0U);
    if (begin_kv_table("tbl_mode")) {
        kv_row("Nav State", nav_lbl, &nav_col);
        kv_row("Start Mode", st.has_status ? gui_start_mode_str(st.status.start_mode) : "---");
        kv_row("Almanac", alm_b); kv_row("WAAS Mode", waas_b); kv_row("SVs in Fix", sv_b);
        ImGui::EndTable();
    }
    ImGui::EndChild();

    ImGui::BeginChild("mon_dops", ImVec2(0.0f, lh * 4.2f + 16.0f), ImGuiChildFlags_Borders);
    section_header("DOPs & INTEGRITY", pal);
    auto fmt_dop = [](bool ok, float v, char* b, size_t n) {
        if (ok && v > 0.0f && std::isfinite(v)) std::snprintf(b, n, "%.2f", v); else std::snprintf(b, n, "---");
    };
    char pdop[16], hdop[16], vdop[16], tdop[16], hpl[24] = "---", vpl[24] = "---";
    fmt_dop(fix_ok, st.pvt.pdop, pdop, sizeof(pdop)); fmt_dop(fix_ok, st.pvt.hdop, hdop, sizeof(hdop));
    fmt_dop(fix_ok, st.pvt.vdop, vdop, sizeof(vdop)); fmt_dop(fix_ok && st.has_tdop, st.tdop, tdop, sizeof(tdop));
    if (fix_ok && st.pvt.hpl_m > 0.0f) std::snprintf(hpl, sizeof(hpl), "%.2f m", st.pvt.hpl_m);
    else if (fix_ok && st.pvt.pdop > 0.0f) std::snprintf(hpl, sizeof(hpl), "%.2f m*", 1.5f * st.pvt.pdop);
    if (fix_ok && st.pvt.vpl_m > 0.0f) std::snprintf(vpl, sizeof(vpl), "%.2f m", st.pvt.vpl_m);
    else if (fix_ok && st.pvt.pdop > 0.0f) std::snprintf(vpl, sizeof(vpl), "%.2f m*", 2.5f * st.pvt.pdop);
    if (ImGui::BeginTable("tbl_dops", 4, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX)) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); inline_kv("PDOP:", "##pdop", pdop);
        ImGui::TableNextColumn(); inline_kv("HDOP:", "##hdop", hdop);
        ImGui::TableNextColumn(); inline_kv("VDOP:", "##vdop", vdop);
        ImGui::TableNextColumn(); inline_kv("TDOP:", "##tdop", tdop);
        ImGui::EndTable();
    }
    const char* pof = !fix_ok ? "---" : (st.pvt.phase_of_flight == 4U) ? "LPV" :
                      (st.pvt.phase_of_flight == 3U) ? "LNAV/VNAV" : (st.pvt.phase_of_flight == 2U) ? "LNAV" : "ENRT";
    if (ImGui::BeginTable("tbl_pl", 3, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_NoPadOuterX)) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); inline_kv("HPL:", "##hpl", hpl);
        ImGui::TableNextColumn(); inline_kv("VPL:", "##vpl", vpl);
        ImGui::TableNextColumn(); inline_kv("PoF:", "##pof", pof);
        ImGui::EndTable();
    }
    ImGui::EndChild();

    ImGui::BeginChild("mon_leds", ImVec2(0.0f, lh * 4.0f + 16.0f), ImGuiChildFlags_Borders);
    section_header("STATUS LEDs & OSCILLATOR", pal);
    const uint32_t nv_c = !st.has_status ? pal.col_idle_u32 :
                          ((st.status.fault_mask & L1IF_FAULT_ALM_INCOMP) == 0U ? pal.col_in_fix_u32 :
                           (st.status.almanac_count > 0U ? pal.col_tracked_u32 : pal.col_idle_u32));
    const uint32_t rtc_c = !st.has_status ? pal.col_idle_u32 :
                           ((st.status.fault_mask & L1IF_FAULT_RTC_I2C) == 0U ? pal.col_in_fix_u32 : pal.col_error_u32);
    const uint32_t pps_c = !st.has_status ? pal.col_idle_u32 : (st.status.pps_jammed != 0U ? pal.col_in_fix_u32 : pal.col_tracked_u32);
    gui_draw_led(5.0f, nv_c, st.theme);  ImGui::SameLine(); ImGui::TextUnformatted("NVRAM/EEPROM"); ImGui::SameLine(0.0f, 12.0f);
    gui_draw_led(5.0f, rtc_c, st.theme); ImGui::SameLine(); ImGui::TextUnformatted("RTC"); ImGui::SameLine(0.0f, 12.0f);
    gui_draw_led(5.0f, pps_c, st.theme); ImGui::SameLine(); ImGui::TextUnformatted("1PPS");
    char osc_b[32] = "---";
    if (st.has_pvt && st.pvt_fresh) std::snprintf(osc_b, sizeof(osc_b), "%+.2f ppb", st.pvt.clock_drift_ppb);
    const bool osc_w = st.has_status && ((st.status.fault_mask & L1IF_FAULT_OSC_DRIFT) != 0U);
    ImGui::TextUnformatted("Osc:"); ImGui::SameLine(0.0f, 4.0f);
    if (osc_w) ImGui::PushStyleColor(ImGuiCol_Text, gui_u32_to_vec4(pal.col_warn_u32));
    gui_selectable_value("##osc", osc_b);
    if (osc_w) ImGui::PopStyleColor();
    ImGui::EndChild();

    ImGui::BeginChild("mon_fw", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders);
    section_header("FIRMWARE INFO", pal);
    char navd_ci[16] = "---", drv_ci[16] = "---", gw_ci[20] = "---";
    if (st.has_status) {
        fmt_git(st.status.sw_git_ci, sizeof(st.status.sw_git_ci), navd_ci, sizeof(navd_ci));
        fmt_git(st.status.drv_git_ci, sizeof(st.status.drv_git_ci), drv_ci, sizeof(drv_ci));
        fmt_git(st.status.gw_git_ci, sizeof(st.status.gw_git_ci), gw_ci, sizeof(gw_ci));
    }
    const char* rtkd_ci = (st.has_rtk_pvt && st.rtk_fresh && !st.rtkd_git_ci.empty()) ? st.rtkd_git_ci.c_str() : "---";
    if (begin_kv_table("tbl_fw")) {
        kv_row("NAVD GitCI", navd_ci); kv_row("DRV GitCI", drv_ci); kv_row("GW GitCI", gw_ci); kv_row("RTKD GitCI", rtkd_ci);
        ImGui::EndTable();
    }
    ImGui::EndChild();
}

void render_col3_satellites(const RxshGuiState& st, const GuiPalette& pal) {
    const float lh = ImGui::GetTextLineHeightWithSpacing();
    ImGui::BeginChild("mon_sats", ImVec2(0.0f, lh * 12.2f + 18.0f), ImGuiChildFlags_Borders);
    section_header("SATELLITE DATA", pal);
    gui_draw_led(4.5f, pal.col_in_fix_u32, st.theme);  ImGui::SameLine(); ImGui::TextUnformatted("IN FIX");  ImGui::SameLine(0.0f, 10.0f);
    gui_draw_led(4.5f, pal.col_tracked_u32, st.theme); ImGui::SameLine(); ImGui::TextUnformatted("TRACKED"); ImGui::SameLine(0.0f, 10.0f);
    gui_draw_led(4.5f, pal.col_idle_u32, st.theme);    ImGui::SameLine(); ImGui::TextUnformatted("IDLE");
    ImGui::Spacing();
    const ImGuiTableFlags tf = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp;
    if (ImGui::BeginTable("tbl_sat_data", 4, tf)) {
        ImGui::TableSetupColumn("SV", ImGuiTableColumnFlags_WidthStretch, 0.25f);
        ImGui::TableSetupColumn("C/N0", ImGuiTableColumnFlags_WidthStretch, 0.27f);
        ImGui::TableSetupColumn("Az", ImGuiTableColumnFlags_WidthStretch, 0.24f);
        ImGui::TableSetupColumn("Elev", ImGuiTableColumnFlags_WidthStretch, 0.24f);
        ImGui::TableHeadersRow();
        const int cnt = std::min<int>(st.ui_chans.num_channels > 0 ? st.ui_chans.num_channels : L1IF_PROTO_MAX_CH, L1IF_PROTO_MAX_CH);
        for (int c = 0; c < cnt; ++c) {
            const auto& ch = st.ui_chans.channels[c];
            const bool idle = (ch.prn == 0U || std::strncmp(ch.state_str, "IDLE", 4) == 0);
            const bool fix = !idle && st.is_prn_in_fix(ch.prn);
            ImGui::TableNextRow();
            ImGui::PushStyleColor(ImGuiCol_Text, gui_u32_to_vec4(idle ? pal.col_idle_u32 : (fix ? pal.col_in_fix_u32 : pal.col_tracked_u32)));
            ImGui::TableNextColumn();
            if (idle) ImGui::TextUnformatted("---"); else ImGui::Text("%c%02u", ch.prn >= 120U ? 'W' : 'G', static_cast<unsigned>(ch.prn));
            ImGui::TableNextColumn();
            if (idle) ImGui::TextUnformatted("---"); else ImGui::Text("%4.1f", ch.cn0);
            float az = 0.0f, el = 0.0f;
            const bool has_ae = !idle && st.find_sv_az_el(ch.prn, az, el);
            ImGui::TableNextColumn(); if (has_ae) ImGui::Text("%5.1f", az); else ImGui::TextUnformatted("---");
            ImGui::TableNextColumn(); if (has_ae) ImGui::Text("%4.1f", el); else ImGui::TextUnformatted("---");
            ImGui::PopStyleColor();
        }
        ImGui::EndTable();
    }
    ImGui::EndChild();

    ImGui::BeginChild("mon_rtk", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders);
    section_header("RTK SIDECAR", pal);
    const bool rtk_on = st.has_rtk_pvt && st.rtk_fresh;
    const uint8_t rs  = rtk_on ? st.rtk_pvt.rtk_state : 255U;
    const bool rtk_pos = rtk_on && rs >= L1IF_RTK_STATE_FLOAT;
    const char* r_lbl = (rs == L1IF_RTK_STATE_FIXED) ? "FIXED" :
                        (rs == L1IF_RTK_STATE_FLOAT) ? "FLOAT" : (rs == L1IF_RTK_STATE_NONE) ? "NONE" : "OFFLINE";
    const uint32_t r_u32 = (rs == L1IF_RTK_STATE_FIXED) ? pal.col_in_fix_u32 :
                           (rs == L1IF_RTK_STATE_FLOAT) ? pal.col_tracked_u32 : pal.col_idle_u32;
    const ImVec4 r_col = gui_u32_to_vec4(r_u32);
    gui_draw_led(5.0f, r_u32, st.theme); ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Text, r_col); ImGui::TextUnformatted(r_lbl); ImGui::PopStyleColor();
    char sv_b[24] = "---", rat_b[28] = "---", ll_b[36] = "---", alt_b[20] = "---", en_b[32] = "---", up_b[20] = "---", rtk_lla[64] = "---";
    if (rtk_on) {
        std::snprintf(sv_b, sizeof(sv_b), "%u (Ref G%02u)", st.rtk_pvt.num_common_sv, st.rtk_pvt.ref_prn);
        std::snprintf(rat_b, sizeof(rat_b), "%.2f / %.3f m", st.rtk_pvt.ratio, st.rtk_pvt.sigma_3d_m);
        if (rtk_pos) {
            std::snprintf(ll_b, sizeof(ll_b), "%.5f, %.5f", st.rtk_pvt.lat_deg, st.rtk_pvt.lon_deg);
            std::snprintf(alt_b, sizeof(alt_b), "%.2f m", st.rtk_pvt.alt_m);
            std::snprintf(en_b, sizeof(en_b), "%+.1f, %+.1f", st.rtk_pvt.enu_e_m, st.rtk_pvt.enu_n_m);
            std::snprintf(up_b, sizeof(up_b), "%+.2f", st.rtk_pvt.enu_u_m);
            std::snprintf(rtk_lla, sizeof(rtk_lla), "%.6f, %.6f, %.2f", st.rtk_pvt.lat_deg, st.rtk_pvt.lon_deg, st.rtk_pvt.alt_m);
        }
    }
    const char* rtk_xlbl = rtk_pos ? "Copy Lat, Lon, Alt" : nullptr;
    if (begin_kv_table("tbl_rtk", 0.38f)) {
        kv_row("Common SVs", sv_b, nullptr, rtk_xlbl, rtk_lla);
        kv_row("Ratio / Sig", rat_b, rtk_on ? &r_col : nullptr, rtk_xlbl, rtk_lla);
        kv_row("Lat / Lon", ll_b, nullptr, rtk_xlbl, rtk_lla);
        kv_row("Alt (HAE)", alt_b, nullptr, rtk_xlbl, rtk_lla);
        kv_row("E / N (m)", en_b, nullptr, rtk_xlbl, rtk_lla);
        kv_row("Up (m)", up_b, nullptr, rtk_xlbl, rtk_lla);
        ImGui::EndTable();
    }
    ctx_copy_lla("rtk_ctx", rtk_pos, rtk_lla);
    ImGui::EndChild();
}

} // namespace

void render_gui_monitor_tab(const RxshGuiState& st) {
    const GuiPalette pal = gui_get_palette(st.theme);
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_Resizable;
    if (ImGui::BeginTable("monitor_3col", 3, flags, ImVec2(0.0f, 0.0f))) {
        ImGui::TableSetupColumn("Col1", ImGuiTableColumnFlags_WidthStretch, 0.33f);
        ImGui::TableSetupColumn("Col2", ImGuiTableColumnFlags_WidthStretch, 0.37f);
        ImGui::TableSetupColumn("Col3", ImGuiTableColumnFlags_WidthStretch, 0.30f);
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); render_col1_nav(st, pal);
        ImGui::TableNextColumn(); render_col2_status(st, pal);
        ImGui::TableNextColumn(); render_col3_satellites(st, pal);
        ImGui::EndTable();
    }
}
