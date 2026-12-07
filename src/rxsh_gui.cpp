#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include <SDL.h>

#include "imgui.h"
#include "imgui_impl_sdl2.h"
#include "imgui_impl_sdlrenderer2.h"

#include "GuiStyle.hpp"
#include "RxshGuiState.hpp"
#include "RxshLink.hpp"

namespace {

std::atomic<bool> g_running(true);
void sig_handler(int) { g_running = false; }

bool reconnect_link(RxshGuiState& st, RxshLink& link) {
    link.shutdown();
    st.shutdown_req_socket();
    st.pvt_fresh = false; st.has_tdop = false;
    st.last_rx_time = {}; st.last_pvt_rx = {}; st.last_sky_query_tx = {};
    auto log_cb = [&](const std::string& msg) {
        uint8_t lvl = L1IF_DBG_LEVEL_INFO;
        if (msg.rfind("[-]", 0) == 0) {
            lvl = L1IF_DBG_LEVEL_ERROR;
            if (msg.find("Failed to open record file") != std::string::npos) st.record_enabled = false;
        } else if (msg.rfind("[+]", 0) == 0 || msg.rfind("[C2", 0) == 0) {
            lvl = L1IF_DBG_LEVEL_EVENT;
        }
        st.push_log(lvl, msg);
    };
    if (!link.init(st.target_host, st.explicit_host, st.record_enabled, st.record_dir, log_cb)) {
        st.push_log(L1IF_DBG_LEVEL_ERROR, "[-] Failed to open UDP RX sockets (16368/16370)");
        return false;
    }
    st.push_log(L1IF_DBG_LEVEL_EVENT, "[+] Attached to " + link.target_host() +
                (link.is_resolved() ? " (resolved)" : " (listening on UDP 16368/16370)"));
    return true;
}

void render_toolbar(RxshGuiState& st, RxshLink& link) {
    const GuiPalette pal = gui_get_palette(st.theme);
    char lbl[36];

    // Row 1: Connection, Theme, and Scale (never clips off right edge)
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Host:");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(160.0f);
    const bool enter = ImGui::InputText("##host", st.host_input, sizeof(st.host_input),
                                        ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();
    if ((ImGui::Button("Connect") || enter) && st.host_input[0] != '\0') {
        st.target_host = st.host_input;
        st.explicit_host = true;
        reconnect_link(st, link);
    }
    ImGui::SameLine(0.0f, 14.0f);
    std::snprintf(lbl, sizeof(lbl), "Theme: %s###theme_btn", gui_theme_name(st.theme));
    if (ImGui::Button(lbl)) {
        st.theme = gui_next_theme(st.theme);
        gui_apply_theme(st.theme);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Cycle Theme: Dark -> Classic -> Light");
    ImGui::SameLine();
    std::snprintf(lbl, sizeof(lbl), "Scale: %s###scale_btn", gui_scale_label(st.scale));
    if (ImGui::Button(lbl)) gui_cycle_scale(st.scale);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Cycle UI Scale (Ctrl+- / Ctrl+= / Ctrl+0)");

    // Row 2: Receiver C2 controls
    std::snprintf(lbl, sizeof(lbl), "WAAS: %s###waas_btn", gui_waas_mode_str(st.active_waas_mode));
    if (ImGui::Button(lbl)) {
        st.active_waas_mode = (st.active_waas_mode == 0U) ? 1U : (st.active_waas_mode == 1U ? 2U : 0U);
        st.send_c2_logged(link, st.active_waas_mode == 1U ? "WAAS BETA0" :
                                (st.active_waas_mode == 2U ? "WAAS BETA1" : "WAAS OFF"));
    }

    ImGui::SameLine();
    if (st.record_enabled) {
        ImGui::PushStyleColor(ImGuiCol_Button, gui_u32_to_vec4(pal.col_error_u32));
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
    }
    if (ImGui::Button(st.record_enabled ? "Rec: ON###rec_btn" : "Record .bin###rec_btn")) {
        st.record_enabled = !st.record_enabled;
        link.toggle_recording();
        st.last_tx_time = std::chrono::steady_clock::now(); ++st.tx_cmd_count;
    }
    if (st.record_enabled) ImGui::PopStyleColor(2);
    ImGui::SameLine();
    if (st.raw_stream_on) {
        ImGui::PushStyleColor(ImGuiCol_Button, gui_u32_to_vec4(pal.col_warn_u32));
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
    }
    if (ImGui::Button(st.raw_stream_on ? "RAW 1kHz: ON###raw_btn" : "RAW 1kHz###raw_btn")) {
        st.raw_stream_on = !st.raw_stream_on;
        st.send_c2_logged(link, st.raw_stream_on ? "RAW ON" : "RAW OFF");
    }
    if (st.raw_stream_on) ImGui::PopStyleColor(2);
    ImGui::SameLine();
    if (ImGui::Button("Scan")) st.send_c2_logged(link, "SCAN");
    ImGui::SameLine();
    std::snprintf(lbl, sizeof(lbl), "Search: %ums###sms_btn", static_cast<unsigned>(st.search_ms));
    if (ImGui::Button(lbl)) st.send_c2_logged(link, "SEARCH_MS");
    ImGui::SameLine(0.0f, 10.0f);
    if (ImGui::Button("Purge 1")) st.send_c2_logged(link, "PURGE 1");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Level 1: Wipe Ephemeris (Warm Start)");
    ImGui::SameLine();
    if (ImGui::Button("Purge 2")) st.send_c2_logged(link, "PURGE 2");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Level 2: Wipe Almanac & Ephemeris (Mild Start)");
    ImGui::SameLine();
    if (ImGui::Button("Purge 3")) st.send_c2_logged(link, "PURGE 3");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Level 3: Full Cold Purge (NVRAM + EEPROM)");
}

void render_status_bar(const RxshGuiState& st, const RxshLink& link) {
    const auto now = std::chrono::steady_clock::now();
    const GuiPalette pal = gui_get_palette(st.theme);
    const bool conn = st.is_link_connected(now);

    ImGui::Separator();
    gui_draw_led(5.0f, st.is_tx_active(now) ? pal.col_warn_u32 : pal.col_idle_u32, st.theme);
    ImGui::SameLine(); ImGui::TextUnformatted("TX"); ImGui::SameLine(0.0f, 10.0f);
    gui_draw_led(5.0f, st.is_rx_active(now) ? pal.col_in_fix_u32 : pal.col_idle_u32, st.theme);
    ImGui::SameLine(); ImGui::TextUnformatted("RX"); ImGui::SameLine(0.0f, 16.0f);
    ImGui::Text("Target: %s", link.target_host().c_str()); ImGui::SameLine(0.0f, 16.0f);
    ImGui::Text("Packets: %llu", static_cast<unsigned long long>(st.rx_pkt_count)); ImGui::SameLine(0.0f, 16.0f);

    const char* lstr = conn ? "CONNECTED" : (st.rx_pkt_count > 0ULL ? "STALE" :
                                             (link.is_resolved() ? "LISTENING" : "UNRESOLVED"));
    const uint32_t lcol = conn ? pal.col_in_fix_u32 : (st.rx_pkt_count > 0ULL ? pal.col_warn_u32 :
                                                       (link.is_resolved() ? pal.col_info_u32 : pal.col_error_u32));
    ImGui::TextUnformatted("Link:"); ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Text, gui_u32_to_vec4(lcol));
    ImGui::TextUnformatted(lstr);
    ImGui::PopStyleColor();
    if (st.record_enabled) {
        ImGui::SameLine(0.0f, 16.0f);
        ImGui::PushStyleColor(ImGuiCol_Text, gui_u32_to_vec4(pal.col_error_u32));
        ImGui::Text("[REC -> %s]", st.record_dir.c_str());
        ImGui::PopStyleColor();
    }
}

void parse_cli(int argc, char* argv[], RxshGuiState& st) {
    if (const char* env_host = std::getenv("L1IF_HOST")) {
        if (env_host[0] != '\0') { st.target_host = env_host; st.explicit_host = true; }
    }
    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "-h" || arg == "--help") {
            std::printf("Usage: %s [host|mDNS] [--record|-r [dir]]\n", argv[0]);
            std::exit(0);
        } else if (arg == "--record" || arg == "-r") {
            st.record_enabled = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') st.record_dir = argv[++i];
        } else if (!arg.empty() && arg[0] != '-') {
            st.target_host = arg;
            st.explicit_host = true;
        }
    }
    std::snprintf(st.host_input, sizeof(st.host_input), "%s", st.target_host.c_str());
}

} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT, sig_handler);
    std::signal(SIGTERM, sig_handler);
    std::signal(SIGPIPE, SIG_IGN);

    RxshGuiState st;
    st.init_defaults();
    parse_cli(argc, argv, st);

    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) != 0) {
        std::fprintf(stderr, "[-] SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }
    const bool is_wsl = (std::getenv("WSL_DISTRO_NAME") != nullptr) ||
                        (std::getenv("WSL_INTEROP") != nullptr);
    SDL_Window* win = SDL_CreateWindow("L1IFCape Receiver Monitor (rxsh-gui)",
                                       SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 1280, 780,
                                       SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI);
    bool use_software = is_wsl;
    SDL_Renderer* renderer = nullptr;
    if (win) {
        if (is_wsl) {
            renderer = SDL_CreateRenderer(win, -1, SDL_RENDERER_SOFTWARE);
        } else {
            renderer = SDL_CreateRenderer(win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
            if (!renderer) {
                renderer = SDL_CreateRenderer(win, -1, SDL_RENDERER_SOFTWARE);
                use_software = true;
            }
        }
    }
    if (!win || !renderer) {
        std::fprintf(stderr, "[-] SDL window/renderer init failed: %s\n", SDL_GetError());
        if (win) SDL_DestroyWindow(win);
        SDL_Quit();
        return 1;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    if (is_wsl) io.MouseDrawCursor = true;
    gui_init_font_and_scale(st.scale);
    gui_apply_theme(st.theme);
    ImGui_ImplSDL2_InitForSDLRenderer(win, renderer);
    ImGui_ImplSDLRenderer2_Init(renderer);

    RxshLink link;
    reconnect_link(st, link);
    auto on_frame = [&](const uint8_t*, const RFE_Header_t& hdr, const uint8_t* payload) {
        st.apply_frame(hdr, payload, link);
    };

    uint32_t idle_ticks = 0;
    while (g_running) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            ImGui_ImplSDL2_ProcessEvent(&ev);
            if (ev.type == SDL_QUIT || (ev.type == SDL_WINDOWEVENT &&
                ev.window.event == SDL_WINDOWEVENT_CLOSE && ev.window.windowID == SDL_GetWindowID(win))) {
                g_running = false;
            }
        }
        link.poll(on_frame, idle_ticks++);
        if (!st.explicit_host && link.target_host() != st.target_host) {
            st.target_host = link.target_host();
            std::snprintf(st.host_input, sizeof(st.host_input), "%s", st.target_host.c_str());
        }
        st.update_staleness(std::chrono::steady_clock::now());

        ImGui_ImplSDLRenderer2_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();

        if (!io.WantTextInput && (io.KeyCtrl || io.KeySuper)) {
            if (ImGui::IsKeyPressed(ImGuiKey_Q, false))
                g_running = false;
            else if (ImGui::IsKeyPressed(ImGuiKey_0, false) || ImGui::IsKeyPressed(ImGuiKey_Keypad0, false))
                gui_reset_scale(st.scale);
            else if (ImGui::IsKeyPressed(ImGuiKey_Minus, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadSubtract, false))
                gui_step_scale(st.scale, -1);
            else if (ImGui::IsKeyPressed(ImGuiKey_Equal, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadAdd, false))
                gui_step_scale(st.scale, 1);
        }

        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->Pos);
        ImGui::SetNextWindowSize(vp->Size);
        ImGui::Begin("RxshGuiRoot", nullptr,
                     ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus);
        render_toolbar(st, link);
        ImGui::Separator();

        const float lh = ImGui::GetTextLineHeightWithSpacing();
        const float bottom_reserve = (st.log_drawer_open ? (lh * 7.2f + 26.0f) : (lh + 14.0f)) + (lh + 16.0f);
        ImGui::BeginChild("main_tabs_area", ImVec2(0.0f, -bottom_reserve), ImGuiChildFlags_None);
        if (ImGui::BeginTabBar("rxsh_tabs")) {
            if (ImGui::BeginTabItem("Monitor"))  { st.active_tab = 0; render_gui_monitor_tab(st);  ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("Channels")) { st.active_tab = 1; render_gui_channels_tab(st); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("Skyplot"))  { st.active_tab = 2; render_gui_skyplot_tab(st);  ImGui::EndTabItem(); }
            ImGui::EndTabBar();
        }
        ImGui::EndChild();
        render_gui_sys_log_drawer(st);
        render_status_bar(st, link);
        ImGui::End();

        ImGui::Render();
        SDL_RenderSetScale(renderer, io.DisplayFramebufferScale.x, io.DisplayFramebufferScale.y);
        const ImVec4 bg = ImGui::GetStyle().Colors[ImGuiCol_WindowBg];
        SDL_SetRenderDrawColor(renderer,
                               static_cast<Uint8>(bg.x * 255.0f), static_cast<Uint8>(bg.y * 255.0f),
                               static_cast<Uint8>(bg.z * 255.0f), static_cast<Uint8>(bg.w * 255.0f));
        SDL_RenderClear(renderer);
        ImGui_ImplSDLRenderer2_RenderDrawData(ImGui::GetDrawData(), renderer);
        SDL_RenderPresent(renderer);
        if (use_software) SDL_Delay(16);
    }
    st.shutdown_req_socket(); link.shutdown();
    ImGui_ImplSDLRenderer2_Shutdown(); ImGui_ImplSDL2_Shutdown(); ImGui::DestroyContext();
    SDL_DestroyRenderer(renderer); SDL_DestroyWindow(win); SDL_Quit();
    return 0;
}
