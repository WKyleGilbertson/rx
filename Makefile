HOST_ARCH := $(shell uname -m)
BVF_USER  ?= beagle
BVF_HOST  ?= 192.168.50.5
BVF_DIR   ?= ~/lab/rx
ifneq ($(HOST_ARCH),riscv64)
    CROSS_COMPILE ?= riscv64-linux-gnu-
    SYSROOT       ?= $(HOME)/bvf/sysroot
    ifneq ($(wildcard $(SYSROOT)/lib),)
        SYSROOT_LDFLAGS := -L$(SYSROOT)/lib -Wl,-rpath-link,$(SYSROOT)/lib
    endif
else
    CROSS_COMPILE ?=
    SYSROOT_LDFLAGS :=
endif

CC  = $(CROSS_COMPILE)gcc
CXX = $(CROSS_COMPILE)g++
AR  = $(CROSS_COMPILE)ar

GIT_HASH   := $(shell h=$$(git rev-parse HEAD 2>/dev/null || echo unknown); \
                if [ "$$h" != "unknown" ] && [ -n "$$(git status --porcelain -uno 2>/dev/null)" ]; then \
                    echo "$${h}-dirty"; \
                else \
                    echo "$$h"; \
                fi)
BUILD_DATE := $(shell date +"%Y-%m-%d")

INC_FLAGS = -Iinc
COMMON    = -Wall -O3 $(INC_FLAGS) -pthread

CFLAGS   = -std=c11 $(COMMON)
CXXFLAGS = -std=c++17 $(COMMON)
LDFLAGS  = $(SYSROOT_LDFLAGS) -lrt -lm -lpthread

BUILD_DIR = build/$(if $(CROSS_COMPILE),riscv64,native)
BIN_DIR   = bin
PREFIX   ?= /usr/local

VERSION_SRC = $(BUILD_DIR)/version_stamp.c
VERSION_OBJ = $(BUILD_DIR)/version_stamp.o

ifeq ($(filter clean deploy-%,$(firstword $(MAKECMDGOALS))),)
_STAMP_UPDATE := $(shell mkdir -p $(BUILD_DIR); \
    printf 'const char L1IF_BUILD_GIT_HASH[] = "%s";\nconst char L1IF_BUILD_DATE[] = "%s";\n' \
        "$(GIT_HASH)" "$(BUILD_DATE)" > $(VERSION_SRC).tmp; \
    if ! cmp -s $(VERSION_SRC).tmp $(VERSION_SRC) 2>/dev/null; then \
        mv $(VERSION_SRC).tmp $(VERSION_SRC); \
    else \
        rm -f $(VERSION_SRC).tmp; \
    fi)
endif

HAL_LIB   = $(BUILD_DIR)/libl1if_hal.a
HAL_OBJ   = $(BUILD_DIR)/l1ifutil.o \
            $(BUILD_DIR)/g2init.o \
            $(BUILD_DIR)/l1if_hal_spc.o $(BUILD_DIR)/l1if_hal_pps.o $(BUILD_DIR)/l1if_hal_i2c.o $(BUILD_DIR)/l1if_hal_fft.o $(BUILD_DIR)/l1if_hal_net.o

NAV_CORE_OBJ = $(BUILD_DIR)/AcqEng.o $(BUILD_DIR)/acq_eng_c.o \
               $(BUILD_DIR)/NavDecoder.o $(BUILD_DIR)/nav_decoder_c.o \
               $(BUILD_DIR)/NavAlmanac.o $(BUILD_DIR)/nav_almanac_c.o \
               $(BUILD_DIR)/WaasDecoder.o $(BUILD_DIR)/waas_decoder_c.o \
               $(BUILD_DIR)/WaasCorrections.o $(BUILD_DIR)/waas_corrections_c.o \
               $(BUILD_DIR)/WaasIntegrity.o $(BUILD_DIR)/waas_integrity_c.o \
               $(BUILD_DIR)/WaasProtection.o $(BUILD_DIR)/waas_protection_c.o $(BUILD_DIR)/waas_iono_c.o \
               $(BUILD_DIR)/SearchManager.o $(BUILD_DIR)/search_manager_c.o $(BUILD_DIR)/search_pcs_c.o \
               $(BUILD_DIR)/SearchScanner.o \
               $(BUILD_DIR)/SearchEviction.o \
               $(BUILD_DIR)/SearchHandoff.o \
               $(BUILD_DIR)/EphemerisMath.o $(BUILD_DIR)/ephemeris_math_c.o \
               $(BUILD_DIR)/PvtSolver.o $(BUILD_DIR)/pvt_solver_c.o \
               $(BUILD_DIR)/ObsPreprocessor.o \
               $(BUILD_DIR)/ObsWaasWeighting.o $(BUILD_DIR)/obs_preprocessor_c.o \
               $(BUILD_DIR)/NavEkf.o $(BUILD_DIR)/nav_ekf_c.o \
               $(BUILD_DIR)/VelocitySolver.o $(BUILD_DIR)/velocity_solver_c.o \
               $(BUILD_DIR)/constellation_c.o \
               $(BUILD_DIR)/EepromStorage.o $(BUILD_DIR)/eeprom_storage_c.o \
               $(BUILD_DIR)/ChannelManager.o \
               $(BUILD_DIR)/ChannelSync.o $(BUILD_DIR)/channel_sync_c.o \
               $(BUILD_DIR)/ChannelUi.o \
               $(BUILD_DIR)/ChannelObs.o $(BUILD_DIR)/channel_obs_c.o \
               $(BUILD_DIR)/NavEngine.o \
               $(BUILD_DIR)/NavEngineC2.o \
               $(BUILD_DIR)/NavPvtLoop.o \
               $(BUILD_DIR)/NavReplay.o \
               $(BUILD_DIR)/NavLpvHysteresis.o $(BUILD_DIR)/nav_lpv_hysteresis_c.o \
               $(BUILD_DIR)/NetworkInterface.o $(BUILD_DIR)/network_interface_c.o \
               $(BUILD_DIR)/NtripClient.o \
               $(BUILD_DIR)/BinaryLogger.o $(BUILD_DIR)/binary_logger_c.o

NAVD_OBJ  = $(BUILD_DIR)/l1ifnavd_c.o \
            $(BUILD_DIR)/nav_engine_c.o \
            $(BUILD_DIR)/nav_startup_c.o \
            $(BUILD_DIR)/nav_pvt_loop_c.o \
            $(BUILD_DIR)/nav_engine_c2_c.o \
            $(BUILD_DIR)/nav_replay_c.o \
            $(BUILD_DIR)/nav_channel_c.o \
            $(BUILD_DIR)/nav_channel_ui_c.o \
            $(BUILD_DIR)/channel_sync_c.o \
            $(BUILD_DIR)/channel_obs_c.o \
            $(BUILD_DIR)/nav_search_c.o \
            $(BUILD_DIR)/nav_search_scan_c.o \
            $(BUILD_DIR)/nav_search_evict_c.o \
            $(BUILD_DIR)/nav_search_handoff_c.o \
            $(BUILD_DIR)/search_manager_c.o \
            $(BUILD_DIR)/search_pcs_c.o \
            $(BUILD_DIR)/nav_acq_hw_c.o \
            $(BUILD_DIR)/acq_eng_c.o \
            $(BUILD_DIR)/nav_pvt_solve_c.o \
            $(BUILD_DIR)/nav_obs_prep_c.o \
            $(BUILD_DIR)/nav_obs_waas_c.o \
            $(BUILD_DIR)/pvt_solver_c.o \
            $(BUILD_DIR)/obs_preprocessor_c.o \
            $(BUILD_DIR)/nav_ekf_c.o \
            $(BUILD_DIR)/velocity_solver_c.o \
            $(BUILD_DIR)/ephemeris_math_c.o \
            $(BUILD_DIR)/nav_decoder_c.o \
            $(BUILD_DIR)/nav_almanac_c.o \
            $(BUILD_DIR)/constellation_c.o \
            $(BUILD_DIR)/waas_decoder_c.o \
            $(BUILD_DIR)/waas_corrections_c.o \
            $(BUILD_DIR)/waas_integrity_c.o \
            $(BUILD_DIR)/waas_protection_c.o \
            $(BUILD_DIR)/waas_iono_c.o \
            $(BUILD_DIR)/waas_store_c.o \
            $(BUILD_DIR)/nav_lpv_hysteresis_c.o \
            $(BUILD_DIR)/eeprom_storage_c.o \
            $(BUILD_DIR)/binary_logger_c.o \
            $(BUILD_DIR)/network_interface_c.o

NAV_OBJ   = $(BUILD_DIR)/rxsh.o \
            $(BUILD_DIR)/RxshLink.o \
            $(BUILD_DIR)/RxshLinkRtkTcp.o \
            $(BUILD_DIR)/RxshFormat.o \
            $(BUILD_DIR)/NcursesDisplay.o \
            $(BUILD_DIR)/NcursesSkyMap.o \
            $(NAV_CORE_OBJ)

TRKD_OBJ  = $(BUILD_DIR)/l1iftrkd.o \
            $(BUILD_DIR)/l1iftrkd_chan.o \
            $(BUILD_DIR)/trkchan.o \
            $(BUILD_DIR)/trkchan_pdi.o

SEED_OBJ  = $(BUILD_DIR)/seed_nvram.o

RTKD_OBJ  = $(BUILD_DIR)/l1ifrtkd.o \
            $(BUILD_DIR)/RtkSidecar.o \
            $(BUILD_DIR)/RtkDiag.o \
            $(BUILD_DIR)/RtkNavLink.o \
            $(BUILD_DIR)/RtkTcpPublisher.o \
            $(BUILD_DIR)/RtkReplay.o \
            $(BUILD_DIR)/RtcmDecoder.o \
            $(BUILD_DIR)/RtkLambda.o \
            $(BUILD_DIR)/RtkSolver.o \
            $(BUILD_DIR)/RtkSolverEkf.o \
            $(BUILD_DIR)/RtkSolverUtil.o \
            $(BUILD_DIR)/EphemerisMath.o $(BUILD_DIR)/ephemeris_math_c.o \
            $(BUILD_DIR)/NavDecoder.o $(BUILD_DIR)/nav_decoder_c.o \
            $(BUILD_DIR)/NavAlmanac.o $(BUILD_DIR)/nav_almanac_c.o \
            $(BUILD_DIR)/constellation_c.o

.PHONY: all rxsh rxsh-host rxsh-gui l1iftrkd l1ifnavd l1ifrtkd l1ifrtkd-host seed_nvram clean test test-build test-riscv lint coverage dalb-check \
        install install-all install-rxsh install-l1iftrkd install-l1ifnavd install-l1ifrtkd install-seed_nvram install-service install-rtk-service \
        push-bvf deploy-l1iftrkd deploy-l1ifnavd deploy-l1ifrtkd deploy-rxsh deploy-seed_nvram deploy-all

all: rxsh l1iftrkd l1ifnavd l1ifrtkd seed_nvram

rxsh: $(BIN_DIR)/rxsh
l1iftrkd: $(BIN_DIR)/l1iftrkd
l1ifnavd: $(BIN_DIR)/l1ifnavd
l1ifrtkd: $(BIN_DIR)/l1ifrtkd
seed_nvram: $(BIN_DIR)/seed_nvram

$(BUILD_DIR) $(BIN_DIR):
	mkdir -p $@

$(HAL_LIB): $(HAL_OBJ) | $(BUILD_DIR)
	$(AR) rcs $@ $^

$(VERSION_OBJ): $(VERSION_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BIN_DIR)/l1iftrkd: $(TRKD_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(BUILD_DIR)/l1ifnavd_c.o: src/l1ifnavd.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -MMD -MP -DAPP_NAME=\"l1ifnavd\" -c $< -o $@

$(BIN_DIR)/l1ifnavd: $(NAVD_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(BIN_DIR)/rxsh: $(NAV_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS) -lncursesw -lstdc++

$(BIN_DIR)/seed_nvram: $(SEED_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS) -lstdc++

$(BIN_DIR)/l1ifrtkd: $(RTKD_OBJ) $(VERSION_OBJ) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS) -lstdc++

$(BUILD_DIR)/%.o: src/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -MMD -MP -DAPP_NAME=\"$(basename $(notdir $<))\" -c $< -o $@

$(BUILD_DIR)/%.o: src/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -MMD -MP -DAPP_NAME=\"$(basename $(notdir $<))\" -c $< -o $@

install: install-l1iftrkd install-l1ifnavd install-rxsh install-seed_nvram
install-all: install

install-l1iftrkd: $(BIN_DIR)/l1iftrkd
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1iftrkd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1iftrkd $(DESTDIR)$(PREFIX)/sbin/l1iftrkd
	-systemctl start l1iftrkd.service 2>/dev/null || true

install-l1ifnavd: $(BIN_DIR)/l1ifnavd
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1ifnavd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1ifnavd $(DESTDIR)$(PREFIX)/sbin/l1ifnavd
	-systemctl start l1ifnavd.service 2>/dev/null || true

install-l1ifrtkd: $(BIN_DIR)/l1ifrtkd
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1ifrtkd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1ifrtkd $(DESTDIR)$(PREFIX)/sbin/l1ifrtkd
	-systemctl start l1ifrtkd.service 2>/dev/null || true

install-rxsh: $(BIN_DIR)/rxsh
	install -d $(DESTDIR)$(PREFIX)/bin
	install -m 0755 $(BIN_DIR)/rxsh $(DESTDIR)$(PREFIX)/bin/rxsh

install-seed_nvram: $(BIN_DIR)/seed_nvram
	install -d $(DESTDIR)$(PREFIX)/bin
	install -m 0755 $(BIN_DIR)/seed_nvram $(DESTDIR)$(PREFIX)/bin/seed_nvram

install-service: $(BIN_DIR)/l1iftrkd $(BIN_DIR)/l1ifnavd
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1ifnavd.service 2>/dev/null || true
	-systemctl stop l1iftrkd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1iftrkd $(DESTDIR)$(PREFIX)/sbin/l1iftrkd
	install -m 0755 $(BIN_DIR)/l1ifnavd $(DESTDIR)$(PREFIX)/sbin/l1ifnavd
	install -m 0644 systemd/l1iftrkd.service /etc/systemd/system/l1iftrkd.service
	install -m 0644 systemd/l1ifnavd.service /etc/systemd/system/l1ifnavd.service
	systemctl daemon-reload
	systemctl enable --now l1iftrkd.service
	systemctl enable --now l1ifnavd.service

install-rtk-service: $(BIN_DIR)/l1ifrtkd
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1ifrtkd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1ifrtkd $(DESTDIR)$(PREFIX)/sbin/l1ifrtkd
	install -d /etc/l1if
	@if [ -f ntrip.conf ] && [ ! -f /etc/l1if/ntrip.conf ]; then \
		install -m 0644 ntrip.conf /etc/l1if/ntrip.conf; \
		if chown beagle:l1if /etc/l1if/ntrip.conf 2>/dev/null; then \
			chmod 0640 /etc/l1if/ntrip.conf; \
		fi; \
	fi
	install -m 0644 systemd/l1ifrtkd.service /etc/systemd/system/l1ifrtkd.service
	systemctl daemon-reload
	systemctl enable --now l1ifrtkd.service

push-bvf: all
	ssh $(BVF_USER)@$(BVF_HOST) "mkdir -p $(BVF_DIR)/bin"
	rsync -avz $(BIN_DIR)/l1iftrkd $(BIN_DIR)/l1ifnavd $(BIN_DIR)/l1ifrtkd $(BIN_DIR)/rxsh $(BIN_DIR)/seed_nvram \
		$(BVF_USER)@$(BVF_HOST):$(BVF_DIR)/bin/

deploy-l1iftrkd:
	@test -x $(BIN_DIR)/l1iftrkd || { echo "[-] Missing executable $(BIN_DIR)/l1iftrkd (run 'make push-bvf' from host first)"; exit 1; }
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1iftrkd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1iftrkd $(DESTDIR)$(PREFIX)/sbin/l1iftrkd
	-systemctl daemon-reload 2>/dev/null || true
	-systemctl start l1iftrkd.service 2>/dev/null || true

deploy-l1ifnavd:
	@test -x $(BIN_DIR)/l1ifnavd || { echo "[-] Missing executable $(BIN_DIR)/l1ifnavd (run 'make push-bvf' from host first)"; exit 1; }
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1ifnavd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1ifnavd $(DESTDIR)$(PREFIX)/sbin/l1ifnavd
	-systemctl daemon-reload 2>/dev/null || true
	-systemctl start l1ifnavd.service 2>/dev/null || true

deploy-l1ifrtkd:
	@test -x $(BIN_DIR)/l1ifrtkd || { echo "[-] Missing executable $(BIN_DIR)/l1ifrtkd (run 'make push-bvf' from host first)"; exit 1; }
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	-systemctl stop l1ifrtkd.service 2>/dev/null || true
	install -d $(DESTDIR)$(PREFIX)/sbin
	install -m 0755 $(BIN_DIR)/l1ifrtkd $(DESTDIR)$(PREFIX)/sbin/l1ifrtkd
	-systemctl daemon-reload 2>/dev/null || true
	-systemctl start l1ifrtkd.service 2>/dev/null || true

deploy-rxsh:
	@test -x $(BIN_DIR)/rxsh || { echo "[-] Missing executable $(BIN_DIR)/rxsh (run 'make push-bvf' from host first)"; exit 1; }
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	install -d $(DESTDIR)$(PREFIX)/bin
	install -m 0755 $(BIN_DIR)/rxsh $(DESTDIR)$(PREFIX)/bin/rxsh

deploy-seed_nvram:
	@test -x $(BIN_DIR)/seed_nvram || { echo "[-] Missing executable $(BIN_DIR)/seed_nvram (run 'make push-bvf' from host first)"; exit 1; }
	@test $$(id -u) -eq 0 || { echo "Run with sudo: sudo make $@"; exit 1; }
	install -d $(DESTDIR)$(PREFIX)/bin
	install -m 0755 $(BIN_DIR)/seed_nvram $(DESTDIR)$(PREFIX)/bin/seed_nvram

deploy-all: deploy-l1iftrkd deploy-l1ifnavd deploy-l1ifrtkd deploy-rxsh deploy-seed_nvram

clean:
	rm -rf build $(BIN_DIR)
HOST_TAG      := $(shell uname -s)_$(shell uname -m)
HOST_BIN_DIR  := $(BIN_DIR)/$(HOST_TAG)
HOST_TEST_CXX ?= g++
HOST_TEST_DIR := build/host_test_$(HOST_TAG)
HOST_COV_DIR  := build/host_cov_$(HOST_TAG)
HOST_RXSH_DIR := build/host_rxsh_$(HOST_TAG)
HOST_TEST_CXXFLAGS := -std=c++17 -Wall -Wextra -Werror $(HOST_TEST_EXTRA_FLAGS) $(INC_FLAGS)
HOST_TEST_BINS := $(HOST_TEST_DIR)/test_clock_math \
                  $(HOST_TEST_DIR)/test_waas_decoder \
                  $(HOST_TEST_DIR)/test_waas_corrections \
                  $(HOST_TEST_DIR)/test_waas_beta2 \
                  $(HOST_TEST_DIR)/test_waas_beta3 \
                  $(HOST_TEST_DIR)/test_lpv_hysteresis \
                  $(HOST_TEST_DIR)/test_waas_sbas_geo \
                  $(HOST_TEST_DIR)/test_waas_iono \
                  $(HOST_TEST_DIR)/test_waas_protection_ext \
                  $(HOST_TEST_DIR)/test_waas_integrity_ext \
                  $(HOST_TEST_DIR)/test_waas_corrections_ext \
                  $(HOST_TEST_DIR)/test_l1if_proto \
                  $(HOST_TEST_DIR)/test_ephemeris_math \
                  $(HOST_TEST_DIR)/test_obs_preprocessor \
                  $(HOST_TEST_DIR)/test_obs_preprocessor_ext \
                  $(HOST_TEST_DIR)/test_nav_ekf \
                  $(HOST_TEST_DIR)/test_velocity_solver \
                  $(HOST_TEST_DIR)/test_pvt_solver \
                  $(HOST_TEST_DIR)/test_pvt_solver_ext \
                  $(HOST_TEST_DIR)/test_nav_decoder \
                  $(HOST_TEST_DIR)/test_nav_decoder_ext \
                  $(HOST_TEST_DIR)/test_nav_almanac \
                  $(HOST_TEST_DIR)/test_constellation \
                  $(HOST_TEST_DIR)/test_channel_sync \
                  $(HOST_TEST_DIR)/test_channel_sync_ext \
                  $(HOST_TEST_DIR)/test_channel_obs \
                  $(HOST_TEST_DIR)/test_rtcm_decoder \
                  $(HOST_TEST_DIR)/test_rtk_solver \
                  $(HOST_TEST_DIR)/test_rtk_tcp_stream \
                  $(HOST_TEST_DIR)/test_rxsh_format \
                  $(HOST_TEST_DIR)/test_search_manager \
                  $(HOST_TEST_DIR)/test_pcs_cache \
                  $(HOST_TEST_DIR)/test_acq_eng \
                  $(HOST_TEST_DIR)/test_trkchan \
                  $(HOST_TEST_DIR)/test_nav_replay
RISCV_TEST_DIR := $(BIN_DIR)/riscv64_test

ifeq ($(shell uname -s),Darwin)
RXSH_HOST_CC      := clang
RXSH_HOST_CXX     := clang++
RXSH_HOST_GC      := -Wl,-dead_strip
RXSH_HOST_LIBS    := -lncursesw -lm -lpthread
GUI_CXX            = clang++
GUI_SDL_PREFIX     = $(shell brew --prefix sdl2 2>/dev/null)
GUI_SDL_CFLAGS     = $(shell sdl2-config --cflags 2>/dev/null || pkg-config --cflags sdl2 2>/dev/null || echo "-I$(GUI_SDL_PREFIX)/include/SDL2 -I$(GUI_SDL_PREFIX)/include")
GUI_SDL_LIBS       = $(shell sdl2-config --libs 2>/dev/null || pkg-config --libs sdl2 2>/dev/null || echo "-L$(GUI_SDL_PREFIX)/lib -lSDL2")
GUI_SYS_LIBS       = -lm -lpthread
else
RXSH_HOST_CC      := gcc
RXSH_HOST_CXX     := $(HOST_TEST_CXX)
RXSH_HOST_GC      := -Wl,--gc-sections
RXSH_HOST_NCURSES_CFLAGS := $(shell pkg-config --cflags ncursesw 2>/dev/null)
RXSH_HOST_NCURSES_LIBS   := $(or $(shell pkg-config --libs ncursesw 2>/dev/null),-lncursesw)
RXSH_HOST_LIBS           := $(RXSH_HOST_NCURSES_LIBS) -lrt -lm -lpthread
GUI_CXX            = $(HOST_TEST_CXX)
GUI_SDL_CFLAGS     = $(shell sdl2-config --cflags 2>/dev/null || pkg-config --cflags sdl2 2>/dev/null)
GUI_SDL_LIBS       = $(shell sdl2-config --libs 2>/dev/null || pkg-config --libs sdl2 2>/dev/null)
GUI_SYS_LIBS       = -lrt -lm -lpthread
endif

GUI_BUILD_DIR := build/host_gui_$(HOST_TAG)
IMGUI_DIR     := third_party/imgui
GUI_IMGUI_OBJ := $(GUI_BUILD_DIR)/imgui.o \
                 $(GUI_BUILD_DIR)/imgui_draw.o \
                 $(GUI_BUILD_DIR)/imgui_tables.o \
                 $(GUI_BUILD_DIR)/imgui_widgets.o \
                 $(GUI_BUILD_DIR)/imgui_impl_sdl2.o \
                 $(GUI_BUILD_DIR)/imgui_impl_sdlrenderer2.o
GUI_APP_OBJ   := $(GUI_BUILD_DIR)/rxsh_gui.o \
                 $(GUI_BUILD_DIR)/GuiStyle.o \
                 $(GUI_BUILD_DIR)/GuiState.o \
                 $(GUI_BUILD_DIR)/GuiMonitorTab.o \
                 $(GUI_BUILD_DIR)/GuiMaintTabs.o \
                 $(GUI_BUILD_DIR)/GuiSkyplotTab.o \
                 $(GUI_BUILD_DIR)/RxshFormat.o
GUI_LINK_OBJ  := $(GUI_BUILD_DIR)/RxshLink.o \
                 $(GUI_BUILD_DIR)/RxshLinkRtkTcp.o

$(GUI_BUILD_DIR) $(HOST_BIN_DIR):
	mkdir -p $@

$(GUI_BUILD_DIR)/%.o: $(IMGUI_DIR)/%.cpp | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -O2 -I$(IMGUI_DIR) -I$(IMGUI_DIR)/backends $(GUI_SDL_CFLAGS) -c $< -o $@

$(GUI_BUILD_DIR)/%.o: $(IMGUI_DIR)/backends/%.cpp | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -O2 -I$(IMGUI_DIR) -I$(IMGUI_DIR)/backends $(GUI_SDL_CFLAGS) -c $< -o $@

$(GUI_LINK_OBJ): $(GUI_BUILD_DIR)/%.o: src/%.cpp inc/RxshLink.hpp inc/l1if_proto.h | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -Wall -O2 $(INC_FLAGS) -c $< -o $@

$(GUI_APP_OBJ): $(GUI_BUILD_DIR)/%.o: src/%.cpp inc/GuiStyle.hpp inc/RxshGuiState.hpp inc/RxshLink.hpp inc/RxshFormat.hpp inc/l1if_proto.h | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -Wall -Wextra -Werror -O2 $(INC_FLAGS) -isystem $(IMGUI_DIR) -isystem $(IMGUI_DIR)/backends $(GUI_SDL_CFLAGS) -c $< -o $@

rxsh-gui: $(HOST_BIN_DIR)/rxsh-gui
	@echo "[+] Built $(HOST_BIN_DIR)/rxsh-gui"

$(HOST_BIN_DIR)/rxsh-gui: $(GUI_IMGUI_OBJ) $(GUI_LINK_OBJ) $(GUI_APP_OBJ) | $(HOST_BIN_DIR)
	$(GUI_CXX) -std=c++17 -O2 -o $@ $^ $(GUI_SDL_LIBS) $(GUI_SYS_LIBS)

rxsh-host: | $(HOST_BIN_DIR)
	mkdir -p $(HOST_RXSH_DIR)
	$(RXSH_HOST_CC) -std=c11 -Wall -O2 $(INC_FLAGS) -c src/l1if_hal_net.c -o $(HOST_RXSH_DIR)/l1if_hal_net.o
	$(RXSH_HOST_CC) -std=c11 -Wall -O2 -ffunction-sections -fdata-sections $(INC_FLAGS) -c src/l1ifutil.c -o $(HOST_RXSH_DIR)/l1ifutil.o
	$(RXSH_HOST_CC) -std=c11 -Wall -O2 $(INC_FLAGS) -pthread -c src/constellation_c.c -o $(HOST_RXSH_DIR)/constellation_c.o
	$(RXSH_HOST_CXX) -std=c++17 -Wall -O2 $(INC_FLAGS) -pthread $(RXSH_HOST_GC) \
		-DL1IF_STATIC_VERSION -DCURRENT_HASH=\"$(GIT_HASH)\" \
		-DCURRENT_DATE=\"$(shell date +%Y-%m-%d)\" -DAPP_NAME=\"rxsh\" \
		src/rxsh.cpp src/RxshLink.cpp src/RxshLinkRtkTcp.cpp src/RxshFormat.cpp src/NcursesDisplay.cpp src/NcursesSkyMap.cpp \
		$(HOST_RXSH_DIR)/l1if_hal_net.o $(HOST_RXSH_DIR)/l1ifutil.o $(HOST_RXSH_DIR)/constellation_c.o \
		$(RXSH_HOST_LIBS) -o $(HOST_BIN_DIR)/rxsh-host
	@echo "[+] Built $(HOST_BIN_DIR)/rxsh-host"

HOST_RTKD_DIR     := build/host_rtkd_$(HOST_TAG)
HOST_RTKD_VER_OBJ := $(HOST_RTKD_DIR)/version_stamp.o
RTKD_HOST_SRCS := src/l1ifrtkd.cpp src/RtkSidecar.cpp src/RtkDiag.cpp src/RtkNavLink.cpp src/RtkTcpPublisher.cpp src/RtkReplay.cpp \
                  src/RtcmDecoder.cpp src/RtkLambda.cpp src/RtkSolver.cpp \
                  src/RtkSolverEkf.cpp src/RtkSolverUtil.cpp src/EphemerisMath.cpp src/ephemeris_math_c.c \
                  src/NavDecoder.cpp src/nav_decoder_c.c src/NavAlmanac.cpp src/nav_almanac_c.c src/constellation_c.c

$(HOST_RTKD_DIR):
	mkdir -p $@

$(HOST_RTKD_VER_OBJ): $(VERSION_SRC) | $(HOST_RTKD_DIR)
	$(RXSH_HOST_CC) -std=c11 -Wall -O2 -c $< -o $@

l1ifrtkd-host: $(HOST_BIN_DIR)/l1ifrtkd-host
	@echo "[+] Built $(HOST_BIN_DIR)/l1ifrtkd-host"

$(HOST_BIN_DIR)/l1ifrtkd-host: $(RTKD_HOST_SRCS) $(HOST_RTKD_VER_OBJ) inc/RtkSidecar.hpp inc/RtkTcpPublisher.hpp inc/RtkSolver.hpp inc/RtkLambda.hpp inc/RtcmDecoder.hpp inc/l1if_proto.h inc/version.h | $(HOST_BIN_DIR)
	$(RXSH_HOST_CXX) -std=c++17 -Wall -Wextra -Werror -O2 $(INC_FLAGS) -pthread \
		-DAPP_NAME=\"l1ifrtkd\" $(RTKD_HOST_SRCS) $(HOST_RTKD_VER_OBJ) -lm -lpthread -o $@

test-build: $(HOST_TEST_BINS)

test: $(HOST_TEST_BINS)
	@for t in $(HOST_TEST_BINS); do ./$$t || exit 1; done

test-riscv:
	$(MAKE) HOST_TEST_CXX="$(CROSS_COMPILE)g++" HOST_TEST_DIR="$(RISCV_TEST_DIR)" \
		HOST_TEST_EXTRA_FLAGS="-O2" test-build
	@echo "[+] Cross-compiled $(words $(HOST_TEST_BINS)) RISC-V unit tests -> $(RISCV_TEST_DIR)/"

lint:
	@if command -v cppcheck >/dev/null 2>&1; then \
		cppcheck --enable=warning,style,performance,portability --error-exitcode=1 \
			-Iinc --suppress=missingIncludeSystem src/ inc/; \
	else \
		echo "[!] cppcheck not installed; skipping static analysis"; \
	fi

DALB_DIR      := build/dalb
DALB_SAN_DIR  := build/dalb_san
DALB_COV_DIR  := build/dalb_cov
DALB_C_SRCS   := $(sort $(wildcard src/*_c.c) src/l1ifnavd.c)
DALB_HEAP_SRCS:= $(DALB_C_SRCS) src/l1iftrkd.c src/l1iftrkd_chan.c src/trkchan.c src/trkchan_pdi.c src/l1if_hal_spc.c src/l1if_hal_pps.c
DALB_READELF  := $(if $(CROSS_COMPILE),$(CROSS_COMPILE)readelf,readelf)

define DALB_STACK_PY
import glob, os, sys

su_dir = sys.argv[1]
entries = []
dyn_frames = []
for path in sorted(glob.glob(os.path.join(su_dir, "*.su"))):
    with open(path, "r") as fp:
        for line in fp:
            parts = line.rstrip("\n").split("\t")
            if len(parts) < 3:
                continue
            loc = parts[0]
            try:
                sz = int(parts[1])
            except ValueError:
                sz = 0
            qual = parts[2].strip()
            entries.append((sz, qual, loc))
            if qual == "dynamic":
                dyn_frames.append((sz, qual, loc))

entries.sort(key=lambda x: x[0], reverse=True)
print("[*] Top 15 C11 stack frames (bytes):")
for sz, qual, loc in entries[:15]:
    print(f"    {sz:6d} B  [{qual:<16}]  {loc}")

if dyn_frames:
    print("[-] FAIL: Unbounded/dynamic stack frames detected:")
    for sz, qual, loc in dyn_frames:
        print(f"    {sz:6d} B  [{qual}]  {loc}")
    sys.exit(1)
print(f"[+] Stack-usage check PASSED ({len(entries)} functions, max={entries[0][0] if entries else 0} B, 0 dynamic)")
endef
export DALB_STACK_PY

define GCOVR_TABLE_PY
import json, sys

with open(sys.argv[1], "r") as fp:
    data = json.load(fp)

hdr = f"{'File':<32} {'Stmt (Line)':>13} {'Line%':>8} {'Dec (Branch)':>13} {'Branch%':>9}"
print("\n" + hdr)
print("-" * len(hdr))
for f in sorted(data.get("files", []), key=lambda x: x.get("filename", "")):
    fn = f.get("filename", "")
    lc, lt = f.get("line_covered", 0), f.get("line_total", 0)
    bc, bt = f.get("branch_covered", 0), f.get("branch_total", 0)
    lp = (100.0 * lc / lt) if lt else 0.0
    bp = (100.0 * bc / bt) if bt else 0.0
    print(f"{fn:<32} {lc:>6}/{lt:<6} {lp:>7.1f}% {bc:>6}/{bt:<6} {bp:>8.1f}%")
print("-" * len(hdr))
tlc, tlt = data.get("line_covered", 0), data.get("line_total", 0)
tbc, tbt = data.get("branch_covered", 0), data.get("branch_total", 0)
tlp = (100.0 * tlc / tlt) if tlt else 0.0
tbp = (100.0 * tbc / tbt) if tbt else 0.0
print(f"{'TOTAL (src/*_c.c)':<32} {tlc:>6}/{tlt:<6} {tlp:>7.1f}% {tbc:>6}/{tbt:<6} {tbp:>8.1f}%\n")
endef
export GCOVR_TABLE_PY

dalb-check:
	@echo "=== [1/5] Zero-Heap Gate (src/*_c.c, l1ifnavd.c, l1iftrkd.c, trkchan.c) ==="
	@if grep -rnE '\b(malloc|calloc|realloc|free)\b' $(DALB_HEAP_SRCS); then \
		echo "[-] FAIL: Dynamic heap allocation found in pure-C11 DAL-B sources"; exit 1; \
	else \
		echo "[+] Zero-heap gate PASSED"; \
	fi
	@echo "=== [2/5] Zero-libstdc++ Gate (bin/l1ifnavd, bin/l1iftrkd) ==="
	@for bin in $(BIN_DIR)/l1ifnavd $(BIN_DIR)/l1iftrkd; do \
		if [ -f "$$bin" ]; then \
			if $(DALB_READELF) -d "$$bin" | grep -i "stdc++"; then \
				echo "[-] FAIL: $$bin links against libstdc++"; exit 1; \
			else \
				echo "[+] $$bin: zero libstdc++ dependency"; \
			fi; \
		else \
			echo "[*] Skipping $$bin (not built yet)"; \
		fi; \
	done
	@echo "=== [3/5] Strict C11 + -fanalyzer + -fstack-usage Gate ==="
	@rm -rf $(DALB_DIR) && mkdir -p $(DALB_DIR)
	@for f in $(DALB_C_SRCS); do \
		base=$$(basename "$$f" .c); \
		gcc -std=c11 -O2 -Wall -Wextra -Werror -fanalyzer -fstack-usage -Iinc -pthread \
			-DAPP_NAME=\"$$base\" -c "$$f" -o "$(DALB_DIR)/$$base.o" || exit 1; \
	done
	@python3 -c "$$DALB_STACK_PY" "$(DALB_DIR)"
	@echo "=== [4/5] Cppcheck C11 Gate ==="
	@if command -v cppcheck >/dev/null 2>&1; then \
		cppcheck --std=c11 --error-exitcode=1 --enable=warning,performance,portability \
			--suppress=missingIncludeSystem -Iinc $(DALB_C_SRCS); \
		echo "[+] Cppcheck gate PASSED"; \
	else \
		echo "[!] cppcheck not installed; skipping Cppcheck gate"; \
	fi
	@echo "=== [5/5] ASan + UBSan Host Unit Test Gate ==="
	@rm -rf $(DALB_SAN_DIR)
	@$(MAKE) HOST_TEST_DIR=$(DALB_SAN_DIR) \
		HOST_TEST_EXTRA_FLAGS="-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer" test
	@echo "[+] DO-178B Level B (dalb-check) ALL GATES PASSED"

define COV_SUMMARY_PY
import glob, gzip, json, os, subprocess, sys

cov_dir = sys.argv[1]
gcdas = sorted(glob.glob(os.path.join(cov_dir, "*.gcda")))
lines_cov, branches_cov, cond_cov = {}, {}, {}

for g in gcdas:
    bn = os.path.basename(g)
    subprocess.run(["gcov", "-b", "-j", bn], cwd=cov_dir, check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    jf = os.path.join(cov_dir, bn[:-5] + ".gcov.json.gz")
    if not os.path.exists(jf):
        continue
    with gzip.open(jf, "rt") as fp:
        data = json.load(fp)
    for fobj in data.get("files", []):
        fn = fobj.get("file", "")
        idx = fn.find("src/")
        if idx < 0:
            continue
        rel = fn[idx:]
        if not rel.endswith("_c.c"):
            continue
        lm = lines_cov.setdefault(rel, {})
        bm = branches_cov.setdefault(rel, {})
        cm = cond_cov.setdefault(rel, {})
        for ln in fobj.get("lines", []):
            lno = ln["line_number"]
            lm[lno] = max(lm.get(lno, 0), ln.get("count", 0))
            for bi, br in enumerate(ln.get("branches", [])):
                if br.get("throw", False):
                    continue
                bm[(lno, bi)] = max(bm.get((lno, bi), 0), br.get("count", 0))
            for ci, cd in enumerate(ln.get("conditions", [])):
                key = (lno, ci)
                prev_hit, prev_tot = cm.get(key, (0, 0))
                cm[key] = (max(prev_hit, cd.get("covered", 0)),
                           max(prev_tot, cd.get("count", 0)))

has_cond = any(bool(v) for v in cond_cov.values())
hdr = f"{'File':<32} {'Stmt (Line)':>13} {'Line%':>8} {'Dec (Branch)':>13} {'Branch%':>9}"
if has_cond:
    hdr += f" {'Conds':>11} {'Cond%':>8}"
print("\n" + hdr)
print("-" * len(hdr))

tl_h = tl_t = tb_h = tb_t = tc_h = tc_t = 0
for rel in sorted(lines_cov):
    lm, bm, cm = lines_cov[rel], branches_cov[rel], cond_cov[rel]
    lh, lt = sum(1 for v in lm.values() if v > 0), len(lm)
    bh, bt = sum(1 for v in bm.values() if v > 0), len(bm)
    ch = sum(h for h, _ in cm.values())
    ct = sum(t for _, t in cm.values())
    tl_h += lh; tl_t += lt; tb_h += bh; tb_t += bt; tc_h += ch; tc_t += ct
    lp = (100.0 * lh / lt) if lt else 0.0
    bp = (100.0 * bh / bt) if bt else 0.0
    row = f"{rel:<32} {lh:>6}/{lt:<6} {lp:>7.1f}% {bh:>6}/{bt:<6} {bp:>8.1f}%"
    if has_cond:
        cp = (100.0 * ch / ct) if ct else 0.0
        row += f" {ch:>5}/{ct:<5} {cp:>7.1f}%"
    print(row)

print("-" * len(hdr))
tlp = (100.0 * tl_h / tl_t) if tl_t else 0.0
tbp = (100.0 * tb_h / tb_t) if tb_t else 0.0
tot = f"{'TOTAL (src/*_c.c)':<32} {tl_h:>6}/{tl_t:<6} {tlp:>7.1f}% {tb_h:>6}/{tb_t:<6} {tbp:>8.1f}%"
if has_cond:
    tcp = (100.0 * tc_h / tc_t) if tc_t else 0.0
    tot += f" {tc_h:>5}/{tc_t:<5} {tcp:>7.1f}%"
print(tot + "\n")
endef
export COV_SUMMARY_PY

coverage:
	rm -rf $(DALB_COV_DIR)
	@$(MAKE) HOST_TEST_DIR=$(DALB_COV_DIR) HOST_TEST_EXTRA_FLAGS="--coverage -O0 -g" test
	@if command -v gcovr >/dev/null 2>&1; then \
		gcovr -r . --object-directory $(DALB_COV_DIR) --filter 'src/.*_c\.c$$' \
			--exclude-throw-branches \
			--html-details $(DALB_COV_DIR)/coverage.html \
			--json-summary $(DALB_COV_DIR)/summary.json; \
		python3 -c "$$GCOVR_TABLE_PY" "$(DALB_COV_DIR)/summary.json"; \
		echo "[+] HTML coverage report -> $(DALB_COV_DIR)/coverage.html"; \
	else \
		python3 -c "$$COV_SUMMARY_PY" "$(DALB_COV_DIR)"; \
	fi

$(HOST_TEST_DIR)/test_clock_math: tests/test_clock_math.cpp inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) $< -lm -o $@

$(HOST_TEST_DIR)/test_l1if_proto: tests/test_l1if_proto.cpp inc/l1if_proto.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_l1if_proto.cpp -o $@

$(HOST_TEST_DIR)/test_waas_decoder: tests/test_waas_decoder.cpp src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c inc/WaasDecoder.hpp inc/waas_decoder_c.h inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ephemeris_math_c.h inc/Ephemeris.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_waas_decoder.cpp src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_corrections: tests/test_waas_corrections.cpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ephemeris_math_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_waas_corrections.cpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_beta2: tests/test_waas_beta2.cpp tests/WaasBeta2Fixture.cpp tests/WaasBeta2Fixture.hpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/waas_store_c.c src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/nav_obs_waas_c.c src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/constellation_c.c inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/waas_store_c.h inc/nav_pvt_c.h inc/PvtSolver.hpp inc/ObsPreprocessor.hpp inc/VelocitySolver.hpp inc/EphemerisMath.hpp inc/ephemeris_math_c.h inc/NavEkf.hpp inc/ConstellationManager.hpp inc/constellation_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_waas_beta2.cpp tests/WaasBeta2Fixture.cpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/waas_store_c.c src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/nav_obs_waas_c.c src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_beta3: tests/test_waas_beta3.cpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/constellation_c.c inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/PvtSolver.hpp inc/ObsPreprocessor.hpp inc/VelocitySolver.hpp inc/EphemerisMath.hpp inc/ephemeris_math_c.h inc/NavEkf.hpp inc/ConstellationManager.hpp inc/constellation_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_waas_beta3.cpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_lpv_hysteresis: tests/test_lpv_hysteresis.cpp src/NavLpvHysteresis.cpp src/nav_lpv_hysteresis_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c inc/NavPvtLoop.hpp inc/nav_lpv_hysteresis_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ephemeris_math_c.h inc/NavTypes.hpp inc/PvtSolver.hpp
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_lpv_hysteresis.cpp src/NavLpvHysteresis.cpp src/nav_lpv_hysteresis_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_sbas_geo: tests/test_waas_sbas_geo.cpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ephemeris_math_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_waas_sbas_geo.cpp src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_iono: tests/test_waas_iono.cpp src/waas_iono_c.c src/waas_integrity_c.c inc/waas_protection_c.h inc/waas_integrity_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_waas_iono.cpp src/waas_iono_c.c src/waas_integrity_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_protection_ext: tests/test_waas_protection_ext.cpp src/waas_protection_c.c src/waas_iono_c.c src/waas_integrity_c.c src/ephemeris_math_c.c src/constellation_c.c inc/waas_protection_c.h inc/waas_integrity_c.h inc/ephemeris_math_c.h inc/constellation_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_waas_protection_ext.cpp src/waas_protection_c.c src/waas_iono_c.c src/waas_integrity_c.c src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_integrity_ext: tests/test_waas_integrity_ext.cpp src/waas_integrity_c.c inc/waas_integrity_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_waas_integrity_ext.cpp src/waas_integrity_c.c -lm -o $@

$(HOST_TEST_DIR)/test_waas_corrections_ext: tests/test_waas_corrections_ext.cpp src/waas_corrections_c.c src/waas_integrity_c.c inc/waas_corrections_c.h inc/waas_integrity_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_waas_corrections_ext.cpp src/waas_corrections_c.c src/waas_integrity_c.c -lm -o $@

$(HOST_TEST_DIR)/test_ephemeris_math: tests/test_ephemeris_math.cpp src/EphemerisMath.cpp src/ephemeris_math_c.c src/constellation_c.c inc/EphemerisMath.hpp inc/Ephemeris.h inc/ConstellationManager.hpp inc/constellation_c.h inc/PvtSolver.hpp
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_ephemeris_math.cpp src/EphemerisMath.cpp src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_obs_preprocessor: tests/test_obs_preprocessor.cpp src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/constellation_c.c inc/ObsPreprocessor.hpp inc/EphemerisMath.hpp inc/NavEkf.hpp inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ConstellationManager.hpp inc/constellation_c.h inc/PvtSolver.hpp inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_obs_preprocessor.cpp src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_obs_preprocessor_ext: tests/test_obs_preprocessor_ext.cpp src/nav_obs_prep_c.c src/obs_preprocessor_c.c src/nav_ekf_c.c src/ephemeris_math_c.c src/constellation_c.c inc/nav_pvt_c.h inc/obs_preprocessor_c.h inc/nav_ekf_c.h inc/ephemeris_math_c.h inc/constellation_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_obs_preprocessor_ext.cpp src/nav_obs_prep_c.c src/obs_preprocessor_c.c src/nav_ekf_c.c src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_nav_ekf: tests/test_nav_ekf.cpp src/NavEkf.cpp src/nav_ekf_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/constellation_c.c inc/NavEkf.hpp inc/EphemerisMath.hpp inc/PvtSolver.hpp inc/constellation_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_nav_ekf.cpp src/NavEkf.cpp src/nav_ekf_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_velocity_solver: tests/test_velocity_solver.cpp src/velocity_solver_c.c src/ephemeris_math_c.c src/nav_ekf_c.c src/constellation_c.c inc/velocity_solver_c.h inc/ephemeris_math_c.h inc/nav_ekf_c.h inc/constellation_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_velocity_solver.cpp src/velocity_solver_c.c src/ephemeris_math_c.c src/nav_ekf_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_pvt_solver: tests/test_pvt_solver.cpp src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/constellation_c.c inc/PvtSolver.hpp inc/ObsPreprocessor.hpp inc/VelocitySolver.hpp inc/EphemerisMath.hpp inc/NavEkf.hpp inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ConstellationManager.hpp inc/constellation_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_pvt_solver.cpp src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_pvt_solver_ext: tests/test_pvt_solver_ext.cpp src/nav_pvt_loop_c.c src/nav_pvt_solve_c.c src/nav_obs_prep_c.c src/pvt_solver_c.c src/obs_preprocessor_c.c src/nav_ekf_c.c src/velocity_solver_c.c src/nav_lpv_hysteresis_c.c src/waas_protection_c.c src/waas_iono_c.c src/waas_integrity_c.c src/ephemeris_math_c.c src/constellation_c.c inc/nav_engine_c.h inc/nav_pvt_c.h inc/pvt_solver_c.h inc/obs_preprocessor_c.h inc/nav_ekf_c.h inc/velocity_solver_c.h inc/nav_lpv_hysteresis_c.h inc/waas_protection_c.h inc/waas_integrity_c.h inc/ephemeris_math_c.h inc/constellation_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_pvt_solver_ext.cpp src/nav_pvt_loop_c.c src/nav_pvt_solve_c.c src/nav_obs_prep_c.c src/pvt_solver_c.c src/obs_preprocessor_c.c src/nav_ekf_c.c src/velocity_solver_c.c src/nav_lpv_hysteresis_c.c src/waas_protection_c.c src/waas_iono_c.c src/waas_integrity_c.c src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_nav_decoder: tests/test_nav_decoder.cpp src/NavDecoder.cpp src/nav_decoder_c.c src/NavAlmanac.cpp src/nav_almanac_c.c src/ChannelManager.cpp src/ChannelSync.cpp src/channel_sync_c.c src/ChannelUi.cpp src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c src/constellation_c.c inc/NavDecoder.h inc/nav_decoder_c.h inc/ChannelManager.hpp inc/channel_sync_c.h inc/EepromStorage.hpp inc/ConstellationManager.hpp inc/constellation_c.h inc/WaasDecoder.hpp inc/waas_decoder_c.h inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ephemeris_math_c.h inc/Ephemeris.h inc/tracking_ipc.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_nav_decoder.cpp src/NavDecoder.cpp src/nav_decoder_c.c src/NavAlmanac.cpp src/nav_almanac_c.c src/ChannelManager.cpp src/ChannelSync.cpp src/channel_sync_c.c src/ChannelUi.cpp src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_nav_decoder_ext: tests/test_nav_decoder_ext.cpp src/nav_decoder_c.c src/nav_almanac_c.c inc/nav_decoder_c.h inc/nav_almanac_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_nav_decoder_ext.cpp src/nav_decoder_c.c src/nav_almanac_c.c -lm -o $@

$(HOST_TEST_DIR)/test_channel_sync: tests/test_channel_sync.cpp src/ChannelManager.cpp src/ChannelSync.cpp src/channel_sync_c.c src/ChannelUi.cpp src/ChannelObs.cpp src/channel_obs_c.c src/NavDecoder.cpp src/nav_decoder_c.c src/NavAlmanac.cpp src/nav_almanac_c.c src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c src/constellation_c.c inc/ChannelManager.hpp inc/channel_sync_c.h inc/channel_obs_c.h inc/NavDecoder.h inc/nav_decoder_c.h inc/EepromStorage.hpp inc/ConstellationManager.hpp inc/constellation_c.h inc/WaasDecoder.hpp inc/waas_decoder_c.h inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ephemeris_math_c.h inc/Ephemeris.h inc/tracking_ipc.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_channel_sync.cpp src/ChannelManager.cpp src/ChannelSync.cpp src/channel_sync_c.c src/ChannelUi.cpp src/ChannelObs.cpp src/channel_obs_c.c src/NavDecoder.cpp src/nav_decoder_c.c src/NavAlmanac.cpp src/nav_almanac_c.c src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_channel_obs: tests/test_channel_obs.cpp src/channel_obs_c.c src/channel_sync_c.c inc/channel_obs_c.h inc/channel_sync_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_channel_obs.cpp src/channel_obs_c.c src/channel_sync_c.c -lm -o $@

$(HOST_TEST_DIR)/test_channel_sync_ext: tests/test_channel_sync_ext.cpp src/channel_sync_c.c inc/channel_sync_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_channel_sync_ext.cpp src/channel_sync_c.c -lm -o $@

$(HOST_TEST_DIR)/test_nav_almanac: tests/test_nav_almanac.cpp src/nav_almanac_c.c inc/nav_almanac_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_nav_almanac.cpp src/nav_almanac_c.c -lm -o $@

$(HOST_TEST_DIR)/test_constellation: tests/test_constellation.cpp src/constellation_c.c inc/constellation_c.h inc/ConstellationManager.hpp inc/Ephemeris.h inc/nav_decoder_c.h inc/nav_almanac_c.h inc/waas_decoder_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_constellation.cpp src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_rtcm_decoder: tests/test_rtcm_decoder.cpp src/RtcmDecoder.cpp inc/RtcmDecoder.hpp
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_rtcm_decoder.cpp src/RtcmDecoder.cpp -lm -o $@

$(HOST_TEST_DIR)/test_rtk_solver: tests/test_rtk_solver.cpp tests/RtkSimWorld.cpp tests/RtkSimWorld.hpp src/RtkSolver.cpp src/RtkSolverEkf.cpp src/RtkSolverUtil.cpp src/RtkLambda.cpp src/EphemerisMath.cpp src/ephemeris_math_c.c src/constellation_c.c inc/RtkSolver.hpp inc/RtkLambda.hpp inc/RtcmDecoder.hpp inc/EphemerisMath.hpp inc/Ephemeris.h inc/constellation_c.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_rtk_solver.cpp tests/RtkSimWorld.cpp src/RtkSolver.cpp src/RtkSolverEkf.cpp src/RtkSolverUtil.cpp src/RtkLambda.cpp src/EphemerisMath.cpp src/ephemeris_math_c.c src/constellation_c.c -lm -o $@

$(HOST_TEST_DIR)/test_rtk_tcp_stream: tests/test_rtk_tcp_stream.cpp src/RtkTcpPublisher.cpp src/RxshLink.cpp src/RxshLinkRtkTcp.cpp inc/RtkTcpPublisher.hpp inc/RxshLink.hpp inc/l1if_proto.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_rtk_tcp_stream.cpp src/RtkTcpPublisher.cpp src/RxshLink.cpp src/RxshLinkRtkTcp.cpp -o $@

$(HOST_TEST_DIR)/test_rxsh_format: tests/test_rxsh_format.cpp src/RxshFormat.cpp inc/RxshFormat.hpp
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_rxsh_format.cpp src/RxshFormat.cpp -lm -o $@

$(HOST_TEST_DIR)/test_search_manager: tests/test_search_manager.cpp src/search_manager_c.c src/search_pcs_c.c src/ephemeris_math_c.c inc/search_manager_c.h inc/ephemeris_math_c.h inc/l1if_proto.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_search_manager.cpp src/search_manager_c.c src/search_pcs_c.c src/ephemeris_math_c.c -lm -o $@

$(HOST_TEST_DIR)/test_pcs_cache: tests/test_pcs_cache.cpp src/search_pcs_c.c inc/search_manager_c.h inc/l1if_proto.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_pcs_cache.cpp src/search_pcs_c.c -lm -o $@

$(HOST_TEST_DIR)/test_acq_eng: tests/test_acq_eng.cpp src/acq_eng_c.c src/g2init.c inc/acq_eng_c.h inc/g2init.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_acq_eng.cpp src/acq_eng_c.c src/g2init.c -lm -o $@

$(HOST_TEST_DIR)/test_trkchan: tests/test_trkchan.cpp src/trkchan.c src/trkchan_pdi.c src/l1if_hal_spc.c src/g2init.c src/channel_sync_c.c inc/trkchan.h inc/spc.h inc/l1if_hal.h inc/tracking_ipc.h inc/channel_sync_c.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) tests/test_trkchan.cpp src/trkchan.c src/trkchan_pdi.c src/l1if_hal_spc.c src/g2init.c src/channel_sync_c.c -lm -o $@

$(HOST_TEST_DIR)/test_nav_replay: tests/test_nav_replay.cpp tests/NavReplayFixture.cpp tests/NavReplayFixture.hpp src/NavReplay.cpp src/NavLpvHysteresis.cpp src/nav_lpv_hysteresis_c.c src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/ChannelManager.cpp src/ChannelSync.cpp src/channel_sync_c.c src/ChannelUi.cpp src/ChannelObs.cpp src/channel_obs_c.c src/NavDecoder.cpp src/nav_decoder_c.c src/NavAlmanac.cpp src/nav_almanac_c.c src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/constellation_c.c inc/NavReplay.hpp inc/NavPvtLoop.hpp inc/nav_lpv_hysteresis_c.h inc/PvtSolver.hpp inc/ObsPreprocessor.hpp inc/VelocitySolver.hpp inc/EphemerisMath.hpp inc/NavEkf.hpp inc/ChannelManager.hpp inc/channel_sync_c.h inc/channel_obs_c.h inc/NavDecoder.h inc/nav_decoder_c.h inc/WaasDecoder.hpp inc/waas_decoder_c.h inc/WaasCorrections.hpp inc/waas_corrections_c.h inc/WaasIntegrity.hpp inc/waas_integrity_c.h inc/waas_protection_c.h inc/ConstellationManager.hpp inc/constellation_c.h inc/EepromStorage.hpp inc/l1if_proto.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) $(HOST_TEST_CXXFLAGS) -pthread tests/test_nav_replay.cpp tests/NavReplayFixture.cpp src/NavReplay.cpp src/NavLpvHysteresis.cpp src/nav_lpv_hysteresis_c.c src/PvtSolver.cpp src/pvt_solver_c.c src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/obs_preprocessor_c.c src/VelocitySolver.cpp src/velocity_solver_c.c src/EphemerisMath.cpp src/ephemeris_math_c.c src/NavEkf.cpp src/nav_ekf_c.c src/ChannelManager.cpp src/ChannelSync.cpp src/channel_sync_c.c src/ChannelUi.cpp src/ChannelObs.cpp src/channel_obs_c.c src/NavDecoder.cpp src/nav_decoder_c.c src/NavAlmanac.cpp src/nav_almanac_c.c src/WaasDecoder.cpp src/waas_decoder_c.c src/WaasCorrections.cpp src/waas_corrections_c.c src/WaasIntegrity.cpp src/waas_integrity_c.c src/WaasProtection.cpp src/waas_protection_c.c src/waas_iono_c.c src/constellation_c.c -lm -o $@


-include $(BUILD_DIR)/*.d
