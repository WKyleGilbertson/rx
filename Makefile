HOST_ARCH := $(shell uname -m)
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

ifneq ($(MAKECMDGOALS),clean)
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
            $(BUILD_DIR)/l1if_hal_spc.o $(BUILD_DIR)/l1if_hal_i2c.o $(BUILD_DIR)/l1if_hal_fft.o $(BUILD_DIR)/l1if_hal_net.o

NAV_CORE_OBJ = $(BUILD_DIR)/AcqEng.o \
               $(BUILD_DIR)/NavDecoder.o \
               $(BUILD_DIR)/NavAlmanac.o \
               $(BUILD_DIR)/WaasDecoder.o \
               $(BUILD_DIR)/WaasCorrections.o \
               $(BUILD_DIR)/SearchManager.o \
               $(BUILD_DIR)/SearchScanner.o \
               $(BUILD_DIR)/SearchEviction.o \
               $(BUILD_DIR)/SearchHandoff.o \
               $(BUILD_DIR)/EphemerisMath.o \
               $(BUILD_DIR)/PvtSolver.o \
               $(BUILD_DIR)/ObsPreprocessor.o \
               $(BUILD_DIR)/ObsWaasWeighting.o \
               $(BUILD_DIR)/NavEkf.o \
               $(BUILD_DIR)/VelocitySolver.o \
               $(BUILD_DIR)/EepromStorage.o \
               $(BUILD_DIR)/ChannelManager.o \
               $(BUILD_DIR)/ChannelSync.o \
               $(BUILD_DIR)/ChannelUi.o \
               $(BUILD_DIR)/ChannelObs.o \
               $(BUILD_DIR)/NavEngine.o \
               $(BUILD_DIR)/NavEngineC2.o \
               $(BUILD_DIR)/NavPvtLoop.o \
               $(BUILD_DIR)/NetworkInterface.o \
               $(BUILD_DIR)/NtripClient.o \
               $(BUILD_DIR)/BinaryLogger.o

NAVD_OBJ  = $(BUILD_DIR)/l1ifnavd.o $(NAV_CORE_OBJ)

NAV_OBJ   = $(BUILD_DIR)/rxsh.o \
            $(BUILD_DIR)/RxshLink.o \
            $(BUILD_DIR)/NcursesDisplay.o \
            $(BUILD_DIR)/NcursesSkyMap.o \
            $(NAV_CORE_OBJ)

TRKD_OBJ  = $(BUILD_DIR)/l1iftrkd.o \
            $(BUILD_DIR)/trkchan.o

SEED_OBJ  = $(BUILD_DIR)/seed_nvram.o

.PHONY: all rxsh rxsh-host rxsh-gui l1iftrkd l1ifnavd seed_nvram clean test \
        install install-all install-rxsh install-l1iftrkd install-l1ifnavd install-seed_nvram install-service

all: rxsh l1iftrkd l1ifnavd seed_nvram

rxsh: $(BIN_DIR)/rxsh
l1iftrkd: $(BIN_DIR)/l1iftrkd
l1ifnavd: $(BIN_DIR)/l1ifnavd
seed_nvram: $(BIN_DIR)/seed_nvram

$(BUILD_DIR) $(BIN_DIR):
	mkdir -p $@

$(HAL_LIB): $(HAL_OBJ) | $(BUILD_DIR)
	$(AR) rcs $@ $^

$(VERSION_OBJ): $(VERSION_SRC) | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BIN_DIR)/l1iftrkd: $(TRKD_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

$(BIN_DIR)/l1ifnavd: $(NAVD_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS) -lstdc++

$(BIN_DIR)/rxsh: $(NAV_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS) -lncurses -lstdc++

$(BIN_DIR)/seed_nvram: $(SEED_OBJ) $(VERSION_OBJ) $(HAL_LIB) | $(BIN_DIR)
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

clean:
	rm -rf build $(BIN_DIR)
HOST_TAG      := $(shell uname -s)_$(shell uname -m)
HOST_BIN_DIR  := $(BIN_DIR)/$(HOST_TAG)
HOST_TEST_CXX ?= g++
HOST_TEST_DIR := build/host_test_$(HOST_TAG)
HOST_RXSH_DIR := build/host_rxsh_$(HOST_TAG)
HOST_TEST_BINS := $(HOST_TEST_DIR)/test_clock_math \
                  $(HOST_TEST_DIR)/test_waas_decoder \
                  $(HOST_TEST_DIR)/test_waas_corrections \
                  $(HOST_TEST_DIR)/test_l1if_proto \
                  $(HOST_TEST_DIR)/test_ephemeris_math \
                  $(HOST_TEST_DIR)/test_obs_preprocessor

ifeq ($(shell uname -s),Darwin)
RXSH_HOST_CC      := clang
RXSH_HOST_CXX     := clang++
RXSH_HOST_GC      := -Wl,-dead_strip
RXSH_HOST_LIBS    := -lncurses -lm -lpthread
GUI_CXX            = clang++
GUI_SDL_PREFIX     = $(shell brew --prefix sdl2 2>/dev/null)
GUI_SDL_CFLAGS     = $(shell sdl2-config --cflags 2>/dev/null || pkg-config --cflags sdl2 2>/dev/null || echo "-I$(GUI_SDL_PREFIX)/include/SDL2 -I$(GUI_SDL_PREFIX)/include")
GUI_SDL_LIBS       = $(shell sdl2-config --libs 2>/dev/null || pkg-config --libs sdl2 2>/dev/null || echo "-L$(GUI_SDL_PREFIX)/lib -lSDL2")
GUI_SYS_LIBS       = -lm -lpthread
else
RXSH_HOST_CC      := gcc
RXSH_HOST_CXX     := $(HOST_TEST_CXX)
RXSH_HOST_GC      := -Wl,--gc-sections
RXSH_HOST_LIBS    := -lncurses -lrt -lm -lpthread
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
                 $(GUI_BUILD_DIR)/GuiMaintTabs.o
GUI_LINK_OBJ  := $(GUI_BUILD_DIR)/RxshLink.o

$(GUI_BUILD_DIR) $(HOST_BIN_DIR):
	mkdir -p $@

$(GUI_BUILD_DIR)/%.o: $(IMGUI_DIR)/%.cpp | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -O2 -I$(IMGUI_DIR) -I$(IMGUI_DIR)/backends $(GUI_SDL_CFLAGS) -c $< -o $@

$(GUI_BUILD_DIR)/%.o: $(IMGUI_DIR)/backends/%.cpp | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -O2 -I$(IMGUI_DIR) -I$(IMGUI_DIR)/backends $(GUI_SDL_CFLAGS) -c $< -o $@

$(GUI_LINK_OBJ): src/RxshLink.cpp inc/RxshLink.hpp inc/l1if_proto.h | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -Wall -O2 $(INC_FLAGS) -c $< -o $@

$(GUI_APP_OBJ): $(GUI_BUILD_DIR)/%.o: src/%.cpp inc/GuiStyle.hpp inc/RxshGuiState.hpp inc/RxshLink.hpp inc/l1if_proto.h | $(GUI_BUILD_DIR)
	$(GUI_CXX) -std=c++17 -Wall -Wextra -Werror -O2 $(INC_FLAGS) -isystem $(IMGUI_DIR) -isystem $(IMGUI_DIR)/backends $(GUI_SDL_CFLAGS) -c $< -o $@

rxsh-gui: $(HOST_BIN_DIR)/rxsh-gui
	@echo "[+] Built $(HOST_BIN_DIR)/rxsh-gui"

$(HOST_BIN_DIR)/rxsh-gui: $(GUI_IMGUI_OBJ) $(GUI_LINK_OBJ) $(GUI_APP_OBJ) | $(HOST_BIN_DIR)
	$(GUI_CXX) -std=c++17 -O2 -o $@ $^ $(GUI_SDL_LIBS) $(GUI_SYS_LIBS)

rxsh-host: | $(HOST_BIN_DIR)
	mkdir -p $(HOST_RXSH_DIR)
	$(RXSH_HOST_CC) -std=c11 -Wall -O2 $(INC_FLAGS) -c src/l1if_hal_net.c -o $(HOST_RXSH_DIR)/l1if_hal_net.o
	$(RXSH_HOST_CC) -std=c11 -Wall -O2 -ffunction-sections -fdata-sections $(INC_FLAGS) -c src/l1ifutil.c -o $(HOST_RXSH_DIR)/l1ifutil.o
	$(RXSH_HOST_CXX) -std=c++17 -Wall -O2 $(INC_FLAGS) -pthread $(RXSH_HOST_GC) \
		-DL1IF_STATIC_VERSION -DCURRENT_HASH=\"$(GIT_HASH)\" \
		-DCURRENT_DATE=\"$(shell date +%Y-%m-%d)\" -DAPP_NAME=\"rxsh\" \
		src/rxsh.cpp src/RxshLink.cpp src/NcursesDisplay.cpp src/NcursesSkyMap.cpp \
		$(HOST_RXSH_DIR)/l1if_hal_net.o $(HOST_RXSH_DIR)/l1ifutil.o \
		$(RXSH_HOST_LIBS) -o $(HOST_BIN_DIR)/rxsh-host
	@echo "[+] Built $(HOST_BIN_DIR)/rxsh-host"

test: $(HOST_TEST_BINS)
	@for t in $(HOST_TEST_BINS); do ./$$t || exit 1; done

$(HOST_TEST_DIR)/test_clock_math: tests/test_clock_math.cpp inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) -std=c++17 -Wall -Wextra -Werror $(INC_FLAGS) $< -lm -o $@

$(HOST_TEST_DIR)/test_l1if_proto: tests/test_l1if_proto.cpp inc/l1if_proto.h inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) -std=c++17 -Wall -Wextra -Werror $(INC_FLAGS) tests/test_l1if_proto.cpp -o $@

$(HOST_TEST_DIR)/test_waas_decoder: tests/test_waas_decoder.cpp src/WaasDecoder.cpp src/WaasCorrections.cpp inc/WaasDecoder.hpp inc/WaasCorrections.hpp inc/Ephemeris.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) -std=c++17 -Wall -Wextra -Werror $(INC_FLAGS) tests/test_waas_decoder.cpp src/WaasDecoder.cpp src/WaasCorrections.cpp -lm -o $@

$(HOST_TEST_DIR)/test_waas_corrections: tests/test_waas_corrections.cpp src/WaasCorrections.cpp inc/WaasCorrections.hpp
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) -std=c++17 -Wall -Wextra -Werror $(INC_FLAGS) tests/test_waas_corrections.cpp src/WaasCorrections.cpp -lm -o $@

$(HOST_TEST_DIR)/test_ephemeris_math: tests/test_ephemeris_math.cpp src/EphemerisMath.cpp inc/EphemerisMath.hpp inc/Ephemeris.h inc/ConstellationManager.hpp inc/PvtSolver.hpp
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) -std=c++17 -Wall -Wextra -Werror $(INC_FLAGS) tests/test_ephemeris_math.cpp src/EphemerisMath.cpp -lm -o $@

$(HOST_TEST_DIR)/test_obs_preprocessor: tests/test_obs_preprocessor.cpp src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/EphemerisMath.cpp src/NavEkf.cpp src/WaasCorrections.cpp inc/ObsPreprocessor.hpp inc/EphemerisMath.hpp inc/NavEkf.hpp inc/WaasCorrections.hpp inc/PvtSolver.hpp inc/l1ifutil.h
	mkdir -p $(HOST_TEST_DIR)
	$(HOST_TEST_CXX) -std=c++17 -Wall -Wextra -Werror $(INC_FLAGS) tests/test_obs_preprocessor.cpp src/ObsPreprocessor.cpp src/ObsWaasWeighting.cpp src/EphemerisMath.cpp src/NavEkf.cpp src/WaasCorrections.cpp -lm -o $@


-include $(BUILD_DIR)/*.d
