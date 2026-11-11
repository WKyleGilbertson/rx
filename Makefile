CC  = gcc
CXX = g++

GIT_HASH   := $(shell git rev-parse HEAD 2>/dev/null || echo "unknown")
BUILD_DATE := $(shell date +"%Y-%m-%d")

INC_Flags = -Iinc
CFLAGS    = -std=c11 -Wall -O3 $(INC_Flags) -pthread \
            -DCURRENT_HASH=\"$(GIT_HASH)\" \
            -DCURRENT_DATE=\"$(BUILD_DATE)\"

CXXFLAGS  = -std=c++17 -Wall -O3 $(INC_Flags) -pthread \
            -DCURRENT_HASH=\"$(GIT_HASH)\" \
            -DCURRENT_DATE=\"$(BUILD_DATE)\"

LDFLAGS   = -lrt -lncurses -lm -lpthread

BUILD_DIR = build

# Shared C library objects
C_LIB_OBJ = $(BUILD_DIR)/osal_linux.o \
            $(BUILD_DIR)/l1ifutil.o \
            $(BUILD_DIR)/g2init.o \
            $(BUILD_DIR)/l1if_hal.o

# 1. Navigation Shell (C++)
NAV_OBJ   = $(BUILD_DIR)/rxsh.o \
            $(BUILD_DIR)/AcqEng.o \
            $(BUILD_DIR)/NavDecoder.o \
						$(BUILD_DIR)/SearchManager.o \
						$(BUILD_DIR)/EphemerisMath.o \
						$(BUILD_DIR)/PvtSolver.o \
						$(BUILD_DIR)/ChannelManager.o \
						$(BUILD_DIR)/NetworkInterface.o

# 2. Tracking Daemon (100% Pure C)
TRKD_OBJ  = $(BUILD_DIR)/l1iftrkd.o \
            $(BUILD_DIR)/trkchan.o

# 3. NVRAM Seeder Utility
SEED_OBJ  = $(BUILD_DIR)/seed_nvram.o

all: $(BUILD_DIR) rxsh l1iftrkd seed_nvram

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

# Link binaries
rxsh: $(NAV_OBJ) $(C_LIB_OBJ)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS) -lstdc++

l1iftrkd: $(TRKD_OBJ) $(C_LIB_OBJ)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

seed_nvram: $(SEED_OBJ) $(C_LIB_OBJ)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS) -lstdc++

# Compile C++ objects (with automatic header dependency tracking -MMD -MP)
$(BUILD_DIR)/%.o: src/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -MMD -MP -DAPP_NAME=\"$(basename $(notdir $<))\" -c $< -o $@

# Compile C objects
$(BUILD_DIR)/%.o: src/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -MMD -MP -DAPP_NAME=\"$(basename $(notdir $<))\" -c $< -o $@

-include $(BUILD_DIR)/*.d

clean:
	rm -rf $(BUILD_DIR) rxsh l1iftrkd seed_nvram *.csv