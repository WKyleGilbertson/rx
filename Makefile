# --- Unified DO-178C L1IFCape Makefile ---

CXX = g++

GIT_HASH := $(shell git rev-parse HEAD 2>/dev/null || echo "flattened")
BUILD_DATE := $(shell date +"%Y-%m-%d")

CXXFLAGS = -Wall -O2 -I. -I../L1IF/inc -I../irq -pthread -DCURRENT_HASH=\"$(GIT_HASH)\" -DCURRENT_DATE=\"$(BUILD_DATE)\"
LDFLAGS  = -lrt -lncurses -lm -lpthread

# Core Shared Files
IPC_SRC  = osal_linux.cpp
L1IF_SRC = ../L1IF/src/L1IFUtil.cpp ../L1IF/src/g2init.cpp ../L1IF/src/versionInfo.cpp

# 1. Navigation Shell (Outer Application)
NAV_SRC = nav_shell.cpp AcqEng.cpp NavDecoder.cpp $(IPC_SRC) $(L1IF_SRC)

# 2. Tracking Manager Daemon (Hardware Controller)
DAEMON_SRC = L1IFTrkd.cpp TrkChan.cpp $(IPC_SRC) $(L1IF_SRC)

# 3. Utilities
SEED_SRC = seed_nvram.cpp $(L1IF_SRC)

all: nav_shell L1IFTrkd seed_nvram

nav_shell: $(NAV_SRC)
	$(CXX) $(CXXFLAGS) -DAPP_NAME=\"nav_shell\" -o $@ $^ $(LDFLAGS)

L1IFTrkd: $(DAEMON_SRC)
	$(CXX) $(CXXFLAGS) -DAPP_NAME=\"L1IFTrkd\" -o $@ $^ $(LDFLAGS)

seed_nvram: $(SEED_SRC)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)

clean:
	rm -f nav_shell L1IFTrkd seed_nvram *.csv