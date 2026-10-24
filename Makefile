CC  = gcc
CXX = g++

GIT_HASH   := $(shell git rev-parse HEAD || echo "unknown")
BUILD_DATE := $(shell date +"%Y-%m-%d")

CFLAGS   = -std=c11 -Wall -O3 -I. -I../L1IF/inc -I../irq -pthread \
           -DCURRENT_HASH=\"$(GIT_HASH)\" \
           -DCURRENT_DATE=\"$(BUILD_DATE)\"

CXXFLAGS = -std=c++17 -Wall -O3 -I. -I../L1IF/inc -I../irq -pthread \
           -DCURRENT_HASH=\"$(GIT_HASH)\" \
           -DCURRENT_DATE=\"$(BUILD_DATE)\"

LDFLAGS  = -lrt -lncurses -lm -lpthread

# Core Shared C Files
C_LIB_SRC  = osal_linux.c ../L1IF/src/l1ifutil.c ../L1IF/src/g2init.c
C_LIB_OBJ  = osal_linux.o l1ifutil.o g2init.o

# 1. Navigation Shell (Outer Application - C++)
NAV_SRC = rxsh.cpp AcqEng.cpp NavDecoder.cpp
NAV_HDR = NavTypes.hpp SearchManager.hpp ChannelManager.hpp NcursesDisplay.hpp \
          PvtSolver.hpp ConstellationManager.hpp AcqEng.h NavDecoder.h \
          Ephemeris.h tracking_ipc.h NvramStorage.h EepromStorage.hpp \
					StartupManager.hpp

# 2. Tracking Manager Daemon (100% Pure C)
DAEMON_SRC = l1iftrkd.c trkchan.c $(C_LIB_SRC)
DAEMON_HDR = trkchan.h tracking_ipc.h ../irq/spc.h

# 3. Utilities
SEED_SRC = seed_nvram.cpp $(C_LIB_SRC)

all: rxsh l1iftrkd seed_nvram

rxsh: $(NAV_SRC) $(NAV_HDR) $(C_LIB_SRC)
	$(CC)  $(CFLAGS)   -c osal_linux.c -o osal_linux.o
	$(CC)  $(CFLAGS)   -c ../L1IF/src/l1ifutil.c -o l1ifutil.o
	$(CC)  $(CFLAGS)   -c ../L1IF/src/g2init.c -o g2init.o
	$(CXX) $(CXXFLAGS) -DAPP_NAME=\"rxsh\" -o $@ $(filter %.cpp,$^) $(C_LIB_OBJ) $(LDFLAGS) -lstdc++

# Compiled and linked 100% in pure C!
l1iftrkd: $(DAEMON_SRC) $(DAEMON_HDR)
	$(CC) $(CFLAGS) -DAPP_NAME=\"l1iftrkd\" -o $@ $(filter %.c,$^) $(LDFLAGS)

seed_nvram: seed_nvram.cpp NvramStorage.h $(C_LIB_SRC)
	$(CC)  $(CFLAGS)   -c osal_linux.c -o osal_linux.o
	$(CC)  $(CFLAGS)   -c ../L1IF/src/l1ifutil.c -o l1ifutil.o
	$(CC)  $(CFLAGS)   -c ../L1IF/src/g2init.c -o g2init.o
	$(CXX) $(CXXFLAGS) -o $@ $(filter %.cpp,$^) $(C_LIB_OBJ) $(LDFLAGS) -lstdc++

clean:
	rm -f rxsh l1iftrkd seed_nvram *.csv *.o