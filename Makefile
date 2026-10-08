CXX = g++

# Ask Git for the current hash and date
GIT_HASH := $(shell git -C ../L1IF rev-parse HEAD || echo "unknown")
BUILD_DATE := $(shell date +"%Y-%m-%d")

# Pass them into the C++ compiler, including the new irq directory
CXXFLAGS = -Wall -O2 -I../L1IF/inc -I../irq -DCURRENT_HASH=\"$(GIT_HASH)\" \
	-DCURRENT_DATE=\"$(BUILD_DATE)\" -DAPP_NAME=\"spc_track\"

# Our local application files
RX_SRC = L1IFEng.cpp AcqEng.cpp TrkChan.cpp 

# The shared L1IF files
L1IF_SRC = ../L1IF/src/L1IFUtil.cpp ../L1IF/src/g2init.cpp ../L1IF/src/versionInfo.cpp

# Combine them all for compilation
ALL_SRC = $(RX_SRC) $(L1IF_SRC)

# Default target now builds both executables
all: rx

rx: $(ALL_SRC)
	$(CXX) $(CXXFLAGS) -o $@ $^ -lm

clean:
	rm -f rx tracking_prn*.csv