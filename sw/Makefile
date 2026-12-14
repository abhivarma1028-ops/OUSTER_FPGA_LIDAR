# lidar_app. "make" builds for the board (native g++). "make mock" builds the PC test version.
CXX      ?= g++
CC       ?= gcc
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra
CFLAGS   ?= -std=c99 -O2 -Wall -Wextra
HDRS      = $(wildcard *.hpp) ../golden/lidar_model.h
PYTHON   ?= python3
PACK     ?= test_pack.bin

all: lidar_app
mock: lidar_app_mock

model.o: ../golden/lidar_model.c ../golden/lidar_model.h
	$(CC) $(CFLAGS) -c -o $@ $<
lidar_app: main.cpp $(HDRS) model.o
	$(CXX) $(CXXFLAGS) -o $@ main.cpp model.o
lidar_app_mock: main.cpp $(HDRS) model.o
	$(CXX) $(CXXFLAGS) -DLIDAR_MOCK -o $@ main.cpp model.o

# Mock test: no hardware. 64 packets, a clean run, a fault run, a dropped-packet run.
test: lidar_app_mock
	$(PYTHON) ../tools/make_board_pack.py $(PACK) ../data/urban_drive/OS-1-128_v3.0.1_1024x10_20230216_142857-000.pcap ../data/urban_drive/OS-1-128_v3.0.1_1024x10_20230216_142857.json 64
	@echo "=== clean run ==="
	./lidar_app_mock --pack $(PACK) --out test_points.bin | tail -30
	./lidar_app_mock --pack $(PACK) | grep -q "RESULT: PASS"
	@echo "=== fault injection on beam 5 ==="
	./lidar_app_mock --pack $(PACK) --inject-fault 5 | grep -E "TBL_FAULT|POINTS|RESULT"
	./lidar_app_mock --pack $(PACK) --inject-fault 5 | grep -q "RESULT: PASS"
	@echo "=== every 7th packet dropped ==="
	./lidar_app_mock --pack $(PACK) --drop 7 | grep -E "GAPS|LOST_COLS|PKTS_IN|RESULT"
	./lidar_app_mock --pack $(PACK) --drop 7 | grep -q "RESULT: PASS"
	@echo "=== negative check: the app must report FAIL when the model is wrong ==="
	! ./lidar_app_mock --pack $(PACK) --model-fault 5 > /dev/null 2>&1
	@echo "make test: all passed"

# Board binary built on the PC (the KR260 image has no compiler and no internet).
# Needs: sudo apt install g++-aarch64-linux-gnu.  Static, so no library version can differ.
ARM_CXX ?= aarch64-linux-gnu-g++
ARM_CC  ?= aarch64-linux-gnu-gcc
cross: lidar_app_arm64
lidar_app_arm64: main.cpp $(HDRS) ../golden/lidar_model.c
	$(ARM_CC) $(CFLAGS) -c -o model_arm64.o ../golden/lidar_model.c
	$(ARM_CXX) $(CXXFLAGS) -static -o $@ main.cpp model_arm64.o
	@file $@

# Proof build: no model.o, so the binary has no CRC, parser or XYZ code. The link fails if any is used.
hwonly: lidar_hw_only
lidar_hw_only: hw_only.cpp $(HDRS)
	$(ARM_CXX) $(CXXFLAGS) -static -o $@ hw_only.cpp
	@echo "model functions in the binary (must be none):"; aarch64-linux-gnu-nm $@ | grep -E " lm_" || echo "  none"

clean:
	rm -f lidar_app lidar_app_mock lidar_app_arm64 lidar_hw_only model.o model_arm64.o test_pack.bin test_points.bin
.PHONY: all mock test clean cross hwonly
