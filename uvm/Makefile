# UVM regression in QuestaSim. C reference model through DPI-C.
TOOLS = ../tools
DATA  = ../data
RTL   = ../rtl/crc64_w32.sv ../rtl/lidar_pkt_parser.sv ../rtl/lidar_seq_mon.sv ../rtl/lidar_link_wd.sv \
        ../rtl/xyz_engine.sv ../rtl/dsp_mac_27x24.sv ../rtl/axis_skid.sv ../rtl/lidar_core.sv
# Xilinx simulation models, for PIPE_DSP=2 (hand-placed DSP48E2). glbl is a second top.
XSRC  = $(HOME)/Xilinx/2025.2/data/verilog/src
TB    = tb/lidar_ifs.sv tb/lidar_sva.sv lidar_uvm_pkg.sv tb/tb_top.sv
SEED ?= 1
# PIPE_DSP=1: DSP-friendly XYZ pipeline in the DUT
PIPE_DSP ?= 0
# OUT_SLICE=1: register slice on the output stream
OUT_SLICE ?= 0
# LOW_POWER=3: data gating + table read enable in the XYZ engine (bit 2, the clock gate, is in lidar_axi_top)
LOW_POWER ?= 0
URBAN = $(DATA)/urban_drive/OS-1-128_v3.0.1_1024x10_20230216_142857

# Regression list. One entry = test:vectors:seed[:plusargs, comma separated]
RUNS = real_data_test:urban:1 backpressure_test:urban:1 error_test:urban:1 \
       real_data_test:crc:1 backpressure_test:crc:1 error_test:crc:1 error_test:crc:2 \
       real_data_test:single:1 error_test:single:1 \
       random_test:crc:1 random_test:crc:2 random_test:crc:3 \
       random_test:single:1 random_test:single:2 random_test:urban:1 random_test:urban:2 \
       random_2048_test:urban:1 random_2048_test:crc:1 random_512_test:single:1 random_512_test:urban:1 \
       corner_test:urban:1 corner_test:crc:1 corner_test:single:1 \
       reset_test:crc:1 reset_test:crc:2 reset_test:urban:1 reset_test:single:1 \
       burst_test:crc:1 burst_test:urban:1 burst_test:single:1 \
       stress_test:crc:1 stress_test:single:1 stress_test:urban:1 \
       slow_sink_test:crc:1 slow_sink_test:urban:1 \
       all_bad_test:crc:1 all_bad_test:single:1 all_bad_test:urban:1 \
       transition_test:crc:1 transition_test:single:1 transition_test:urban:1 \
       random_test:crc:4:+PPC=1,+CPP=1 random_test:urban:4:+PPC=1,+CPP=1 random_test:single:4:+PPC=1,+CPP=3 \
       random_test:urban:5:+PPC=32,+CPP=8 random_test:single:5:+PPC=64,+CPP=40 \
       random_test:urban:6:+PPC=256,+CPP=2,+NPKT=10 random_test:crc:6:+PPC=256,+CPP=63,+NPKT=10 \
       random_test:single:6:+PPC=200,+CPP=1 random_test:crc:7:+PPC=128,+CPP=16,+READY=10,+GAP=60,+NPKT=8 \
       random_test:urban:7:+PPC=16,+CPP=4,+READY=100,+GAP=45,+NPKT=40 \
       random_test:crc:8:+READY=100,+GAP=20 random_test:crc:9:+READY=40,+GAP=0 random_test:crc:10:+READY=8,+GAP=20,+NPKT=8 \
       loss_test:crc:1:+PPC=4,+CPP=16 loss_test:crc:2:+PPC=4,+CPP=16 loss_test:urban:1:+PPC=2,+CPP=16 \
       loss_test:single:1:+PPC=2,+CPP=16,+COLSHIFT=2 loss_test:urban:2:+PPC=2,+CPP=32,+COLSHIFT=0,+NPKT=900 \
       loss_test:single:2:+PPC=3,+CPP=8,+COLSHIFT=0,+NPKT=2500 loss_test:crc:3:+PPC=128,+CPP=16,+NPKT=150 \
       clean_stream_test:crc:1:+PPC=4,+CPP=16 clean_stream_test:urban:1:+PPC=4,+CPP=16 \
       fault_test:urban:1 fault_test:crc:1:+NFAULT=2 fault_test:single:1:+NFAULT=5 fault_test:urban:2:+NFAULT=3 \
       fault_test:crc:2:+NFAULT=1 fault_test:single:2:+NFAULT=2 \
       watchdog_test:crc:1 watchdog_test:urban:1:+PPC=8,+CPP=4 watchdog_test:single:1:+PPC=8,+CPP=4 \
       random_test:crc:11:+READY=80,+GAP=0 random_test:crc:12:+READY=85,+GAP=50

all: regress

vec:
	python3 $(TOOLS)/make_vectors.py vec/urban  $(URBAN)-000.pcap $(URBAN).json 4 200 0
	python3 $(TOOLS)/make_vectors.py vec/crc    $(DATA)/sdk_tests/crc_test.pcap $(DATA)/sdk_tests/crc_test.json 16 0 1
	python3 $(TOOLS)/make_vectors.py vec/single $(DATA)/sdk_tests/shot_limiting_test.pcap $(DATA)/sdk_tests/shot_limiting_test.json 1 0 1 0

compile:
	$(MAKE) -C ../golden
	test -d work || vlib work
	vlog -quiet $(XSRC)/unisims/DSP48E2.v $(XSRC)/glbl.v
	vlog -sv -quiet +cover=bcesf $(RTL)
	vlog -sv -quiet $(TB)

# one run: make run TEST=error_test VEC=crc SEED=3 [PLUS="+PPC=32 +CPP=8"] [TAG=x]
TAG ?= 0
run:
	@mkdir -p log cov
	@vsim -c -quiet -coverage -gPIPE_DSP=$(PIPE_DSP) -gOUT_SLICE=$(OUT_SLICE) -gLOW_POWER=$(LOW_POWER) -sv_lib ../golden/liblidar_dpi -sv_seed $(SEED) \
	  +UVM_TESTNAME=$(TEST) +VEC=vec/$(VEC) +UVM_NO_RELNOTES $(PLUS) tb_top glbl \
	  -do "coverage save -onexit cov/$(TEST)_$(VEC)_$(SEED)_$(TAG).ucdb; run -all; quit -f" \
	  > log/$(TEST)_$(VEC)_$(SEED)_$(TAG).log 2>&1
	@printf "%-18s %-7s seed %-2s %-40s " $(TEST) $(VEC) $(SEED) "$(PLUS)"; \
	 if grep -qE "Assertion error|^# \*\* (Error|Fatal)" log/$(TEST)_$(VEC)_$(SEED)_$(TAG).log; then echo "TEST FAILED (assertion or simulator error)"; \
	 else grep -oE "TEST PASSED|TEST FAILED" log/$(TEST)_$(VEC)_$(SEED)_$(TAG).log || echo "NO RESULT"; fi

regress: vec compile
	@rm -rf log cov; i=0; for r in $(RUNS); do i=$$((i+1)); \
	  t=$$(echo $$r | cut -d: -f1); v=$$(echo $$r | cut -d: -f2); s=$$(echo $$r | cut -d: -f3); \
	  p=$$(echo $$r | cut -s -d: -f4 | tr ',' ' '); \
	  $(MAKE) -s run TEST=$$t VEC=$$v SEED=$$s TAG=$$i PLUS="$$p" PIPE_DSP=$(PIPE_DSP) OUT_SLICE=$(OUT_SLICE) LOW_POWER=$(LOW_POWER); done
	@$(MAKE) -s report
	@$(MAKE) -s cov_html
	@if [ "$(GUI)" = "1" ]; then $(MAKE) -s cov_gui; fi

report:
	@vcover merge -quiet cov/merged.ucdb cov/*_*.ucdb > /dev/null
	@vcover report -summary cov/merged.ucdb > cov/summary.txt
	@vcover report -details -cvg cov/merged.ucdb > cov/functional.txt
	@echo "---- results ----"
	@echo "runs passed : `grep -L -E 'Assertion error|TEST FAILED|^# \*\* (Error|Fatal)' log/*.log | xargs grep -l 'TEST PASSED' | wc -l` of `ls log/*.log | wc -l`"
	@echo "UVM errors  : `grep -hE '^# UVM_(ERROR|FATAL) [^:]' log/*.log | wc -l`"
	@echo "SVA failures: `grep -h 'Assertion error' log/*.log | wc -l`"
	@grep -h "\[SB\]" log/*.log | grep -oE "[0-9]+ packets, [0-9]+ beats" | awk '{p+=$$1; b+=$$3} END {print "compared    : " p " packets, " b " beats"}'
	@echo "uncovered functional bins: `grep -c ZERO cov/functional.txt`"
	@grep -E "Assertions|Branches|Conditions|Covergroup Bins|Directives|Expressions|FSM|Statements|Total" cov/summary.txt

# Open QuestaSim on the merged coverage database: covergroups, coverpoints, crosses and all bins.
#   make cov_gui      after a regression
#   make regress GUI=1   run the regression, then open the viewer
# 'make regress' always writes the HTML report and opens it in the browser (OPEN=0: do not open).
cov_gui:
	@test -f cov/merged.ucdb || (echo "no cov/merged.ucdb: run 'make regress' first"; false)
	vsim -viewcov cov/merged.ucdb -do "view covergroups; view assertions; view cvg" &

# The same data as web pages: cov/html/index.html
cov_html:
	@test -f cov/merged.ucdb || (echo "no cov/merged.ucdb: run 'make regress' first"; false)
	@vcover report -html -details -output cov/html cov/merged.ucdb > cov/html.log 2>&1
	@echo "coverage report: $(CURDIR)/cov/html/index.html"
	@if [ "$(OPEN)" != "0" ]; then xdg-open cov/html/index.html > /dev/null 2>&1 & fi

clean:
	rm -rf work log cov vec transcript *.wlf
