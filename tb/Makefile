# Directed SystemVerilog testbench for waveform study (QuestaSim).
#   make        batch run, prints RESULT and the assertion report
#   make gui    opens QuestaSim with the waveform layout (wave.do), runs to the end
RTL = ../rtl/crc64_w32.sv ../rtl/lidar_pkt_parser.sv ../rtl/lidar_seq_mon.sv ../rtl/lidar_link_wd.sv \
      ../rtl/xyz_engine.sv ../rtl/dsp_mac_27x24.sv ../rtl/axis_skid.sv ../rtl/lidar_core.sv
TB  = ../uvm/tb/lidar_sva.sv lidar_parser_sva.sv tb_lidar_core.sv
PIPE_DSP ?= 0
OUT_SLICE ?= 0
# LOW_POWER=3: data gating + table read enable in the XYZ engine (bit 2, the clock gate, is in lidar_axi_top)
LOW_POWER ?= 0
XSRC = $(HOME)/Xilinx/2025.2/data/verilog/src
VSIM = vsim -voptargs=+acc -assertdebug -coverage -msgmode both -gPIPE_DSP=$(PIPE_DSP) -gOUT_SLICE=$(OUT_SLICE) -gLOW_POWER=$(LOW_POWER) tb_lidar_core glbl

all: run

compile:
	test -d work || vlib work
	vlog -quiet $(XSRC)/unisims/DSP48E2.v $(XSRC)/glbl.v
	vlog -sv -quiet $(RTL) $(TB)

run: compile
	$(VSIM) -c -do "do wave.do; run -all; assertion report -r /; coverage report -detail -directive; quit -f" > run.log
	@grep -E "scenario|before reset|beats checked|after reset|reliability|TB errors|RESULT|\*\* Error" run.log
	@echo "assertions        : `grep -cE '/a_[a-z_]+' run.log`"
	@echo "assertion failures: `grep -c 'Assertion error' run.log`"
	@echo "full report in run.log"

gui: compile
	$(VSIM) -do "do wave.do; run -all; wave zoom full"

# Real QuestaSim screenshots of each scenario (opens the window, takes the pictures, closes it)
wave_shots: compile
	SHOT_PY=$(HOME)/cocotb-env/bin/python3 vsim -gui -voptargs=+acc -assertdebug -msgmode both tb_lidar_core -do wave_shots.do > wave_shots.log 2>&1

clean:
	rm -rf work transcript *.wlf run.log
