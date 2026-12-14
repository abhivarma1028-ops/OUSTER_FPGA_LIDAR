# cocotb + Verilator simulation of lidar_axi_top (AXI-Lite registers, replay
# pacing, DMA packer) against the C reference model.
SIM ?= verilator
TOPLEVEL_LANG = verilog
VERILOG_SOURCES = $(addprefix $(PWD)/../rtl/, crc64_w32.sv lidar_pkt_parser.sv lidar_seq_mon.sv \
    lidar_link_wd.sv xyz_engine.sv dsp_mac_27x24.sv axis_skid.sv lidar_core.sv lidar_csr.sv lidar_in_ctrl.sv pt_axis_pack.sv zone_monitor.sv lidar_clk_gate.sv lidar_axi_top.sv)
TOPLEVEL = lidar_axi_top
COCOTB_TEST_MODULES = test_lidar_axi
EXTRA_ARGS += -Wno-fatal -O3
# PIPE_DSP=1: DSP-friendly XYZ pipeline (make PIPE_DSP=1)
PIPE_DSP ?= 0
EXTRA_ARGS += -GPIPE_DSP=$(PIPE_DSP)
# OUT_SLICE=1: register slice on the output stream (make OUT_SLICE=1)
OUT_SLICE ?= 0
EXTRA_ARGS += -GOUT_SLICE=$(OUT_SLICE)
# LOW_POWER: bit 0 data gating, bit 1 table read enable, bit 2 core clock gate (make LOW_POWER=7)
LOW_POWER ?= 0
EXTRA_ARGS += -GLOW_POWER=$(LOW_POWER)
export LOW_POWER
# PIPE_DSP=2 instantiates DSP48E2. Verilator cannot run Xilinx's DSP model (it tests inputs for 'z').
# That variant is verified in QuestaSim with the real model: make -C ../uvm regress PIPE_DSP=2
ifeq ($(PIPE_DSP),2)
$(error PIPE_DSP=2 needs the Xilinx DSP48E2 model: run it in QuestaSim (uvm/, tb/, sim_dsp/), not in Verilator)
endif
ifeq ($(WAVES),1)
EXTRA_ARGS += --trace-fst --trace-structs
endif
export PYTHONPATH := $(PWD)/../tools:$(PYTHONPATH)

include $(shell cocotb-config --makefiles)/Makefile.sim
