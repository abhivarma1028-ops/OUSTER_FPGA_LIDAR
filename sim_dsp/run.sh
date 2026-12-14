#!/bin/bash
# Unit test of rtl/dsp_mac_27x24.sv with the real Xilinx DSP48E2 simulation model (QuestaSim).
#   ./run.sh        batch run, prints RESULT
#   ./run.sh gui    opens the waveform window
set -e
cd "$(dirname "$0")"
X=$HOME/Xilinx/2025.2/data/verilog/src
rm -rf work && vlib work > /dev/null
# The normal way: the DSP model plus Xilinx's glbl module (global reset), simulated as a second top.
# Do NOT use +define+XIL_XECLIB: it skips the model's initial block, and the multiplier masks stay X.
vlog -quiet "$X/unisims/DSP48E2.v" "$X/glbl.v"
vlog -sv -quiet ../rtl/dsp_mac_27x24.sv tb_dsp_mac.sv
if [ "$1" = "gui" ]; then
  vsim -gui -voptargs=+acc tb_dsp_mac glbl -do "add wave -radix hex /tb_dsp_mac/* /tb_dsp_mac/dut/*; run 300ns; wave zoom full"
else
  vsim -c -quiet tb_dsp_mac glbl -do "run -all; quit -f" | grep -E "MISMATCH|checks=|RESULT"
fi
