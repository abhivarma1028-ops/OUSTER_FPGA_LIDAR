#!/bin/bash
# Make a Verilator-ready copy of Xilinx's DSP48E2 simulation model (only for PIPE_DSP=2).
# The copy is generated at build time; the vendor file is not changed and not stored in the project.
# One change: the model reads the global reset as glbl.GSR, a module that only exists as a second
# simulation top. Verilator has one top, so the copy ties the global reset to 0 instead.
# (Do NOT use +define+XIL_XECLIB: it also skips the model's initial block, and the multiplier
#  masks stay X. See sim_dsp/run.sh.)
set -e
SRC=$HOME/Xilinx/2025.2/data/verilog/src/unisims/DSP48E2.v
OUT=$(dirname "$0")/DSP48E2_verilator.v
sed 's/tri0 glblGSR = glbl.GSR;/wire glblGSR = 1'"'"'b0;  \/\/ generated copy: no glbl in Verilator/' "$SRC" > "$OUT"
grep -q "generated copy: no glbl" "$OUT"
echo "$OUT"
