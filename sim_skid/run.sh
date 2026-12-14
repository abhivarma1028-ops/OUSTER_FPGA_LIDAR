#!/bin/bash
# Unit test of rtl/axis_skid.sv (QuestaSim): ./run.sh
set -e; cd "$(dirname "$0")"
rm -rf work && vlib work > /dev/null
vlog -sv -quiet ../rtl/axis_skid.sv tb_axis_skid.sv
vsim -c -quiet tb_axis_skid -do "run -all; quit -f" | grep -E "full speed|sent=|RESULT"
