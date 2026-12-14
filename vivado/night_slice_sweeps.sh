#!/bin/bash
# night_slice_sweeps.sh - overnight register-slice sweeps (OUT_SLICE=1), one Vivado at a time.
#   1. 250 MHz, no pblock + parser pblock      (~45 min)  compare with the earlier 250 MHz numbers
#   2. 250 MHz, the other 4 pblock layouts     (~1 h 30 min)
#   3. 300 MHz, no pblock + parser pblock      (~45 min)  find the next limit
# Run:  bash ~/lidar-fpga/vivado/night_slice_sweeps.sh
# Stop: systemctl --user stop lidar-night
# Log:  journalctl --user -u lidar-night
if [ "$1" != "--inside" ]; then
    # restart inside a memory-limited unit (keeps running if the terminal closes)
    exec systemd-run --user --unit=lidar-night -p MemoryHigh=12G -p MemoryMax=14G --collect \
         /bin/bash "$(readlink -f "$0")" --inside
fi
cd ~/lidar-fpga/vivado
V=~/Xilinx/2025.2/Vivado/bin/vivado
# do not start while another floorplan sweep still runs
while pgrep -f "lnx64.o/vivado -mode batch -source floorplan_sweep.tcl" > /dev/null; do sleep 60; done
echo "$(date) step 1: 250 MHz, none + pb4"
$V -mode batch -source floorplan_sweep.tcl -log slice_sweep.log -journal slice_sweep.jou \
   -tclargs PIPE_DSP=1 CLK_NS=4.0 OUT_SLICE=1 VARIANTS=none,pb4_parser_compact
echo "$(date) step 2: 250 MHz, 4 other pblock layouts"
$V -mode batch -source floorplan_sweep.tcl -log slice_q1_250.log -journal slice_q1_250.jou \
   -tclargs PIPE_DSP=1 CLK_NS=4.0 OUT_SLICE=1 VARIANTS=pb1_per_block,pb2_one_region,pb3_xyz_only,pb5_parser_xyz
echo "$(date) step 3: 300 MHz, none + pb4"
$V -mode batch -source floorplan_sweep.tcl -log slice_q2_300.log -journal slice_q2_300.jou \
   -tclargs PIPE_DSP=1 CLK_NS=3.333 OUT_SLICE=1 VARIANTS=none,pb4_parser_compact
echo "$(date) all done"
