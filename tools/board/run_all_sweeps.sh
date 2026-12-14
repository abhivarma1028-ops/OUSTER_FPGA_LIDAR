#!/bin/bash
# run_all_sweeps.sh -- the PS power grids, right after a reboot (the real 1333 MHz exists only before the
# first clock change, see power_sweep.sh real_nom). ON THE BOARD, as root, about 30 min:
#     cd ~/lidar && sudo nohup ./run_all_sweeps.sh > sweep.out 2>&1 < /dev/null &
#     watch: ssh -t kr260 'sudo ~/lidar/live_view.sh'
# 1 grid: real CPU clock x cores, C model inline (the check runs on the ARM during the timed loop)
# then the board must be rebooted for the second grid to start at a real 1333 MHz again:
# 2 grid: same, C model precomputed (product-like CPU load, every record still checked)  -> run_all_sweeps.sh 2
cd "$(dirname "$0")"
S=./power_sweep.sh
case "${1:-1}" in
  1) echo "######## grid 1/2, C model inline";  $S --grid --name grid_inline ;;
  2) echo "######## grid 2/2, C model before";  $S --grid --name grid_pre --extra --precompute ;;
  3) echo "######## clocks only, 4 cores, C model before"; $S --grid --name clocks_pre --extra --precompute ;;
esac
echo "######## ALL DONE"
