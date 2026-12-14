#!/bin/bash
# Vivado power with SAIF activity (real Urban Drive, full load), one run per LOW_POWER version.
cd "$(dirname "$0")/.."
export PATH=${XILINX_VIVADO:-$HOME/Xilinx/2025.2/Vivado}/bin:$PATH
for set in "0:lp0,lp0_popt" "3:lp3" "7:lp7,lp7_popt"; do
  lp=${set%%:*}; rows=${set#*:}
  systemd-run --user --scope -q -p MemoryHigh=12G -p MemoryMax=14G \
    vivado -mode batch -nojournal -source power_compare.tcl -log saif/vivado_lp$lp.log \
    -tclargs ONLY=$rows SAIF=$PWD/saif/core_lp$lp.saif SAIF_STRIP=tb_top > /dev/null 2>&1
  mkdir -p results/power_saif/lp$lp
  cp results/power_compare/summary.csv results/power_compare/summary.txt results/power_saif/lp$lp/
  for r in ${rows//,/ }; do cp -r results/power_compare/$r results/power_saif/; done
  echo "lp$lp done $(date +%T)"
done
echo ALL DONE
