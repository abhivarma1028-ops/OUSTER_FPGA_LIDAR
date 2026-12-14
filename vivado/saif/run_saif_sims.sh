#!/bin/bash
# SAIF at the board clock (100 MHz): full load (4 packets) and real traffic (1 frame = 64 packets at 640 pkt/s).
cd "$(dirname "$0")/../../uvm"
# one full frame (64 real Urban Drive packets); needs data/urban_drive (see data/README.md)
U=../data/urban_drive/OS-1-128_v3.0.1_1024x10_20230216_142857
[ -f vec/urban64/pkts.txt ] || python3 ../tools/make_vectors.py vec/urban64 $U-000.pcap $U.json 64 200 0
[ -d work ] || make compile
O=../vivado/saif/v100
run() { # name lp vec extra
  vsim -c -quiet -voptargs=+acc -onfinish stop -gHALF_NS=5.0 -gPIPE_DSP=1 -gOUT_SLICE=1 -gLOW_POWER=$2 \
    -sv_lib ../golden/liblidar_dpi -sv_seed 1 +UVM_TESTNAME=real_data_test +VEC=$3 +UVM_NO_RELNOTES $4 tb_top glbl \
    -do "power add -r -in -out -inout -internal /tb_top/dut/*; run -all; power report -all -bsaif $O/$1.saif; quit -f" > $O/$1.log 2>&1
  sed -i '0,/(INSTANCE dut/s//(INSTANCE u_core/' $O/$1.saif
  echo "$1: $(grep -oE 'TEST PASSED|TEST FAILED' $O/$1.log) | $(grep -oE '[0-9]+ packets, [0-9]+ beats match' $O/$1.log) | $(grep DURATION $O/$1.saif) | $(date +%T)"
}
for lp in 0 3 7; do run fl_lp$lp $lp vec/urban ""; done
for lp in 0 3 7; do run rt_lp$lp $lp vec/urban64 "+PKT_PERIOD=156250"; done
echo ALL DONE
