#!/bin/bash
# power_sweep.sh -- KR260: lower the PS (ARM) clock, switch off unused PS blocks, and measure
# board power while the lidar pipeline processes real packets at the sensor rate.
#
# Run ON THE BOARD, as root, with the lidar bitstream loaded (xmutil loadapp lidar):
#     cd ~/lidar && sudo ./power_sweep.sh                     # full sweep
#     sudo ./power_sweep.sh --discover                        # only print clocks, sensors, devices
#     sudo ./power_sweep.sh --quick                           # 2 CPU clocks only (test the script)
#     sudo ./power_sweep.sh --grid                            # every CPU clock x 4,3,2,1 cores, no device steps
# Options: --app PATH (./lidar_app_arm64)  --pack FILE (lidar_pack.bin)  --secs N (power window, 15)
#
# For each configuration:
#   1. max run   : app, no pacing        -> max packets/s, and every record checked against the C model
#   2. real time : app --period 156250   -> 640 packets/s (OS-1-128 1024x10: 10 Hz x 64 packets),
#                  repeated for --secs seconds while the board power sensor is sampled 5 times a second
#   3. idle      : no app, --secs seconds of power samples
# A configuration PASSES if both runs say RESULT: PASS (0 record and 0 count mismatches vs the C model)
# and the real-time run keeps up: wall-clock rate (packets / total time, C-model check included) >= 630/s.
# packets per joule = real-time rate reached / real-time power (board power, W).  Higher is better.
#
# Safety: everything is undone at the end (and on Ctrl-C): cores online, governor and clock limits,
# drivers rebound. A device is NOT switched off when the root file system, or a network interface,
# sits behind it (KR260: the micro-SD card may be on USB; SSH runs on Ethernet).
# Output: power_sweep_<date>/results.csv + summary.txt + one log per run. Copy the folder back to the PC.
set -u
APP=./lidar_app_arm64; PACK=lidar_pack.bin; SECS=15; MODE=full
EXTRA=""               # extra app options, e.g. --precompute (C model before the timed loop)
NAME=""                # folder suffix
TARGET=640; PERIOD=156250   # real-time load: 100 MHz PL clock / 640 packets/s
RATES="640 1280 2560 5120"; CPUK=""; CORESN=""; GOVS="ondemand schedutil conservative powersave"
while [ $# -gt 0 ]; do
  case "$1" in
    --app) APP=$2; shift;; --pack) PACK=$2; shift;; --secs) SECS=$2; shift;;
    --discover) MODE=discover;; --quick) MODE=quick;; --grid) MODE=grid;;
    --rates) MODE=rates;; --govs) MODE=govs;; --cg) MODE=cg;;
    --rate-list) RATES=$2; shift;; --cpu) CPUK=$2; shift;; --cores) CORESN=$2; shift;;
    --extra) EXTRA=$2; shift;; --name) NAME=_$2; shift;;
    *) echo "unknown option $1"; exit 2;;
  esac; shift
done
[ "$(id -u)" = 0 ] || { echo "run as root: sudo $0 $*"; exit 1; }
CF=/sys/devices/system/cpu/cpufreq/policy0
NCPU=$(ls -d /sys/devices/system/cpu/cpu[0-9]* | wc -l)

# ---------- power sensor: the INA260 on the SOM input (hwmon), else platformstats ----------
PWR=""
for h in /sys/class/hwmon/hwmon*; do
  n=$(cat $h/name 2>/dev/null)
  if [ -f $h/power1_input ] && [[ "$n" == ina2* ]]; then PWR=$h/power1_input; PWRNAME="$n ($h)"; break; fi
done
read_mw() {   # one sample in mW
  if [ -n "$PWR" ]; then echo $(( $(cat $PWR) / 1000 ))
  else platformstats -p 2>/dev/null | awk '/SOM total power|Total power/ {for(i=1;i<=NF;i++) if($i ~ /^[0-9.]+$/){printf "%d\n",$i; exit}}'; fi
}
sample_mw() { # $1 seconds -> average mW
  local end=$(( $(date +%s%N) + $1*1000000000 )) s=0 k=0 v
  while [ $(date +%s%N) -lt $end ]; do v=$(read_mw); [ -n "$v" ] && { s=$((s+v)); k=$((k+1)); }; sleep 0.2; done
  [ $k -gt 0 ] && echo $((s/k)) || echo 0
}

# ---------- devices that may be switched off ----------
ROOTDEV=$(readlink -f /sys/class/block/$(basename "$(findmnt -no SOURCE /)") 2>/dev/null)
NETDEVS=$(for n in /sys/class/net/*; do [ -e $n/device ] && readlink -f $n/device; done)
# name | platform device pattern
CANDIDATES="DP:display GPU:gpu USB0:fe200000.usb USB1:fe300000.usb"
declare -A DEV DRV
for c in $CANDIDATES; do
  name=${c%%:*}; pat=${c#*:}
  d=$(ls -d /sys/bus/platform/devices/*$pat* 2>/dev/null | head -1); [ -n "$d" ] || continue
  d=$(readlink -f $d); [ -e $d/driver ] || continue
  if [[ -n "$ROOTDEV" && "$ROOTDEV" == "$d"* ]]; then echo "keep $name: the root file system is on it"; continue; fi
  busy=0; for nd in $NETDEVS; do [[ "$nd" == "$d"* ]] && busy=1; done
  [ $busy = 1 ] && { echo "keep $name: a network interface is on it"; continue; }
  DEV[$name]=$d; DRV[$name]=$(readlink -f $d/driver)
done

discover() {
  echo "kernel $(uname -r), $NCPU CPUs"
  echo "CPU clocks (kHz): $(cat $CF/scaling_available_frequencies 2>/dev/null)"
  echo "governor: $(cat $CF/scaling_governor)  available: $(cat $CF/scaling_available_governors)"
  echo "power sensor: ${PWRNAME:-none, using platformstats -p}  now $(read_mw) mW"
  echo "root fs: $(findmnt -no SOURCE /) -> $ROOTDEV"
  echo "network devices:"; for n in $NETDEVS; do echo "  $n"; done
  echo "devices that can be switched off:"; for k in "${!DEV[@]}"; do echo "  $k ${DEV[$k]} (driver $(basename ${DRV[$k]}))"; done
  echo "lidar: app $APP $( [ -x $APP ] && echo OK || echo MISSING ), pack $PACK $( [ -f $PACK ] && echo OK || echo MISSING )"
}
discover
[ $MODE = discover ] && exit 0
[ -x $APP ] && [ -f $PACK ] || { echo "app or pack missing"; exit 1; }

# ---------- save state, restore on exit ----------
GOV0=$(cat $CF/scaling_governor); MIN0=$(cat $CF/scaling_min_freq); MAX0=$(cat $CF/scaling_max_freq)
SET0=$(cat $CF/scaling_setspeed 2>/dev/null)   # Kria Ubuntu default: userspace governor, setspeed 1333 MHz
OFFDEV=""
mark() { echo "power_sweep: $*" > /dev/kmsg; echo "   [$*]"; }   # also in the kernel log / serial console
restore() {
  mark "restoring: cores, clocks, devices"
  for c in $(seq 1 $((NCPU-1))); do echo 1 > /sys/devices/system/cpu/cpu$c/online 2>/dev/null; done
  echo $MIN0 > $CF/scaling_min_freq; echo $MAX0 > $CF/scaling_max_freq; echo $GOV0 > $CF/scaling_governor
  [ "$GOV0" = userspace ] && [ -n "$SET0" ] && echo $SET0 > $CF/scaling_setspeed
  for k in $OFFDEV; do
    # Mali GPU: re-bind = kernel Oops in mali_probe (seen 2026-12-13) and later a soft lockup. Leave it off; a reboot restores it.
    [ $k = GPU ] && { mark "GPU stays off until the next reboot (re-bind crashes the mali driver)"; continue; }
    echo $(basename ${DEV[$k]}) > ${DRV[$k]}/bind 2>/dev/null && echo "  $k back on"; done
  OFFDEV=""
  mark "restored: cpufreq says $(( $(cat $CF/cpuinfo_cur_freq)/1000 )) MHz, measured $(real_mhz) MHz, cores $(cat /sys/devices/system/cpu/online)"
}
trap 'restore; exit 1' INT TERM HUP
real_mhz() { [ -x ./cpumhz ] && ./cpumhz || echo $(( $(cat $CF/cpuinfo_cur_freq)/1000 )); }
# nominal real clock from cpuinfo_cur_freq (the clock driver: correct at every step, 2026-12-13);
# cpumhz is the cross-check in the kernel log (it reads low when it shares one core with other work)
real_nom() { local r=$(( $(cat $CF/cpuinfo_cur_freq)/1000 )); for n in 1333 666 444 333 266 222; do
  awk -v r=$r -v n=$n 'BEGIN{exit !(r>0.93*n && r<1.07*n)}' && { echo $n; return; }; done; echo $r; }
# KNOWN on this Kria image (6.8.0-1015-xilinx, measured 2026-12-13): after the FIRST real clock change the
# ACPU divider is one step too high (ask 666 -> real 444, ask 1333 -> real 666); 1333 needs a reboot.
# So every row is labelled with the MEASURED clock (cpumhz), and the grid asks 1333,666,1333,444,333
# to reach the real clocks 1333,444,666,333,266 in one boot.
set_cpu() {   # $1 kHz, $2 cores online. Same method as the image's own default (userspace + setspeed),
              # one change at a time, then 5 s to settle; each change is marked in the kernel log.
  echo userspace > $CF/scaling_governor
  mark "CPU clock -> $(( $1/1000 )) MHz"
  echo $1 > $CF/scaling_setspeed; sleep 5
  for c in $(seq 1 $((NCPU-1))); do
    want=$([ $c -lt $2 ] && echo 1 || echo 0)
    [ "$(cat /sys/devices/system/cpu/cpu$c/online)" = $want ] && continue
    mark "cpu$c online -> $want"; echo $want > /sys/devices/system/cpu/cpu$c/online; sleep 2
  done
  mark "now: cpufreq says $(( $(cat $CF/cpuinfo_cur_freq)/1000 )) MHz, measured $(real_mhz) MHz, cores $(cat /sys/devices/system/cpu/online)"
}
dev_off() { for k in "$@"; do [ -n "${DEV[$k]:-}" ] || continue
  mark "switch off $k"; echo $(basename ${DEV[$k]}) > ${DRV[$k]}/unbind && OFFDEV="$OFFDEV $k"; sleep 3; done; }

OUT=power_sweep_$(date +%Y%m%d_%H%M%S)$NAME; mkdir -p $OUT
CSV=$OUT/results.csv
echo "config,cpu_mhz,cores,off,max_hw_pkt_s,max_wall_pkt_s,max_result,rt_wall_pkt_s,rt_result,rec_mismatch,idle_w,rt_w,pkt_per_j,pass,check,target_pkt_s,governor" > $CSV
CHECK=$([[ "$EXTRA" == *--precompute* ]] && echo precomputed || echo inline)

wall_rate() { # packets sent / total wall time (includes the C-model check on the ARM)
  awk '/^packets sent/ {n=$3} /throughput/ {for(i=1;i<=NF;i++) if($i=="total") {t=$(i+1)}} END{ if(t>0) printf "%.1f", n/t; else print 0 }' "$1"; }
measure() {   # $1 config name
  local tag=$1 cores=$(grep -c ^processor /proc/cpuinfo) f v m
  local mhz=$(real_nom)          # measured, not the cpufreq readback (it is wrong after a change, see real_nom)
  local off=$(echo $OFFDEV | tr ' ' '+'); [ -n "$off" ] || off=none
  sleep 2
  local idle=$(sample_mw $SECS)
  $APP --pack $PACK --period 0 $EXTRA > $OUT/${tag}_max.log 2>&1
  local maxr=$(grep -o "RESULT: [A-Z]*" $OUT/${tag}_max.log | cut -d' ' -f2); maxr=${maxr:-NONE}
  local maxp=$(grep -o "throughput[^:]*: [0-9.]*" $OUT/${tag}_max.log | grep -o "[0-9.]*$")
  local maxw=$(wall_rate $OUT/${tag}_max.log)
  local mism=$(grep -o "record mismatches [0-9]*" $OUT/${tag}_max.log | grep -o "[0-9]*$")
  # real time: repeat paced runs in the background while sampling power
  ( end=$(( $(date +%s) + SECS + 2 )); i=0
    while [ $(date +%s) -lt $end ]; do $APP --pack $PACK --period $PERIOD $EXTRA > $OUT/${tag}_rt_$i.log 2>&1; i=$((i+1)); done ) &
  local bg=$!; sleep 1
  local rtw=$(sample_mw $SECS); wait $bg
  local rtr=PASS rtp=0 k=0
  for f in $OUT/${tag}_rt_*.log; do
    grep -q "RESULT: PASS" $f || rtr=FAIL
    v=$(wall_rate $f); [ "$v" != 0 ] && { rtp=$(awk -v a=$rtp -v b=$v 'BEGIN{print a+b}'); k=$((k+1)); }
    m=$(grep -o "record mismatches [0-9]*" $f | grep -o "[0-9]*$"); mism=$(( ${mism:-0} + ${m:-0} ))
  done
  [ $k -gt 0 ] && rtp=$(awk -v a=$rtp -v k=$k 'BEGIN{printf "%.1f", a/k}')
  local pass=yes
  [ "$maxr" = PASS ] && [ "$rtr" = PASS ] && awk -v p=$rtp -v t=$TARGET 'BEGIN{exit !(p>=0.985*t)}' || pass=no
  local idlew=$(awk -v m=$idle 'BEGIN{printf "%.3f", m/1000}') rtw_w=$(awk -v m=$rtw 'BEGIN{printf "%.3f", m/1000}')
  local ppj=$(awk -v w=$rtw -v r=$rtp 'BEGIN{ if (w>0) printf "%.0f", r/(w/1000); else print 0 }')   # rate reached / W
  echo "$tag,$mhz,$cores,$off,${maxp:-0},$maxw,$maxr,$rtp,$rtr,${mism:-0},$idlew,$rtw_w,$ppj,$pass,$CHECK,$TARGET,$(cat $CF/scaling_governor)" >> $CSV
  printf ">> %-12s CPU %4s MHz, %s cores, off: %-12s | max %6s pkt/s | real time %6s/%s pkt/s | idle %s W, real time %s W | %s pkt/J | mismatches %s | %s\n" \
    $tag $mhz $cores $off $maxw $rtp $TARGET $idlew $rtw_w $ppj ${mism:-0} $([ $pass = yes ] && echo PASS || echo FAIL)
}

FREQS=$(cat $CF/scaling_available_frequencies | tr ' ' '\n' | grep . | sort -rn)
[ $MODE = quick ] && FREQS=$(echo "$FREQS" | sed -n '1p;$p')
MAXF=$(echo "$FREQS" | head -1)

echo "app options: ${EXTRA:-none} (check: $CHECK)"
set_gov() { mark "governor -> $1"; echo $MIN0 > $CF/scaling_min_freq; echo $MAX0 > $CF/scaling_max_freq; echo $1 > $CF/scaling_governor; sleep 5; }
if [ $MODE = rates ]; then
  set_cpu ${CPUK:-$MAXF} ${CORESN:-$NCPU}
  echo; echo "== packet-rate sweep at $(( ${CPUK:-$MAXF}/1000 )) MHz, ${CORESN:-$NCPU} cores: $RATES packets/s"
  for r in $RATES; do TARGET=$r; PERIOD=$(( 100000000 / r )); measure rate$r; done
  TARGET=640; PERIOD=156250
elif [ $MODE = govs ]; then
  echo; echo "== Linux governors (they choose the clock themselves), all cores"
  for c in $(seq 1 $((NCPU-1))); do echo 1 > /sys/devices/system/cpu/cpu$c/online; done
  for g in $GOVS; do grep -qw $g $CF/scaling_available_governors || continue; set_gov $g; measure gov_$g; done
elif [ $MODE = cg ]; then
  echo; echo "== lidar core clock gate (LOW_POWER bit 2): idle with the core clock on, then off"
  $APP --pack $PACK $EXTRA > $OUT/cg_run.log 2>&1
  grep -E "RESULT" $OUT/cg_run.log
  sleep 3; on=$(sample_mw $SECS)
  ( $APP --pack $PACK $EXTRA --sleep $(( SECS + 10 )) > $OUT/cg_sleep.log 2>&1 ) &
  bg=$!; sleep 5; off=$(sample_mw $SECS); wait $bg
  grep -E "clock|STATUS|RESULT" $OUT/cg_sleep.log | tail -4
  printf ">> clock_gate   core clock ON idle %s mW | core clock OFF %s mW | saving %s mW\n" $on $off $(( on - off ))
  echo "cg_on,$(( $(cat $CF/cpuinfo_cur_freq)/1000 )),$NCPU,none,0,0,-,0,-,0,$(awk -v m=$on 'BEGIN{printf "%.3f",m/1000}'),0,0,-,$CHECK,0,$(cat $CF/scaling_governor)" >> $CSV
  echo "cg_off,$(( $(cat $CF/cpuinfo_cur_freq)/1000 )),$NCPU,none,0,0,-,0,-,0,$(awk -v m=$off 'BEGIN{printf "%.3f",m/1000}'),0,0,-,$CHECK,0,$(cat $CF/scaling_governor)" >> $CSV
elif [ $MODE = grid ]; then
  echo; echo "== step 1: baseline (governor $GOV0, all cores)"; measure baseline
  echo; echo "== step 2: grid, real CPU clocks 1333/444/666/333/266 MHz x cores $NCPU..1 (row = measured clock)"
  # CORESLIST: default all cores only. Core hotplug at a lowered clock caused a soft lockup (2026-12-13,
  # cpu3 online -> 0 at real 444 MHz); set CORESLIST="4 3 2 1" to sweep cores anyway.
  for f in 1333333 666666 1333333 444444 333333; do for n in ${CORESLIST:-$NCPU}; do
    set_cpu $f $n; R=$(real_nom); measure cpu${R}_c$n; done; done
else
  echo; echo "== step 1: baseline (governor $GOV0, all cores, all devices on)"; measure baseline
  echo; echo "== step 2: CPU clock sweep, $NCPU cores"
  for f in $FREQS; do set_cpu $f $NCPU; measure cpu$((f/1000))_c$NCPU; done
  # lowest clock that passed
  BEST=$(awk -F, 'NR>1 && $1 ~ /^cpu/ && $14=="yes" {print $2}' $CSV | sort -n | head -1)
  [ -n "$BEST" ] || { echo "no clock passed: stop"; restore; exit 1; }
  BESTK=$(echo "$FREQS" | awk -v m=$BEST '{ if (int($1/1000)==m) print $1 }' | head -1)
  echo; echo "== step 3: lowest passing clock ${BEST} MHz, 1 core"
  set_cpu $BESTK 1; measure cpu${BEST}_c1
  CORES=1; awk -F, -v t=cpu${BEST}_c1 '$1==t && $14!="yes"{exit 1}' $CSV || { CORES=$NCPU; set_cpu $BESTK $NCPU; echo "1 core fails: keep $NCPU"; }
  echo; echo "== step 4: switch off unused PS blocks, one by one (kept off when it passes)"
  for k in DP GPU USB0 USB1; do
    [ -n "${DEV[$k]:-}" ] || { echo "skip $k (not present or needed)"; continue; }
    dev_off $k; measure off_$k
  done
fi
restore; trap - INT TERM HUP

echo; echo "== summary ($OUT/summary.txt)"
{ echo "power sensor: ${PWRNAME:-platformstats}; mode $MODE; app options ${EXTRA:-none}; pack $PACK"
  printf "%-14s %7s %5s %-12s %10s %10s %7s %9s %7s %7s %6s %5s %-12s\n" config CPU_MHz cores off max_hw/s max_wall/s target rt_wall/s idle_W rt_W pkt/J pass governor
  awk -F, 'NR>1 {printf "%-14s %7s %5s %-12s %10s %10s %7s %9s %7s %7s %6s %5s %-12s\n",$1,$2,$3,$4,$5,$6,$16,$8,$11,$12,$13,$14,$17}' $CSV
  echo "C-model check: sum of record mismatches over all runs = $(awk -F, 'NR>1{s+=$10} END{print s}' $CSV)"
} | tee $OUT/summary.txt
echo "copy back: scp -r kr260:~/lidar/$OUT ~/lidar-fpga/docs/optimization/ps_power/"
