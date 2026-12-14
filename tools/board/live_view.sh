#!/bin/bash
# live_view.sh -- one screen, refreshed every second, while power_sweep.sh runs on the KR260.
#   ssh -t kr260 'sudo ~/lidar/live_view.sh'        (Ctrl-C ends the view only, never the sweep)
# Shows: board power (INA260, now + 10 s graph), CPU clock and governor, cores online, CPU load,
# temperatures, PS blocks on/off, lidar_app running, lidar FPGA counters, last sweep lines.
CF=/sys/devices/system/cpu/cpufreq/policy0
PWR=""; for h in /sys/class/hwmon/hwmon*; do [[ "$(cat $h/name)" == ina2* ]] && [ -f $h/power1_input ] && PWR=$h/power1_input; done
HIST=()
prev=($(head -1 /proc/stat))
trap 'tput cnorm; echo; exit 0' INT TERM
tput civis
while true; do
  mw=$(( $(cat $PWR 2>/dev/null || echo 0) / 1000 ))
  HIST+=($mw); [ ${#HIST[@]} -gt 30 ] && HIST=("${HIST[@]:1}")
  cur=($(head -1 /proc/stat)); idle=$(( cur[4]-prev[4] )); tot=0
  for i in 1 2 3 4 5 6 7 8; do tot=$(( tot + cur[i]-prev[i] )); done; prev=("${cur[@]}")
  load=$(( tot>0 ? 100*(tot-idle)/tot : 0 ))
  online=$(cat /sys/devices/system/cpu/online)
  temp=""; for h in /sys/class/hwmon/hwmon*; do n=$(cat $h/name); [ -f $h/temp1_input ] && temp="$temp $n $(( $(cat $h/temp1_input)/1000 ))C"; done
  dev() { [ -e /sys/bus/platform/devices/$1/driver ] && echo ON || echo off; }
  sweep=$(ls -dt /home/*/lidar/power_sweep_* 2>/dev/null | head -1)
  pid=$(pgrep -x lidar_app_arm64 | head -1)          # exact name: do not match this script's own commands
  app=""; [ -n "$pid" ] && app=$(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null | sed 's/^[^ ]* //')
  clear
  printf "KR260 live   %s   (Ctrl-C ends this view only)\n" "$(date +%T)"
  printf "==========================================================================\n"
  printf "BOARD POWER   %5d mW   " $mw
  mn=$(printf "%s\n" "${HIST[@]}" | sort -n | head -1); mx=$(printf "%s\n" "${HIST[@]}" | sort -n | tail -1)
  printf "(last 30 s: min %d, max %d)\n" $mn $mx
  bars=" ▁▂▃▄▅▆▇█"; line=""; span=$(( mx-mn>0 ? mx-mn : 1 ))
  for v in "${HIST[@]}"; do line="$line${bars:$(( (v-mn)*8/span )):1}"; done
  printf "              %s\n" "$line"
  printf "CPU           %4d MHz   governor %-11s cores online %-5s load %3d %%\n" \
         $(( $(cat $CF/cpuinfo_cur_freq)/1000 )) $(cat $CF/scaling_governor) $online $load
  printf "TEMP         %s\n" "$temp"
  printf "PS BLOCKS     DP %-4s GPU %-4s USB0 %-4s(SD card, always on)  USB1 %-4s\n" \
         $(dev fd4a0000.display) $(dev fd4b0000.gpu) $(dev fe200000.usb) $(dev fe300000.usb)
  printf "LIDAR APP     %s\n" "${app:-not running}"
  printf "==========================================================================\n"
  if [ -n "$sweep" ]; then
    echo "SWEEP  $sweep"
    grep -h "^>>\|^==\|^####" /home/*/lidar/sweep.out 2>/dev/null | tail -16
    last=$(ls -t $sweep/*.log 2>/dev/null | head -1)
    [ -n "$last" ] && { echo "--- last run: $(basename $last)"; grep -E "throughput|RESULT|mismatches" $last | tail -3; }
  else echo "no sweep folder yet"; fi
  sleep 1
done
