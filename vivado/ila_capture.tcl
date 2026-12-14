# \
echo ">>> ila_capture.tcl is a VIVADO Tcl script (batch): vivado -mode batch -source ila_capture.tcl -tclargs EX=1"; return 2>/dev/null || exit 1
# ila_capture.tcl -- run one ILA lesson exercise on the KR260 over JTAG, in batch.
# GUI: vivado -mode gui -source ila_capture.tcl -tclargs EX=3   (opens the waveform window)
# The board must already run the ILA bitstream (xmutil loadapp lidar_ila). The app is started over ssh
# after the ILA is armed. Output: vivado/results/ila/exN.csv + exN.vcd + exN.txt
#   EX=1 one packet in: trigger parser state == S_COL (1), position 300, app --packets 1
#   EX=2 back-pressure: trigger pt_tvalid==1 AND pt_tready==0, app --packets 64
#   EX=3 clock gate: trigger ce falling edge, position 2048, app --packets 1 --sleep 2
#   EX=4 storage qualification: capture only pt_tvalid && pt_tready, trigger pt_tvalid==1, --packets 64
set EX 1; foreach a $argv { regexp {^EX=(\d)$} $a -> EX }
set P ~/lidar-fpga
set LTX $P/FPGA_LIDAR/app/lidar_ila/lidar_ila.ltx
set OUT $P/vivado/results/ila; file mkdir $OUT
# JTAG can hang Linux on the MPSoC when a core is in deep idle: switch cpuidle off first (lasts until reboot)
catch { exec timeout 30 ssh kr260 {for f in /sys/devices/system/cpu/cpu*/cpuidle/state*/disable; do echo 1 | sudo tee $f >/dev/null; done} }
catch { open_hw_manager }
if {![llength [get_hw_servers -quiet]]} { connect_hw_server -url localhost:3121 }
if {[catch {current_hw_target}] || [get_property IS_OPENED [current_hw_target]] != 1} { open_hw_target }
set d [get_hw_devices xck26_0]
current_hw_device $d
set_property PROBES.FILE $LTX $d
set_property FULL_PROBES.FILE $LTX $d
refresh_hw_device $d
set ila [lindex [get_hw_ilas -of $d] 0]
puts "ILA: $ila depth [get_property CONTROL.DATA_DEPTH $ila]"
proc pr {pat} { set p [get_hw_probes -of [current_hw_ila] -filter "NAME =~ *$pat"]; if {[llength $p] != 1} { error "probe $pat -> $p" }; return $p }
current_hw_ila $ila
reset_hw_ila $ila
foreach p [get_hw_probes -of $ila] { set w [get_property WIDTH $p]; set_property TRIGGER_COMPARE_VALUE "eq${w}'b[string repeat X $w]" $p; set_property CAPTURE_COMPARE_VALUE "eq${w}'b[string repeat X $w]" $p }
set_property CONTROL.TRIGGER_CONDITION AND $ila
set_property CONTROL.CAPTURE_MODE ALWAYS $ila
set_property CONTROL.TRIGGER_POSITION 300 $ila
switch $EX {
  1 { set_property TRIGGER_COMPARE_VALUE eq3'h1 [pr {u_parser/state*}]; set CMD "--packets 1" }
  2 { set_property TRIGGER_COMPARE_VALUE eq1'b1 [pr {u_top/pt_tvalid}]
      set_property TRIGGER_COMPARE_VALUE eq1'b0 [pr {u_top/pt_tready}]; set CMD "--packets 64" }
  3 { set_property TRIGGER_COMPARE_VALUE eq1'bF [pr {u_cg/ce}]
      set_property CONTROL.TRIGGER_POSITION 2048 $ila; set CMD "--packets 1 --sleep 2" }
  4 { set_property CONTROL.CAPTURE_MODE BASIC $ila
      set_property CAPTURE_COMPARE_VALUE eq1'b1 [pr {u_top/pt_tvalid}]
      set_property CAPTURE_COMPARE_VALUE eq1'b1 [pr {u_top/pt_tready}]
      set_property TRIGGER_COMPARE_VALUE eq1'b1 [pr {u_top/pt_tvalid}]
      set_property CONTROL.TRIGGER_POSITION 0 $ila; set CMD "--packets 64" }
}
run_hw_ila $ila
puts "EX$EX armed; app: $CMD"
catch { exec timeout 120 ssh kr260 "cd ~/lidar && sudo ./lidar_app_arm64 --pack lidar_pack.bin $CMD 2>&1 | grep -E 'RESULT|mismatches|sleep'" } app
puts "APP: $app"
wait_on_hw_ila -timeout 1 $ila
set data [upload_hw_ila_data $ila]
write_hw_ila_data -force -csv_file $OUT/ex$EX.csv $data
write_hw_ila_data -force -vcd_file $OUT/ex$EX.vcd $data
set f [open $OUT/ex$EX.txt w]; puts $f "EX$EX app: $CMD\n$app"; close $f
puts "EX$EX captured -> $OUT/ex$EX.csv"
if {![catch {display_hw_ila_data $data}]} { puts "EX$EX: waveform window opened (GUI)" }
