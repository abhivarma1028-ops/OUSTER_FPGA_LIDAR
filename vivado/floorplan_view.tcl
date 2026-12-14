# \
echo ">>> floorplan_view.tcl is a VIVADO Tcl script. Type the source command in the Vivado window, in the Tcl Console box at the bottom (\"Type a Tcl command here\"), NOT in bash."; return 2>/dev/null || exit 1
# =============================================================================
# floorplan_view.tcl -- colour every block of the lidar design in the Device view,
# measure where each block was placed, and write a pblock proposal.
#
# NOT RUN YET by the author. Run it yourself and report any Tcl error.
#
# Use (Vivado GUI, Tcl Console), with a PLACED or ROUTED design open:
#   - Full design : Open Implemented Design, then
#                   source ~/lidar-fpga/vivado/floorplan_view.tcl
#   - OOC block   : open_checkpoint ~/lidar-fpga/vivado/results/ooc_200MHz_pr_base/ooc_lidar_axi_top.dcp
#                   source ~/lidar-fpga/vivado/floorplan_view.tcl
#   Then open the Device window: each block has its own colour.
#
# Optional variables (set them before `source`):
#   FP_MARGIN   extra slices around each block in the pblock proposal (default 2)
#   FP_APPLY    1 = also create the pblocks in the open design (default 0: only write the file)
#   FP_OUT      folder for the report and the proposal (default vivado/results/floorplan)
#
# Output:
#   <FP_OUT>/floorplan_report.txt   per block: cells, LUT, FF, DSP, BRAM, sites, bounding box, area
#   <FP_OUT>/pblock_proposal.xdc    one pblock per block, sized from where Vivado put it today
#
# Clear the colours again with:  unhighlight_objects ; unmark_objects
# =============================================================================

if {![info exists FP_MARGIN]} { set FP_MARGIN 2 }
if {![info exists FP_APPLY]}  { set FP_APPLY 0 }
if {![info exists FP_OUT]} {
    set FP_OUT [file join [file dirname [file dirname [file normalize [info script]]]] vivado results floorplan]
}
file mkdir $FP_OUT

# ---------------------------------------------------------------- find the base path
# Full design: .../lidar_axi_wrap_0/inst/u_top   OOC design (top = lidar_axi_top): empty base
set core [lindex [get_cells -hier -quiet -filter {NAME =~ */u_core && !IS_PRIMITIVE}] 0]
if {$core eq ""} { set core [get_cells -quiet u_core] }
if {$core eq ""} { error "floorplan_view: no u_core cell found. Open a placed design first." }
set base [file dirname $core]
if {$base eq "."} { set base "" } else { append base "/" }
puts "floorplan_view: lidar block found at '[expr {$base eq {} ? {<top>} : $base}]'"

# ---------------------------------------------------------------- blocks and colours
# name  hierarchy-pattern  {r g b}
set blocks [list \
    [list parser  "${base}u_core/u_parser/*"  {230  80  60}] \
    [list xyz     "${base}u_core/u_xyz/*"     { 60 140 230}] \
    [list seqmon  "${base}u_core/u_seq/*"     {240 180  40}] \
    [list watchdg "${base}u_core/u_wd/*"      {150 100 220}] \
    [list core_top "${base}u_core/*"          {120 120 120}] \
    [list csr     "${base}u_csr/*"            { 60 190 120}] \
    [list in_ctrl "${base}u_in/*"             {230 120 190}] \
    [list pack    "${base}u_pack/*"           { 40 200 210}] \
]
# Blocks of the full system design (ignored when they do not exist, e.g. in the OOC checkpoint)
foreach {n p rgb} {
    axi_dma   */axi_dma_0/*   {200 200  60}
    smc_ctrl  */axi_smc/*     {110 170  60}
    smc_mem   */axi_smc_1/*   { 70 110  60}
    rst       */rst_ps8_0*/*  {255 255 255}
} { lappend blocks [list $n $p $rgb] }

# ---------------------------------------------------------------- helpers
proc fp_cells {pattern exclude} {
    # placed primitive cells under the pattern, minus cells already given to an earlier block
    set c [get_cells -hier -quiet -filter "IS_PRIMITIVE && NAME =~ \"$pattern\""]
    if {[llength $exclude]} { set c [struct_minus $c $exclude] }
    return $c
}
proc struct_minus {a b} {
    # list difference by name (no external packages)
    set seen [dict create]
    foreach x $b { dict set seen $x 1 }
    set out {}
    foreach x $a { if {![dict exists $seen $x]} { lappend out $x } }
    return $out
}
proc fp_count {cells filter} {
    if {![llength $cells]} { return 0 }
    return [llength [filter $cells $filter]]
}

# ---------------------------------------------------------------- colour, measure, propose
unhighlight_objects
set used {}
set rep [open [file join $FP_OUT floorplan_report.txt] w]
set xdc [open [file join $FP_OUT pblock_proposal.xdc] w]
puts $rep [format "%-9s %7s %6s %6s %4s %5s %7s  %-28s %s" block cells LUT FF DSP BRAM sites "slice bounding box" "slice area"]
puts $xdc "# pblock proposal from floorplan_view.tcl ([clock format [clock seconds] -format {%Y-%m-%d %H:%M}])"
puts $xdc "# Sized from today's placement plus $FP_MARGIN slices. Review before use. Not applied unless FP_APPLY=1."

foreach b $blocks {
    lassign $b name pattern rgb
    set cells [fp_cells $pattern $used]
    if {![llength $cells]} { continue }
    set cells [get_cells $cells]
    set used [concat $used $cells]

    # colour in the Device and Schematic views (leaf cells)
    highlight_objects -rgb $rgb $cells
    # colour the block itself too: only a highlighted HIERARCHICAL cell gets a coloured icon in the
    # Netlist panel and a coloured box in the schematic (leaf colours do not show in the Netlist)
    set hier [get_cells -quiet -hier -filter "!IS_PRIMITIVE && NAME =~ \"[string trimright $pattern {/*}]\""]
    if {[llength $hier]} { highlight_objects -rgb $rgb $hier }

    # resources
    set lut  [fp_count $cells {REF_NAME =~ LUT*}]
    set ff   [fp_count $cells {REF_NAME =~ FD*}]
    set dsp  [llength [get_cells -quiet -hier -filter "REF_NAME == DSP48E2 && NAME =~ \"[string trimright $pattern {/*}]/*\""]]   ;# whole DSP48E2 blocks, not their 9 sub-cells
    set bram [fp_count $cells {REF_NAME =~ RAMB*}]

    # placement: bounding box per site type (SLICE, DSP48E2, RAMB18, RAMB36)
    set sites [get_sites -quiet -of_objects $cells]
    set box [dict create]
    foreach s $sites {
        if {![regexp {^(.*)_X(\d+)Y(\d+)$} $s -> type x y]} { continue }
        if {[dict exists $box $type]} {
            lassign [dict get $box $type] x0 y0 x1 y1
            dict set box $type [list [expr {min($x0,$x)}] [expr {min($y0,$y)}] [expr {max($x1,$x)}] [expr {max($y1,$y)}]]
        } else {
            dict set box $type [list $x $y $x $y]
        }
    }
    set sbox "-" ; set sarea "-"
    if {[dict exists $box SLICE]} {
        lassign [dict get $box SLICE] x0 y0 x1 y1
        set sbox "SLICE_X${x0}Y${y0}:SLICE_X${x1}Y${y1}"
        set sarea [expr {($x1 - $x0 + 1) * ($y1 - $y0 + 1)}]
    }
    puts $rep [format "%-9s %7d %6d %6d %4d %5d %7d  %-28s %s" $name [llength $cells] $lut $ff $dsp $bram [llength $sites] $sbox $sarea]
    puts [format "  %-9s rgb %-12s %6d cells  %s" $name "{$rgb}" [llength $cells] $sbox]

    # pblock proposal: one range per site type, slices widened by the margin
    set ranges {}
    dict for {type b4} $box {
        lassign $b4 x0 y0 x1 y1
        if {$type eq "SLICE"} {
            set x0 [expr {max(0, $x0 - $FP_MARGIN)}] ; set y0 [expr {max(0, $y0 - $FP_MARGIN)}]
            incr x1 $FP_MARGIN ; incr y1 $FP_MARGIN
        }
        if {[lsearch {SLICE DSP48E2 RAMB18 RAMB36} $type] >= 0} {
            lappend ranges "${type}_X${x0}Y${y0}:${type}_X${x1}Y${y1}"
        }
    }
    if {[llength $ranges] && $name ni {core_top rst}} {
        # the hierarchical cell of the block, by its full name
        set cellpat [string trimright $pattern "/*"]
        set inst [lindex [get_cells -hier -quiet -filter "NAME =~ \"$cellpat\""] 0]
        if {$inst ne ""} {
            puts $xdc "create_pblock pb_$name"
            puts $xdc "add_cells_to_pblock pb_$name \[get_cells {$inst}\]"
            puts $xdc "resize_pblock pb_$name -add {$ranges}"
            puts $xdc ""
            if {$FP_APPLY} {
                create_pblock pb_$name
                add_cells_to_pblock pb_$name [get_cells $inst]
                resize_pblock pb_$name -add $ranges
            }
        }
    }
}
close $rep
close $xdc

puts "\nfloorplan_view: done."
puts "  report   : [file join $FP_OUT floorplan_report.txt]"
puts "  proposal : [file join $FP_OUT pblock_proposal.xdc]"
puts "  Open the Device window to see the colours. Clear them with: unhighlight_objects"
if {$FP_APPLY} {
    puts "  Pblocks created in the open design. To keep them: File > Constraints > Save, then re-run implementation."
}
