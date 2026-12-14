# xyz_compare.tcl -- worst timing paths THROUGH the XYZ engine, in each of the three 200 MHz builds.
# This is the fair A-versus-B comparison: the overall WNS is set by other blocks after the fix.
# Linux terminal:  vivado -mode batch -source ~/lidar-fpga/vivado/xyz_compare.tcl
set R [file join [file dirname [file normalize [info script]]] results]
foreach v {base dsp prim} {
    set dcp "$R/ooc_200MHz_pr_$v/ooc_lidar_axi_top.dcp"
    puts "xyz_compare: $v"
    open_checkpoint $dcp
    report_timing -through [get_cells -hier -filter {NAME =~ u_core/u_xyz/*}] -max_paths 10 -nworst 1 \
        -sort_by slack -path_type summary -file "$R/ooc_200MHz_pr_$v/xyz_paths_summary.rpt"
    report_timing -through [get_cells -hier -filter {NAME =~ u_core/u_xyz/*}] -max_paths 3 -nworst 1 \
        -sort_by slack -path_type full -file "$R/ooc_200MHz_pr_$v/xyz_paths_full.rpt"
    foreach blk {u_core/u_parser u_csr u_core/u_seq u_in u_pack} {
        set tag [string map {/ _} $blk]
        report_timing -through [get_cells -hier -filter "NAME =~ $blk/*"] -max_paths 1 -nworst 1 \
            -path_type summary -file "$R/ooc_200MHz_pr_$v/worst_${tag}.rpt"
    }
    close_design
}
puts "xyz_compare: done"
