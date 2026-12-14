# Real QuestaSim screenshots of the waveform testbench, for the video.
# Used by: make wave_shots   (opens the QuestaSim window, takes the pictures, closes it)
set PY   $env(SHOT_PY)
set OUT  ../docs/video_assets/screenshots
set T    /tb_lidar_core
log -r /*
run -all

# Undock the wave window: full screen, always on top, so the picture shows only the waveform.
view -undock wave
set top [winfo toplevel [view wave]]
wm attributes $top -topmost 1
wm geometry $top [winfo screenwidth .]x[expr {[winfo screenheight .] - 30}]+0+0
raise $top
update
configure wave -namecolwidth 230 -valuecolwidth 110 -signalnamewidth 1 -timelineunits ns

proc shot {name t0 t1} {
    global PY OUT top
    wave zoom range ${t0}ns ${t1}ns
    raise $top
    update
    after 1200
    update
    set x [winfo rootx $top]; set y [winfo rooty $top]
    exec $PY ../tools/grab_screen.py $OUT/$name.png $x $y [winfo width $top] [winfo height $top]
}

# ---- view 1: data path ----
proc view_main {} {
    global T
    delete wave *
    add wave -divider "Scenario"
    add wave -radix ascii $T/scenario
    add wave $T/clk $T/rst_n
    add wave -divider "Input: UDP payload"
    add wave -radix hex $T/s_tdata
    add wave $T/s_tvalid $T/s_tready $T/s_tlast
    add wave -divider "Parser"
    add wave $T/dut/u_parser/state
    add wave -radix unsigned $T/dut/u_parser/col_i $T/dut/u_parser/pix $T/dut/u_parser/meas_id
    add wave $T/dut/u_parser/o_valid $T/dut/u_parser/o_wait $T/dut/u_parser/ftr_done $T/dut/u_parser/ftr_err
    add wave $T/dut/u_parser/ev_pkt_ok $T/dut/u_parser/ev_crc_err $T/dut/u_parser/ev_len_err $T/dut/u_parser/ev_type_err
    add wave -divider "XYZ pipeline"
    add wave -radix binary $T/dut/u_xyz/vld
    add wave $T/dut/u_xyz/ce_pipe
    add wave -divider "Output: point record"
    add wave $T/m_tvalid $T/m_tready $T/m_tlast $T/m_tuser
    add wave -radix unsigned $T/pt_col $T/pt_beam
    add wave $T/pt_ret
    add wave -radix unsigned $T/pt_range
    add wave $T/pt_valid $T/pt_marker $T/pt_err
    add wave $T/pt_x_mm $T/pt_y_mm $T/pt_z_mm
    add wave -divider "Reference (floating point)"
    add wave $T/ref_x $T/ref_y $T/ref_z
    add wave -radix unsigned $T/n_checked $T/n_errors
    add wave -divider "Counters"
    add wave -radix unsigned $T/cnt_pkt_ok $T/cnt_crc_err $T/cnt_len_err $T/cnt_type_err
}

# ---- view 2: reliability ----
proc view_rel {} {
    global T
    delete wave *
    add wave -divider "Scenario"
    add wave -radix ascii $T/scenario
    add wave $T/clk $T/rst_n
    add wave $T/s_tvalid $T/s_tready $T/s_tlast
    add wave $T/dut/u_parser/state
    add wave -divider "Lost-packet monitor"
    add wave $T/dut/col_stb
    add wave -radix unsigned $T/dut/col_meas_id $T/dut/col_frame_id
    add wave $T/dut/u_seq/ev_gap
    add wave -radix unsigned $T/cnt_lost_cols $T/cnt_gaps $T/cnt_reorder $T/cnt_frames $T/cnt_bad_frames
    add wave -divider "Beam table parity"
    add wave $T/tbl_we
    add wave -radix unsigned $T/tbl_addr
    add wave -radix binary $T/tbl_inject
    add wave $T/dut/u_xyz/par_bad $T/dut/x_fault $T/st_fault
    add wave -radix unsigned $T/cnt_tbl_fault
    add wave -divider "Link watchdog"
    add wave -radix unsigned $T/cfg_wd_timeout $T/dut/u_wd/idle
    add wave $T/st_link_up
    add wave -radix unsigned $T/cnt_link_loss
    add wave $T/irq
    add wave -divider "Output"
    add wave $T/m_tvalid $T/m_tlast $T/m_tuser
    add wave -radix unsigned $T/pt_beam $T/pt_range
    add wave $T/pt_valid
    add wave $T/pt_x_mm
}

# ---- view 3: assertions ----
proc view_sva {} {
    global T
    delete wave *
    add wave -divider "Scenario"
    add wave -radix ascii $T/scenario
    add wave $T/rst_n
    add wave $T/dut/u_parser/state
    add wave $T/m_tvalid $T/m_tready $T/m_tlast
    add wave -divider "Assertions on the ports"
    foreach a {a_out_valid_hold a_out_data_hold a_out_known a_ready_known a_err_with_last a_marker
               a_err_inband a_zero_point a_link_up_on_data a_wd_off a_loss_irq a_fault_sticky a_fault_counted} {
        add wave $T/dut/u_sva/$a
    }
    add wave -divider "Assertions inside the parser"
    foreach a {a_no_input_in_reset a_state_legal a_mark_blocks_input a_last_waits_footer a_marker_is_error
               a_second_has_first a_one_event a_ok_from_footer a_drop_ends a_mark_to_hdr} {
        add wave $T/dut/u_parser/u_psva/$a
    }
}

view_main
shot q01_wave_all_scenarios        0 9400
shot q02_wave_good_packet        105  440
shot q03_wave_good_packet_zoom   105  200
shot q04_wave_backpressure       760 1250
shot q05_wave_crc_error         1660 2000
shot q06_wave_truncated         2320 2620
shot q07_wave_too_long          3170 3520
shot q08_wave_not_lidar         3840 4180
shot q09_wave_reset_mid_packet  4500 4820
view_rel
shot q10_wave_lost_packet       5520 7240
shot q11_wave_table_fault       7230 8370
shot q12_wave_link_loss         8360 9400
view_sva
shot q13_wave_assertions           0 9400
shot q14_wave_assertions_zoom   2320 3180
wm attributes $top -topmost 0
quit -f
