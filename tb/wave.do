# Waveform layout for tb_lidar_core. Used by "make gui".
onerror {resume}
quietly WaveActivateNextPane {} 0
add wave -divider "Scenario"
add wave -radix ascii    /tb_lidar_core/scenario
add wave -radix unsigned /tb_lidar_core/scenario_id
add wave /tb_lidar_core/clk
add wave /tb_lidar_core/rst_n

add wave -divider "Input: UDP payload (AXI-Stream)"
add wave -radix hex /tb_lidar_core/s_tdata
add wave /tb_lidar_core/s_tvalid
add wave /tb_lidar_core/s_tready
add wave /tb_lidar_core/s_tlast

add wave -divider "Parser"
add wave /tb_lidar_core/dut/u_parser/state
add wave -radix unsigned /tb_lidar_core/dut/u_parser/wcnt
add wave -radix unsigned /tb_lidar_core/dut/u_parser/col_i
add wave -radix unsigned /tb_lidar_core/dut/u_parser/pix
add wave -radix unsigned /tb_lidar_core/dut/u_parser/pw
add wave -radix unsigned /tb_lidar_core/dut/u_parser/meas_id
add wave -radix hex /tb_lidar_core/dut/u_parser/crc
add wave /tb_lidar_core/dut/u_parser/o_valid
add wave /tb_lidar_core/dut/u_parser/o_second
add wave /tb_lidar_core/dut/u_parser/o_wait
add wave /tb_lidar_core/dut/u_parser/ftr_done
add wave /tb_lidar_core/dut/u_parser/ftr_err
add wave /tb_lidar_core/dut/u_parser/ev_pkt_ok
add wave /tb_lidar_core/dut/u_parser/ev_crc_err
add wave /tb_lidar_core/dut/u_parser/ev_len_err
add wave /tb_lidar_core/dut/u_parser/ev_type_err

add wave -divider "Parser -> XYZ engine"
add wave /tb_lidar_core/dut/p_valid
add wave /tb_lidar_core/dut/p_ready
add wave -radix unsigned /tb_lidar_core/dut/p_range
add wave -radix unsigned /tb_lidar_core/dut/p_beam
add wave -radix unsigned /tb_lidar_core/dut/p_col
add wave /tb_lidar_core/dut/p_ret
add wave /tb_lidar_core/dut/p_last
add wave /tb_lidar_core/dut/p_marker

add wave -divider "XYZ pipeline (6 stages)"
add wave -radix binary  /tb_lidar_core/dut/u_xyz/vld
add wave /tb_lidar_core/dut/u_xyz/ce_pipe
add wave -radix decimal /tb_lidar_core/dut/u_xyz/rp2
add wave -radix decimal /tb_lidar_core/dut/u_xyz/ce2
add wave -radix decimal /tb_lidar_core/dut/u_xyz/se2
add wave -radix decimal /tb_lidar_core/dut/u_xyz/dx4
add wave -radix decimal /tb_lidar_core/dut/u_xyz/dy4
add wave -radix decimal /tb_lidar_core/dut/u_xyz/mx5

add wave -divider "Output: point record"
add wave /tb_lidar_core/m_tvalid
add wave /tb_lidar_core/m_tready
add wave /tb_lidar_core/m_tlast
add wave /tb_lidar_core/m_tuser
add wave -radix unsigned /tb_lidar_core/pt_frame
add wave -radix unsigned /tb_lidar_core/pt_col
add wave -radix unsigned /tb_lidar_core/pt_beam
add wave /tb_lidar_core/pt_ret
add wave -radix unsigned /tb_lidar_core/pt_range
add wave /tb_lidar_core/pt_valid
add wave /tb_lidar_core/pt_marker
add wave /tb_lidar_core/pt_err
add wave /tb_lidar_core/pt_x_mm
add wave /tb_lidar_core/pt_y_mm
add wave /tb_lidar_core/pt_z_mm

add wave -divider "Reference (floating point)"
add wave /tb_lidar_core/ref_x
add wave /tb_lidar_core/ref_y
add wave /tb_lidar_core/ref_z
add wave -radix unsigned /tb_lidar_core/n_checked
add wave -radix unsigned /tb_lidar_core/n_errors

add wave -divider "Counters"
add wave -radix unsigned /tb_lidar_core/cnt_pkt_ok
add wave -radix unsigned /tb_lidar_core/cnt_crc_err
add wave -radix unsigned /tb_lidar_core/cnt_len_err
add wave -radix unsigned /tb_lidar_core/cnt_type_err
add wave -radix unsigned /tb_lidar_core/cnt_points

add wave -divider "Reliability"
add wave /tb_lidar_core/dut/col_stb
add wave -radix unsigned /tb_lidar_core/dut/col_meas_id
add wave -radix unsigned /tb_lidar_core/dut/col_frame_id
add wave /tb_lidar_core/dut/u_seq/ev_gap
add wave -radix unsigned /tb_lidar_core/cnt_lost_cols
add wave -radix unsigned /tb_lidar_core/cnt_gaps
add wave -radix unsigned /tb_lidar_core/cnt_reorder
add wave -radix unsigned /tb_lidar_core/cnt_frames
add wave -radix unsigned /tb_lidar_core/cnt_bad_frames
add wave -radix binary   /tb_lidar_core/tbl_inject
add wave /tb_lidar_core/dut/u_xyz/par_bad
add wave /tb_lidar_core/dut/x_fault
add wave /tb_lidar_core/st_fault
add wave -radix unsigned /tb_lidar_core/cnt_tbl_fault
add wave -radix unsigned /tb_lidar_core/cfg_wd_timeout
add wave -radix unsigned /tb_lidar_core/dut/u_wd/idle
add wave /tb_lidar_core/st_link_up
add wave -radix unsigned /tb_lidar_core/cnt_link_loss
add wave /tb_lidar_core/irq

add wave -divider "Assertions: ports"
add wave /tb_lidar_core/dut/u_sva/a_out_valid_hold
add wave /tb_lidar_core/dut/u_sva/a_out_data_hold
add wave /tb_lidar_core/dut/u_sva/a_out_known
add wave /tb_lidar_core/dut/u_sva/a_err_with_last
add wave /tb_lidar_core/dut/u_sva/a_marker
add wave /tb_lidar_core/dut/u_sva/a_err_inband
add wave /tb_lidar_core/dut/u_sva/a_zero_point
add wave /tb_lidar_core/dut/u_sva/a_link_up_on_data
add wave /tb_lidar_core/dut/u_sva/a_wd_off
add wave /tb_lidar_core/dut/u_sva/a_loss_irq
add wave /tb_lidar_core/dut/u_sva/a_fault_sticky
add wave /tb_lidar_core/dut/u_sva/a_fault_counted
add wave -divider "Assertions: parser"
add wave /tb_lidar_core/dut/u_parser/u_psva/a_no_input_in_reset
add wave /tb_lidar_core/dut/u_parser/u_psva/a_state_legal
add wave /tb_lidar_core/dut/u_parser/u_psva/a_mark_blocks_input
add wave /tb_lidar_core/dut/u_parser/u_psva/a_last_waits_footer
add wave /tb_lidar_core/dut/u_parser/u_psva/a_marker_is_error
add wave /tb_lidar_core/dut/u_parser/u_psva/a_second_has_first
add wave /tb_lidar_core/dut/u_parser/u_psva/a_one_event
add wave /tb_lidar_core/dut/u_parser/u_psva/a_ok_from_footer
add wave /tb_lidar_core/dut/u_parser/u_psva/a_drop_ends
add wave /tb_lidar_core/dut/u_parser/u_psva/a_mark_to_hdr
configure wave -namecolwidth 260
configure wave -valuecolwidth 110
configure wave -signalnamewidth 1
configure wave -timelineunits ns
