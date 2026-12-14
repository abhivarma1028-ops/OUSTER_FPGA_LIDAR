// lidar_seq_mon - lost-packet detection.
//
// The sensor sends the columns of a frame in order: measurement id 0, 1, ...
// W-1, then the next frame id. A lost UDP packet shows as a jump. This module
// watches the column headers and counts what is missing.
//
//   cnt_lost_cols   columns that did not arrive
//   cnt_gaps        number of jumps (one lost burst = one gap)
//   cnt_reorder     column or frame that went backward, or a repeated column
//   cnt_frames      frames that ended
//   cnt_bad_frames  frames that ended with one or more columns missing
//   cnt_lost_frames complete frames that did not arrive
//
// The first column after reset can be in the middle of a frame. That is not
// a gap, but the first frame counts as incomplete.
`default_nettype none
module lidar_seq_mon (
    input  wire         clk,
    input  wire         rst_n,
    input  wire [1:0]   cfg_col_shift,      // 0: 2048 columns, 1: 1024, 2: 512
    input  wire         col_stb,            // one pulse per column header
    input  wire [15:0]  col_meas_id,
    input  wire [15:0]  col_frame_id,
    output logic        ev_gap,             // pulse: columns or frames are missing
    output logic [31:0] cnt_lost_cols,
    output logic [31:0] cnt_gaps,
    output logic [31:0] cnt_reorder,
    output logic [31:0] cnt_frames,
    output logic [31:0] cnt_bad_frames,
    output logic [31:0] cnt_lost_frames
);
    logic        have;
    logic        frame_bad;
    logic [15:0] prev_meas, prev_frame;

    wire [15:0] last_col = (16'd2048 >> cfg_col_shift) - 16'd1;
    wire [15:0] next_meas = prev_meas + 16'd1;
    wire [15:0] dframe = col_frame_id - prev_frame;
    wire [15:0] tail = (prev_meas < last_col) ? (last_col - prev_meas) : 16'd0;
    wire [16:0] tail_head = {1'b0, tail} + {1'b0, col_meas_id};

    always_ff @(posedge clk) begin
        ev_gap <= 1'b0;
        if (col_stb) begin
            prev_meas  <= col_meas_id;
            prev_frame <= col_frame_id;
            have       <= 1'b1;
            if (!have) begin
                frame_bad <= (col_meas_id != 16'd0);
            end else if (col_frame_id == prev_frame) begin
                if (col_meas_id == next_meas) begin
                    // in order
                end else if (col_meas_id > next_meas) begin
                    cnt_lost_cols <= cnt_lost_cols + 32'(col_meas_id - next_meas);
                    cnt_gaps      <= cnt_gaps + 32'd1;
                    frame_bad     <= 1'b1;
                    ev_gap        <= 1'b1;
                end else begin
                    cnt_reorder   <= cnt_reorder + 32'd1;
                end
            end else begin
                // a new frame id: the previous frame ends here
                cnt_frames <= cnt_frames + 32'd1;
                if (frame_bad || tail != 16'd0) cnt_bad_frames <= cnt_bad_frames + 32'd1;
                cnt_lost_cols <= cnt_lost_cols + 32'(tail_head);
                if (dframe[15]) begin
                    cnt_reorder <= cnt_reorder + 32'd1;             // the frame id went backward
                end else if (dframe != 16'd1) begin
                    cnt_lost_frames <= cnt_lost_frames + 32'(dframe - 16'd1);
                end
                if (tail_head != 17'd0 || (!dframe[15] && dframe != 16'd1)) begin
                    cnt_gaps <= cnt_gaps + 32'd1;
                    ev_gap   <= 1'b1;
                end
                frame_bad <= (col_meas_id != 16'd0);
            end
        end
        if (!rst_n) begin
            have            <= 1'b0;
            frame_bad       <= 1'b0;
            prev_meas       <= '0;
            prev_frame      <= '0;
            ev_gap          <= 1'b0;
            cnt_lost_cols   <= '0;
            cnt_gaps        <= '0;
            cnt_reorder     <= '0;
            cnt_frames      <= '0;
            cnt_bad_frames  <= '0;
            cnt_lost_frames <= '0;
        end
    end
endmodule
`default_nettype wire
