// zone_monitor - 3D zone alarm on the point-record stream (like the Ouster "zone monitor" feature).
//
// It watches the point records that leave the core (it never stalls them) and counts, per frame,
// the valid points inside each of NZ axis-aligned boxes. When a frame ends it stores the counts,
// sets an alarm bit for each enabled zone whose count is >= its threshold, and gives a one-clock
// event (interrupt source) if any alarm bit is set.
//
// Units: the record's x, y, z words: signed, 1/16 mm, sensor frame.
// Frame end: the first record of a new frame id (word 5 [31:24]), or a FLUSH write.
//
// Registers (byte offset inside the lidar register block):
//   0x100 + 0x20*z + 0x00 XMIN  0x04 XMAX  0x08 YMIN  0x0C YMAX  0x10 ZMIN  0x14 ZMAX  (signed, 1/16 mm)
//                  + 0x18 THRESH [23:0] points for an alarm   + 0x1C ZCTRL [0] enable
//   0x200 ZONE_ALARM   RO  [NZ-1:0] alarms of the last finished frame  [23:16] its frame id (low 8 bits)
//   0x204 ZONE_FRAMES  RO  frames finished since reset
//   0x208 ZONE_ALARMED RO  frames with at least one alarm
//   0x20C ZONE_FLUSH   WO  write 1: finish the current frame now (end of a recording)
//   0x220 + 4*z ZONE_COUNT RO  points in zone z in the last finished frame
// Inside test: MIN <= v <= MAX on all three axes (inclusive).
`default_nettype none
module zone_monitor #(
    parameter int NZ = 8              // 1..8
) (
    input  wire         clk,
    input  wire         cfg_rst_n,      // bus reset: zone configuration
    input  wire         rst_n,          // core reset: counts and results

    // register access from lidar_csr (offsets 0x100..0x2FF)
    input  wire         we,
    input  wire [9:0]   waddr,          // word address, byte offset >> 2
    input  wire [31:0]  wdata,
    input  wire [9:0]   raddr,
    output logic [31:0] rdata,          // combinational

    // tap on the point-record stream
    input  wire         rec_fire,       // tvalid && tready
    input  wire [191:0] rec,

    output logic        ev_alarm        // one clock: a frame finished with an alarm
);
    // ---- configuration ----
    logic signed [31:0] lo [NZ][3], hi [NZ][3];
    logic [23:0]        thresh [NZ];
    logic [NZ-1:0]      en;
    logic               flush_req;

    always_ff @(posedge clk) begin
        flush_req <= 1'b0;
        if (we) begin
            if (waddr >= 10'h040 && waddr < 10'h040 + 10'(NZ * 8)) begin
                automatic int z = int'(waddr[5:3]);        // 0x100 + 0x20*z
                unique case (waddr[2:0])
                    3'd0: lo[z][0] <= wdata;   3'd1: hi[z][0] <= wdata;
                    3'd2: lo[z][1] <= wdata;   3'd3: hi[z][1] <= wdata;
                    3'd4: lo[z][2] <= wdata;   3'd5: hi[z][2] <= wdata;
                    3'd6: thresh[z] <= wdata[23:0];
                    3'd7: en[z] <= wdata[0];
                endcase
            end else if (waddr == 10'h083) flush_req <= wdata[0];
        end
        if (!cfg_rst_n) begin
            en <= '0;
            for (int z = 0; z < NZ; z++) begin
                thresh[z] <= '0;
                for (int a = 0; a < 3; a++) begin lo[z][a] <= '0; hi[z][a] <= '0; end
            end
        end
    end

    // ---- stage 0: register the tapped record ----
    logic               s0_rec, s0_pt;
    logic [7:0]         s0_fid;
    logic signed [31:0] s0_v [3];
    always_ff @(posedge clk) begin
        s0_rec  <= rec_fire;
        s0_pt   <= rec_fire && rec[160 + 20];          // word 5 bit 20: point valid
        s0_fid  <= rec[191:184];
        s0_v[0] <= rec[31:0];
        s0_v[1] <= rec[63:32];
        s0_v[2] <= rec[95:64];
        if (!rst_n) begin s0_rec <= 1'b0; s0_pt <= 1'b0; end
    end

    // ---- stage 1: box tests, frame change ----
    logic [NZ-1:0] s1_in;
    logic          s1_new, s1_flush, started;
    logic [7:0]    cur_fid, s1_old_fid;
    always_ff @(posedge clk) begin
        for (int z = 0; z < NZ; z++) begin
            automatic logic ok = en[z] && s0_pt;
            for (int a = 0; a < 3; a++) ok = ok && (s0_v[a] >= lo[z][a]) && (s0_v[a] <= hi[z][a]);
            s1_in[z] <= ok;
        end
        s1_new     <= s0_rec && started && (s0_fid != cur_fid);
        s1_flush   <= flush_req && started;
        s1_old_fid <= cur_fid;
        if (s0_rec) begin started <= 1'b1; cur_fid <= s0_fid; end
        if (!rst_n) begin started <= 1'b0; cur_fid <= '0; s1_new <= 1'b0; s1_flush <= 1'b0; s1_in <= '0; end
    end

    // ---- stage 2: counts and the frame report ----
    logic [23:0]   cnt [NZ], last [NZ];
    logic [NZ-1:0] alarm;
    logic [7:0]    alarm_fid;
    logic [31:0]   frames, alarmed;
    always_ff @(posedge clk) begin
        ev_alarm <= 1'b0;
        if (s1_new || s1_flush) begin
            automatic logic [NZ-1:0] a;
            for (int z = 0; z < NZ; z++) begin
                a[z]    = en[z] && (thresh[z] != 0) && (cnt[z] >= thresh[z]);
                last[z] <= cnt[z];
                // a flush ends the frame with no new record; a new frame starts with this record
                cnt[z]  <= (s1_new && s1_in[z]) ? 24'd1 : 24'd0;
            end
            alarm     <= a;
            alarm_fid <= s1_old_fid;
            frames    <= frames + 32'd1;
            if (|a) begin alarmed <= alarmed + 32'd1; ev_alarm <= 1'b1; end
        end else begin
            for (int z = 0; z < NZ; z++)
                if (s1_in[z] && cnt[z] != 24'hFFFFFF) cnt[z] <= cnt[z] + 24'd1;
        end
        if (!rst_n) begin
            for (int z = 0; z < NZ; z++) begin cnt[z] <= '0; last[z] <= '0; end
            alarm <= '0; alarm_fid <= '0; frames <= '0; alarmed <= '0; ev_alarm <= 1'b0;
        end
    end

    // ---- read mux ----
    always_comb begin
        rdata = '0;
        if (raddr >= 10'h040 && raddr < 10'h040 + 10'(NZ * 8)) begin
            automatic int z = int'(raddr[5:3]);
            unique case (raddr[2:0])
                3'd0: rdata = lo[z][0];  3'd1: rdata = hi[z][0];
                3'd2: rdata = lo[z][1];  3'd3: rdata = hi[z][1];
                3'd4: rdata = lo[z][2];  3'd5: rdata = hi[z][2];
                3'd6: rdata = {8'd0, thresh[z]};
                3'd7: rdata = {31'd0, en[z]};
            endcase
        end else if (raddr == 10'h080) rdata = {8'd0, alarm_fid, 16'(alarm)};
        else if (raddr == 10'h081) rdata = frames;
        else if (raddr == 10'h082) rdata = alarmed;
        else if (raddr >= 10'h088 && raddr < 10'h088 + 10'(NZ)) rdata = {8'd0, last[int'(raddr[2:0])]};
    end
endmodule
`default_nettype wire
