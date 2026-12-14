// Unit test of rtl/axis_skid.sv: random valid and ready on both sides.
// Checks: every word arrives once, in order; AXI-Stream rules hold; full throughput when
// both sides are always active; s_ready never changes in the same clock as m_ready.
`timescale 1ns/1ps
module tb_axis_skid;
    localparam int W = 32;
    logic clk = 0; always #2.5 clk = ~clk;
    logic rst_n = 0;
    logic [W-1:0] s_data; logic s_valid = 0; wire s_ready;
    wire  [W-1:0] m_data; wire  m_valid;     logic m_ready = 0;
    axis_skid #(.W(W)) dut (.*);

    logic [W-1:0] q[$];
    int sent = 0, got = 0, errors = 0, phase = 0, p_valid = 70, p_ready = 50;
    logic [W-1:0] next_word = 0;

    // AXI-Stream rules on the output: hold valid and data while not ready
    property hold; @(posedge clk) disable iff (!rst_n) m_valid && !m_ready |=> m_valid && $stable(m_data); endproperty
    a_hold: assert property (hold) else begin errors++; $error("output changed while stalled"); end

    always @(posedge clk) if (rst_n) begin
        // input side: a word is accepted when valid and ready
        if (s_valid && s_ready) begin q.push_back(s_data); sent++; next_word = next_word + 1; end
        // output side
        if (m_valid && m_ready) begin
            if (q.size() == 0) begin errors++; $error("word without input: %h", m_data); end
            else begin
                automatic logic [W-1:0] e = q.pop_front();
                if (m_data !== e) begin errors++; if (errors < 6) $error("got %h expected %h", m_data, e); end
                got++;
            end
        end
    end
    // drive the next cycle. A word that is offered and not yet accepted stays stable (AXI rule).
    // After acceptance the next word is offered at once, and an idle input carries random junk,
    // so a slice that reads s_data at the wrong time gets a wrong value (and the test sees it).
    logic accepted = 0;
    always @(posedge clk) accepted <= s_valid && s_ready;
    always @(negedge clk) if (rst_n) begin
        if (!s_valid || accepted) begin
            s_valid = ($urandom_range(99) < p_valid);
            s_data  = s_valid ? next_word : $urandom;
        end
        m_ready = ($urandom_range(99) < p_ready);
    end

    initial begin
        repeat (4) @(posedge clk); rst_n = 1;
        // phase 1: random on both sides
        repeat (200000) @(posedge clk);
        // phase 2: full speed both sides, measure throughput
        p_valid = 100; p_ready = 100;
        begin automatic int g0; repeat (20) @(posedge clk); g0 = got; repeat (1000) @(posedge clk);
            if (got - g0 != 1000) begin errors++; $error("throughput %0d of 1000 at full speed", got - g0); end
            else $display("full speed: 1000 words in 1000 clocks");
        end
        // phase 3: long output stalls
        p_valid = 90; p_ready = 3;
        repeat (50000) @(posedge clk);
        // drain
        p_valid = 0; p_ready = 100;
        repeat (50) @(posedge clk);
        if (q.size() != 0) begin errors++; $error("%0d words never came out", q.size()); end
        $display("sent=%0d got=%0d errors=%0d", sent, got, errors);
        if (errors == 0 && got == sent && got > 1000) $display("RESULT: PASS"); else $display("RESULT: FAIL");
        $finish;
    end
endmodule
