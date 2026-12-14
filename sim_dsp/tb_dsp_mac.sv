// Unit test: dsp_mac_27x24 (real Xilinx DSP48E2 model) against a * b + c, with stalls.
`timescale 1ns/1ps
module tb_dsp_mac;
    logic clk = 0; always #2.5 clk = ~clk;
    logic ce = 0;
    logic signed [26:0] a; logic signed [23:0] b; logic signed [47:0] c;
    wire  signed [51:0] p;
    dsp_mac_27x24 dut (.clk, .ce, .a, .b, .c, .p);
    // reference pipeline: the same 4 enabled clocks
    logic signed [51:0] q [4];
    logic signed [26:0] qa [4]; logic signed [23:0] qb [4]; logic signed [47:0] qc [4];
    int errors = 0, checks = 0, valid = 0;
    function automatic logic signed [51:0] ref_f(logic signed [26:0] a, logic signed [23:0] b, logic signed [47:0] c);
        // Widen first: in SystemVerilog the width of a * b + c is the widest operand (48 bits),
        // so 52'(a * b + c) would cut the product at 48 bits before the cast.
        logic signed [51:0] aw, bw, cw;
        aw = a;  bw = b;  cw = c;
        return aw * bw + cw;
    endfunction
    initial begin
        #200;                                   // glbl holds the DSP registers in reset (GSR) for the first 100 ns
        repeat (5) @(posedge clk);
        for (int i = 0; i < 200000; i++) begin
            @(negedge clk);
            ce = ($urandom_range(9) != 0);          // random stalls
            case ($urandom_range(7))
                0: a = 27'sh3FFFFFF;  1: a = -27'sd67108864;  default: a = $urandom;
            endcase
            case ($urandom_range(7))
                0: b = 24'sh7FFFFF;   1: b = -24'sd8388608;   2: b = 24'sd131071; 3: b = 24'sd131072; default: b = $urandom;
            endcase
            // c inside the module's stated range |c| < 2^46 (the XYZ engine uses less than 2^45)
            case ($urandom_range(5))
                0: c = (48'sd1 <<< 46) - 1;  1: c = -(48'sd1 <<< 46) + 1;  default: c = $signed({$urandom, $urandom}) >>> 18;
            endcase
            @(posedge clk);
            if (ce) begin
                if (valid >= 4) begin
                    #0.1;
                end
                for (int k = 3; k > 0; k--) begin q[k] = q[k-1]; qa[k] = qa[k-1]; qb[k] = qb[k-1]; qc[k] = qc[k-1]; end
                q[0] = ref_f(a, b, c);  qa[0] = a;  qb[0] = b;  qc[0] = c;
                valid++;
                #0.5;
                if (valid > 4) begin
                    checks++;
                    if (p !== q[3]) begin
                        errors++;
                        if (errors < 9) $display("MISMATCH %0d: p=%h expected %h   a=%0d b=%0d c=%0d", i, p, q[3], qa[3], qb[3], qc[3]);
                    end
                end
            end
        end
        $display("checks=%0d errors=%0d", checks, errors);
        if (errors == 0 && checks > 1000) $display("RESULT: PASS"); else $display("RESULT: FAIL");
        $finish;
    end
endmodule
