`default_nettype none

// Bank of flip-flops with load enable: q <= en ? d : q.
module lz4_ffm #(
    parameter integer W = 1
) (
    input  wire         clk,
    input  wire         en,
    input  wire [W-1:0] d,
    output reg  [W-1:0] q
);
    always @(posedge clk)
        if (en)
            q <= d;
endmodule

`default_nettype wire
