`default_nettype none

// Bank of flip-flops with load enable: q <= en ? d : q.
// For synthesis each bit is a sky130 scan flip-flop whose built-in input mux
// provides the enable (D = q, SCD = d, SCE = en); this is smaller than a
// D flip-flop plus a separate 2:1 mux.  Simulation and lint use plain RTL.
module lz4_ffm #(
    parameter integer W = 1
) (
    input  wire         clk,
    input  wire         en,
    input  wire [W-1:0] d,
    output wire [W-1:0] q
);
`ifdef SYNTHESIS
    genvar i;
    generate
        for (i = 0; i < W; i = i + 1) begin : g_ff
            sky130_fd_sc_hd__sdfxtp_1 ff (
                .CLK(clk),
                .D(q[i]),
                .SCD(d[i]),
                .SCE(en),
                .Q(q[i])
            );
        end
    endgenerate
`else
    reg [W-1:0] r;
    always @(posedge clk)
        if (en)
            r <= d;
    assign q = r;
`endif
endmodule

`default_nettype wire
