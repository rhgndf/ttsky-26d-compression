`default_nettype none

// Quad-SPI PSRAM controller (APS6404L in its power-up SPI mode), SCK = clk/3.
//
// Each SCK cycle k takes three clocks: SCK low while sd_out holds the nibble
// for cycle k (loaded at the previous falling edge), then SCK high for two
// clocks.  Read data is sampled one clock after the rising edge, in the
// middle of its valid window.  Transfers use the 1-4-4 commands, so the chip
// never leaves SPI mode and needs no initialization:
//   cycle 0..7    command on SD0 (0xEB quad read, 0x38 quad write)
//   cycle 8..13   24-bit address on SD[3:0]
//   cycle 14..19  read wait cycles (reads only)
//   then 2 (history byte) or 4 (hash-table entry) data nibbles.
// The engine's registers rotate by one nibble every clock and SCK cycles are
// three clocks long, so taking `anib` / `pnib` once per SCK cycle walks
// through their nibbles from most to least significant.  The engine starts
// each transfer on a fixed rotation phase so that:
//   history byte a  -> 0x00_aaaa
//   hash entry h    -> 0x1_hhhh_0  (two bytes, never crossing a page)
// Every transfer ends with one clock of CS_n hold, then CS_n high with an SCK
// pulse; the controller also comes out of reset with that gap.
module psram_quad (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       req,
    input  wire       we,
    input  wire       tbl,
    input  wire [3:0] anib,
    input  wire [3:0] pnib,
    input  wire [7:0] wbyte,
    output reg        psram_sck,
    output reg        psram_cs_n,
    output wire [3:0] sd_out,
    output wire [3:0] sd_oe,
    output wire       busy,
    output wire       strobe,
    output wire       done
);
    reg       act;     // CS_n low, clocking
    reg       gap;     // after the transfer
    reg [4:0] n;       // during SCK cycle k, n = k + 1
    reg [1:0] ph;      // clock within the SCK cycle

    assign busy  = act || gap;

    wire go      = !act && !gap && req;
    wire cyc_end = act && ph[1];
    wire load    = go || cyc_end;

    // last cycle k: writes 15 / 17, reads 21 / 23 (n = k + 1)
    wire fin = we ? (n == {1'b1, 2'b00, tbl, 1'b0}) :
                    (n == {1'b1, tbl, !tbl, !tbl, 1'b0});

    // nibble for cycle k = n
    // 0..7: command on SD0 (0xEB read, 0x38 write); 8..13: address;
    // 14..: write data
    wire [2:0] cb = ~n[2:0];
    wire [7:0] cmd = we ? 8'h38 : 8'heb;
    wire addr_t = tbl ? (n[3:0] >= 4'd9 && n[3:0] <= 4'd12)
                      : (n[3:0] >= 4'd10);
    reg [3:0] nib;
    always @* begin
        if (n[4:3] == 2'b00)
            nib = {4{cmd[cb]}};
        else if (!n[4] && n[3:0] < 4'd14)
            nib = addr_t ? anib : {3'b000, tbl && n[3:0] == 4'd8};
        else
            nib = tbl ? pnib : (n[0] ? wbyte[7:4] : wbyte[3:0]);
    end

    // also loaded during reset so the pins never float to X in simulation
    lz4_ffm #(4) ff_sd (.clk(clk), .en(load || !rst_n), .d(nib), .q(sd_out));

    // drive command, address and write data (cycles 0..13 = n 1..14)
    assign sd_oe = {4{act && (we || n <= 5'd14)}};

    // read data cycles k >= 20 (n >= 21), sampled one clock after SCK rises
    assign strobe = act && !we && ph == 2'd1 && n >= 5'd21;
    assign done   = gap && (n == 5'd3);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // start with a gap: one SCK pulse while CS_n is high
            act <= 1'b0;
            gap <= 1'b1;
            n <= 5'd0;
            ph <= 2'd0;
            psram_sck <= 1'b0;
            psram_cs_n <= 1'b1;
        end else if (act) begin
            ph <= ph[1] ? 2'd0 : ph + 2'd1;
            psram_sck <= !ph[1];
            if (ph[1]) begin
                n <= fin ? 5'd0 : n + 5'd1;
                if (fin) begin
                    act <= 1'b0;
                    gap <= 1'b1;
                end
            end
        end else if (gap) begin
            psram_cs_n <= 1'b1;
            psram_sck <= (n != 5'd0) && (n != 5'd3);
            n <= n + 5'd1;
            if (n == 5'd3) begin
                gap <= 1'b0;
                n <= 5'd0;
            end
        end else if (go) begin
            act <= 1'b1;
            psram_cs_n <= 1'b0;
            n <= 5'd1;
        end
    end
endmodule

`default_nettype wire
