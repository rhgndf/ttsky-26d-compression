`default_nettype none

// QPI PSRAM controller, SCK = clk/2.
//
// One SCK-cycle counter `n` sequences every transfer:
//   n = 0..1   command (0xEB read, 0x02 write)
//   n = 2..7   24-bit address, MSB nibble first
//   n = 8..13  read wait cycles (reads only)
//   then 2 (history byte) or 4 (hash-table entry) data nibbles.
// History byte a is at 0x00aaaa; hash entry h is two bytes at 0x1hhhh0, so no
// transfer ever crosses a 1 KiB page.  After reset the controller sends QPI
// 0xF5 (exit QPI) and SPI 0x35 (enter QPI) before asserting `ready`.
// Every transfer ends with one clock of CS_n hold, then CS_n high with an
// SCK pulse (two clocks high) before the next transfer.
module psram_qpi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rd_late,
    input  wire        req,
    input  wire        we,
    input  wire        tbl,
    input  wire [15:0] addr,
    input  wire [7:0]  wbyte,
    output reg         psram_sck,
    output reg         psram_cs_n,
    output reg  [3:0]  sd_out,
    output reg  [3:0]  sd_oe,
    output wire        ready,
    output wire        busy,
    output wire        strobe,
    output wire        done
);
    reg [1:0] stage;   // 0: init 0xF5, 1: init 0x35, 2: normal
    reg       act;     // CS_n low, clocking
    reg       gap;     // CS_n high, SCK high
    reg [4:0] n;

    assign ready = stage[1];
    assign busy  = act || gap || !stage[1];

    wire [4:0] dstart = we ? 5'd8 : 5'd14;
    wire       data   = stage[1] && (n >= dstart);
    // last SCK cycle of the transfer
    wire [4:0] lastn  = !stage[1] ? (stage[0] ? 5'd7 : 5'd1) :
                        (dstart + (tbl ? 5'd3 : 5'd1));
    assign strobe = act && data &&
                    ((we || rd_late) ? psram_sck : !psram_sck);
    assign done   = gap && stage[1] && (n == 5'd3);

    // address nibble i = n - 2; table addresses are shifted up one nibble
    wire [2:0] ai = n[2:0] - 3'd2 + {2'b00, tbl};
    reg  [3:0] anib;
    always @* begin
        case (ai)
            3'd1: anib = tbl ? 4'h1 : 4'h0;
            3'd2: anib = addr[15:12];
            3'd3: anib = addr[11:8];
            3'd4: anib = addr[7:4];
            3'd5: anib = addr[3:0];
            default: anib = 4'h0;
        endcase
    end

    always @* begin
        sd_out = 4'h0;
        sd_oe  = 4'h0;
        if (act) begin
            if (stage == 2'd0) begin
                sd_out = n[0] ? 4'h5 : 4'hf;
                sd_oe  = 4'hf;
            end else if (stage == 2'd1) begin
                // 0x35 = 0011_0101, MSB first on SD0
                sd_out = {3'b000, (n[1] & ~n[0] & ~n[2]) | (n[0] & (n[1] | n[2]))};
                sd_oe  = 4'h1;
            end else if (n[4:1] == 4'd0) begin
                sd_out = n[0] ? (we ? 4'h2 : 4'hb) : (we ? 4'h0 : 4'he);
                sd_oe  = 4'hf;
            end else if (n < 5'd8) begin
                sd_out = anib;
                sd_oe  = 4'hf;
            end else if (we) begin
                sd_out = n[0] ? wbyte[7:4] : wbyte[3:0];
                sd_oe  = 4'hf;
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stage <= 2'd0;
            act <= 1'b1;
            gap <= 1'b0;
            n <= 5'd0;
            psram_sck <= 1'b0;
            psram_cs_n <= 1'b0;
        end else if (act) begin
            psram_sck <= !psram_sck;
            if (psram_sck) begin
                if (n == lastn) begin
                    act <= 1'b0;
                    gap <= 1'b1;
                    n <= 5'd0;
                end else begin
                    n <= n + 5'd1;
                end
            end
        end else if (gap) begin
            // n=0: CS_n hold after the last SCK fall; n=1,2: SCK high
            psram_cs_n <= 1'b1;
            psram_sck <= (n != 5'd0) && (n != 5'd3);
            n <= n + 5'd1;
            if (n == 5'd3) begin
                gap <= 1'b0;
                n <= 5'd0;
                if (!stage[1]) begin
                    stage <= stage + 2'd1;
                    if (stage == 2'd0) begin
                        act <= 1'b1;
                        psram_cs_n <= 1'b0;
                    end
                end
            end
        end else if (req) begin
            act <= 1'b1;
            psram_cs_n <= 1'b0;
        end
    end
endmodule

`default_nettype wire
