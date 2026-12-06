`default_nettype none

// QPI PSRAM controller (APS6404L in QPI mode), SCK = clk/3.
//
// Each SCK cycle k takes three clocks: SCK low while sd_out holds the nibble
// for cycle k (loaded at the previous falling edge), then SCK high for two
// clocks.  Read data is sampled one clock after the rising edge, in the
// middle of its valid window.
//
// When the first job starts after reset (the host waits out the PSRAM's
// 150 us power-up delay before that), the controller sends 0xF5 in QPI form
// (leave QPI mode; a chip still in SPI mode sees an incomplete command and
// ignores it), then 0x35 in SPI form on SD0 (enter QPI mode).  This works
// whatever mode an earlier run left the chip in.  Then all transfers are QPI:
//   cycle 0..1    command (0xEB read, 0x38 write)
//   cycle 2..7    24-bit address
//   cycle 8..13   read wait cycles (reads only)
//   then 2 (history byte) or 4 (hash-table entry) data nibbles.
// The engine's registers rotate by one nibble every clock and SCK cycles are
// three clocks long, so taking `anib` / `pnib` once per SCK cycle walks
// through their nibbles from most to least significant.  The engine starts
// each transfer on a fixed rotation phase so that:
//   history byte a  -> 0x00_aaaa
//   hash entry h    -> 0x1_hhhh_0  (two bytes, never crossing a page)
// Every transfer ends with one clock of CS_n hold, then four clocks with
// CS_n high before the next transfer can start.
module psram_quad (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       start,   // a job starts: set up QPI mode if not done yet
    input  wire       req,
    input  wire       we,
    input  wire       tbl,
    input  wire [3:0] anib,
    input  wire [3:0] pnib,
    input  wire [7:0] wbyte,
    output wire       psram_sck,
    output reg        psram_cs_n,
    output reg  [3:0] sd_out,
    output wire [3:0] sd_oe,
    output reg        busy,
    output reg        strobe,
    output reg        done
);
    reg       act;     // CS_n low, clocking
    reg [4:0] n;       // during SCK cycle k, n = k + 1; 24..27 in the gap
    reg [1:0] ph;      // clock within the SCK cycle: 00, 01, 11
    reg [1:0] init;    // 0: send 0xF5, 1: send 0x35, 2: QPI mode
    reg       started; // a job has started since reset: set up QPI mode
    reg       oe;      // driving SD: command, address, write data
    wire      ready = init[1];
    wire      gap = n[4] && n[3] && !act;  // CS_n high after the transfer

    assign psram_sck = ph[0];

    // registered: one clock late is harmless, the engine only waits on it
    always @(posedge clk)
        busy <= act || gap || !ready;

    always @(posedge clk or negedge rst_n)
        if (!rst_n)     started <= 1'b0;
        else if (start) started <= 1'b1;

    wire go = !act && !gap && (req || (!ready && started));

    // last cycle: 8 + data nibbles (2 history, 4 table), + 6 wait for reads;
    // the two setup commands have no address or data.  Registered: it is
    // used at the end of a cycle, and n is steady for the two clocks before.
    reg fin;
    always @(posedge clk)
        fin <= n == (!ready ? (init[0] ? 5'd8 : 5'd2) :
                     we     ? (tbl ? 5'd12 : 5'd10) : (tbl ? 5'd18 : 5'd16));

    // nibble for cycle k = n
    wire [7:0] cmd = !ready ? (init[0] ? 8'h35 : 8'hf5) : (we ? 8'h38 : 8'heb);
    wire addr_t = tbl ? (n[2:0] >= 3'd3 && n[2:0] <= 3'd6) : (n[2:0] >= 3'd4);
    reg [3:0] nib;
    always @* begin
        if (!ready && init[0])           // 0x35, one bit per cycle on SD0
            nib = {4{cmd[~n[2:0]]}};
        else if (n < 5'd2)               // command
            nib = n[0] ? cmd[3:0] : cmd[7:4];
        else if (n < 5'd8)               // address
            nib = addr_t ? anib : {3'b000, tbl && n[2:0] == 3'd2};
        else                             // write data
            nib = tbl ? pnib : (n[0] ? wbyte[7:4] : wbyte[3:0]);
    end

    assign sd_oe = {4{oe}};

    // read data cycles k >= 14 (n >= 15), sampled one clock after SCK rises
    // (ph == 01); registered from the clock before, which has the same n
    always @(posedge clk)
        strobe <= act && !we && ph == 2'd0 && n >= 5'd15;
    // last gap clock (n == 27), registered from the clock before
    always @(posedge clk)
        done <= gap && n == 5'd26;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            act <= 1'b0;
            n <= 5'd0;
            ph <= 2'd0;
            init <= 2'd0;
            psram_cs_n <= 1'b1;
            sd_out <= 4'd0;
            oe <= 1'b0;
        end else if (act) begin
            ph <= ph[1] ? 2'd0 : {ph[0], 1'b1};
            if (ph[1]) begin          // end of a cycle: next nibble
                sd_out <= nib;
                // drive command and address (cycles 0..7 = n 1..8) and write data
                oe <= !fin && (we || !ready || n < 5'd8);
                n <= fin ? 5'd24 : n + 5'd1;
                if (fin) begin
                    act <= 1'b0;
                    if (!ready)
                        init <= init + 2'd1;
                end
            end
        end else if (gap) begin
            psram_cs_n <= 1'b1;
            n <= done ? 5'd0 : n + 5'd1;
        end else if (go) begin
            sd_out <= nib;
            oe <= 1'b1;
            act <= 1'b1;
            psram_cs_n <= 1'b0;
            n <= 5'd1;
        end
    end
endmodule

`default_nettype wire
