`default_nettype none

// Host SPI slave (mode 0, MSB first, 16 SCK rises per transaction).
// MOSI carries [cmd, data]; MISO returns [status, out_byte].
//
// The used command bits are captured as they arrive: START (bit 7) and MODE
// (bit 6) on rises 1-2, END/POP/PUSH (bits 2-0) on rises 6-8.  START acts on
// the 8th rise, the others on the 16th; the rise counter saturates at 16 so
// further rises do nothing.  Data bits of an accepted PUSH are shifted
// straight into `ibyte`, which the engine owns while in_full is set.
//
// No flip-flop here needs a reset: the synchronizers follow the pins while
// rst_n is low, and the counter clears whenever CS_n is high.
module spi_slave (
    input  wire       clk,
    input  wire       sck,
    input  wire       mosi,
    input  wire       cs_n,
    input  wire       in_ready,
    input  wire       out_valid,
    input  wire       done,
    input  wire       error,
    input  wire [7:0] out_byte,
    input  wire       psram_ready,
    output wire       miso,
    output wire       start,
    output wire       mode,
    output wire       push,
    output wire [7:0] ibyte,
    output wire       end_job,
    output wire       pop
);
    reg sck_meta, sck_sync, sck_prev;
    reg mosi_meta, mosi_sync;
    reg cs_meta, cs_sync, cs_prev;
    reg [4:0] cnt;
    reg st_in_ready, st_out_valid;
    wire c_start, c_mode, c_end, c_pop, c_push;

    wire sck_rise = sck_sync && !sck_prev;
    wire cs_fall  = cs_prev && !cs_sync;
    wire rise     = !cs_sync && sck_rise && !cnt[4];
    wire cmd_edge = rise && (cnt[3:0] == 4'd15) && !c_start;

    assign start   = rise && (cnt[3:0] == 4'd7) && c_start && psram_ready;
    assign mode    = c_mode;
    assign push    = cmd_edge && c_push && st_in_ready;
    assign end_job = cmd_edge && c_end && st_in_ready;
    assign pop     = cmd_edge && c_pop && st_out_valid;

    // status = {4'b1010, error, done, out_valid, in_ready}
    wire [7:0] status = {4'b1010, error, done, st_out_valid, st_in_ready};
    wire [2:0] bit_i = ~cnt[2:0];
    assign miso = cnt[3] ? (st_out_valid & out_byte[bit_i]) : status[bit_i];

    always @(posedge clk) begin
        sck_meta <= sck;  sck_sync <= sck_meta;  sck_prev <= sck_sync;
        mosi_meta <= mosi; mosi_sync <= mosi_meta;
        cs_meta <= cs_n;  cs_sync <= cs_meta;   cs_prev <= cs_sync;

        if (cs_sync)
            cnt <= 5'd0;
        else if (rise)
            cnt <= cnt + 5'd1;
        if (cs_fall) begin
            st_in_ready <= in_ready;
            st_out_valid <= out_valid;
        end
    end

    lz4_ffm #(2) ff_c76 (
        .clk(clk), .en(rise && cnt[3:1] == 3'd0),
        .d({cnt[0] ? c_start : mosi_sync, mosi_sync}), .q({c_start, c_mode})
    );
    lz4_ffm #(3) ff_c20 (
        .clk(clk), .en(rise && cnt[3:0] >= 4'd5 && cnt[3:0] <= 4'd7),
        .d({c_pop, c_push, mosi_sync}), .q({c_end, c_pop, c_push})
    );
    lz4_ffm #(8) ff_ib (
        .clk(clk),
        .en(rise && cnt[3] && c_push && !c_start && st_in_ready),
        .d({ibyte[6:0], mosi_sync}),
        .q(ibyte)
    );
endmodule

`default_nettype wire
