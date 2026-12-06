`default_nettype none

// Host SPI slave (mode 0, MSB first, 16 SCK rises per transaction).
// MOSI carries [cmd, data]; MISO returns [status, out_byte].
//
// The used command bits are captured as they arrive: START (bit 7) and MODE
// (bit 6) on rises 1-2, END/POP/PUSH (bits 2-0) on rises 6-8.  START acts one
// clock after the 8th rise, the others on the 16th; the rise counter
// saturates at 16 so further rises do nothing.  Data bits of an accepted PUSH
// are shifted straight into `ibyte`, which the engine owns while in_full is
// set.
//
// No flip-flop here needs a reset: the synchronizers follow the pins while
// rst_n is low, and the counter clears whenever CS_n is high.  MOSI is not
// synchronized: it is sampled two clocks after SCK rises, while the host
// holds it stable for the whole SCK high time.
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
    output wire       miso,
    output reg        start,
    output wire       mode,
    output wire       push,
    output reg  [7:0] ibyte,
    output wire       end_job,
    output wire       pop
);
    reg sck_meta, sck_sync, sck_prev;
    reg cs_meta, cs_sync;
    reg [4:0] cnt;
    reg st_in_ready, st_out_valid;
    reg c_start, c_mode, c_end, c_pop, c_push;

    wire sck_rise = sck_sync && !sck_prev;
    wire rise     = !cs_sync && sck_rise && !cnt[4];
    wire cmd_edge = rise && (cnt[3:0] == 4'd15) && !c_start;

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
        cs_meta <= cs_n;  cs_sync <= cs_meta;

        // registered: the engine's whole state register depends on it
        start <= rise && (cnt[3:0] == 4'd7) && c_start;

        if (cs_sync)
            cnt <= 5'd0;
        else if (rise)
            cnt <= cnt + 5'd1;
        if (cs_sync) begin
            st_in_ready <= in_ready;
            st_out_valid <= out_valid;
        end

        // command bits shift through c_start/c_mode, then c_end/c_pop/c_push
        if (rise && cnt[3:1] == 3'd0)
            {c_start, c_mode} <= {cnt[0] ? c_start : mosi, mosi};
        if (rise && cnt[3:0] >= 4'd5 && cnt[3:0] <= 4'd7)
            {c_end, c_pop, c_push} <= {c_pop, c_push, mosi};
        if (rise && cnt[3] && c_push && !c_start && st_in_ready)
            ibyte <= {ibyte[6:0], mosi};
    end
endmodule

`default_nettype wire
