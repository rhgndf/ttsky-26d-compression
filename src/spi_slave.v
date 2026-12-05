`default_nettype none

// Host SPI slave (mode 0, MSB first, 16 SCK rises per transaction).
// MOSI carries [cmd, data]; MISO returns [status, out_byte].
// The command byte is shifted into `cmd`; data bits of an accepted PUSH are
// shifted straight into `ibyte`, which the engine owns while in_full is set.
module spi_slave (
    input  wire       clk,
    input  wire       rst_n,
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
    reg [3:0] cnt;
    wire [7:0] cmd;
    reg st_in_ready, st_out_valid;

    wire sck_rise = sck_sync && !sck_prev;
    wire cs_fall  = cs_prev && !cs_sync;
    wire rise     = !cs_sync && sck_rise;
    wire cmd_edge = rise && (cnt == 4'd15);

    // After seven rises cmd[6:0] holds command bits 7..1.
    assign start   = rise && (cnt == 4'd7) && cmd[6] && psram_ready;
    assign mode    = cmd[5];
    assign push    = cmd_edge && !cmd[7] && cmd[0] && st_in_ready;
    assign end_job = cmd_edge && !cmd[7] && cmd[2] && st_in_ready;
    assign pop     = cmd_edge && !cmd[7] && cmd[1] && st_out_valid;

    // status = {4'b1010, error, done, out_valid, in_ready}
    wire [7:0] status = {4'b1010, error, done, st_out_valid, st_in_ready};
    wire [2:0] bit_i = ~cnt[2:0];
    assign miso = cnt[3] ? (st_out_valid & out_byte[bit_i]) : status[bit_i];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_meta <= 1'b0; sck_sync <= 1'b0; sck_prev <= 1'b0;
            mosi_meta <= 1'b0; mosi_sync <= 1'b0;
            cs_meta <= 1'b1; cs_sync <= 1'b1; cs_prev <= 1'b1;
            cnt <= 4'd0;
            st_in_ready <= 1'b0;
            st_out_valid <= 1'b0;
        end else begin
            sck_meta <= sck;  sck_sync <= sck_meta;  sck_prev <= sck_sync;
            mosi_meta <= mosi; mosi_sync <= mosi_meta;
            cs_meta <= cs_n;  cs_sync <= cs_meta;   cs_prev <= cs_sync;

            if (cs_fall) begin
                cnt <= 4'd0;
                st_in_ready <= in_ready;
                st_out_valid <= out_valid;
            end else if (cs_sync) begin
                cnt <= 4'd0;
            end else if (sck_rise && cnt != 4'd15) begin
                cnt <= cnt + 4'd1;
            end
        end
    end

    // Command bits shift in on rises 1-8; the 16th rise clears the command so
    // that further rises do nothing.  Data bits of an accepted PUSH go
    // straight into ibyte.
    wire last_rise = rise && (cnt == 4'd15);
    lz4_ffm #(8) ff_cmd (
        .clk(clk),
        .en((rise && !cnt[3]) || last_rise),
        .d(last_rise ? 8'd0 : {cmd[6:0], mosi_sync}),
        .q(cmd)
    );
    lz4_ffm #(8) ff_ib (
        .clk(clk),
        .en(rise && cnt[3] && cmd[0] && !cmd[7] && st_in_ready),
        .d({ibyte[6:0], mosi_sync}),
        .q(ibyte)
    );
endmodule

`default_nettype wire
