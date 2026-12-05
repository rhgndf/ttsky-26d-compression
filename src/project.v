`default_nettype none

module tt_um_rhgndf_lz4 (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    wire rd_late;
    wire miso;
    wire start;
    wire mode;
    wire push;
    wire [7:0] ibyte;
    wire end_job;
    wire pop;
    wire in_ready;
    wire out_valid;
    wire done;
    wire error;
    wire [7:0] out_byte;
    wire ps_req;
    wire ps_we;
    wire ps_tbl;
    wire [3:0] ps_anib;
    wire ps_arot;
    wire [7:0] ps_wbyte;
    wire psram_ready;
    wire ps_busy;
    wire ps_done;
    wire ps_strobe;
    wire [3:0] sd_in;
    wire [3:0] sd_out;
    wire [3:0] sd_oe;
    wire psram_sck;
    wire psram_cs_n;
    wire _unused = &{
        ena,
        ui_in[7:4],
        uio_in[7],
        uio_in[6],
        uio_in[3],
        uio_in[0],
        1'b0
    };

    assign sd_in = {uio_in[5], uio_in[4], uio_in[2], uio_in[1]};
    assign uio_out = {
        1'b1,
        psram_cs_n,
        sd_out[3],
        sd_out[2],
        psram_sck,
        sd_out[1],
        sd_out[0],
        1'b1
    };
    assign uio_oe = {
        1'b1,
        1'b1,
        sd_oe[3],
        sd_oe[2],
        1'b1,
        sd_oe[1],
        sd_oe[0],
        1'b1
    };
    assign uo_out = {3'b000, error, done, out_valid, in_ready, miso};

    // PSRAM read-sample select, captured while reset is held
    lz4_ffm #(1) ff_rd_late (.clk(clk), .en(!rst_n), .d(ui_in[3]), .q(rd_late));

    spi_slave spi (
        .clk(clk),
        .sck(ui_in[0]),
        .mosi(ui_in[1]),
        .cs_n(ui_in[2]),
        .in_ready(in_ready),
        .out_valid(out_valid),
        .done(done),
        .error(error),
        .out_byte(out_byte),
        .psram_ready(psram_ready),
        .miso(miso),
        .start(start),
        .mode(mode),
        .push(push),
        .ibyte(ibyte),
        .end_job(end_job),
        .pop(pop)
    );

    psram_qpi psram (
        .clk(clk),
        .rst_n(rst_n),
        .rd_late(rd_late),
        .req(ps_req),
        .we(ps_we),
        .tbl(ps_tbl),
        .anib(ps_anib),
        .wbyte(ps_wbyte),
        .psram_sck(psram_sck),
        .psram_cs_n(psram_cs_n),
        .sd_out(sd_out),
        .sd_oe(sd_oe),
        .ready(psram_ready),
        .busy(ps_busy),
        .arot(ps_arot),
        .strobe(ps_strobe),
        .done(ps_done)
    );

    lz4_engine engine (
        .clk(clk),
        .rst_n(rst_n),
        .start(start),
        .mode(mode),
        .push(push),
        .ibyte(ibyte),
        .end_job(end_job),
        .pop(pop),
        .ps_busy(ps_busy),
        .ps_done(ps_done),
        .ps_strobe(ps_strobe),
        .ps_arot(ps_arot),
        .ps_sd_in(sd_in),
        .ps_req(ps_req),
        .ps_we(ps_we),
        .ps_tbl(ps_tbl),
        .ps_anib(ps_anib),
        .ps_wbyte(ps_wbyte),
        .in_ready(in_ready),
        .out_valid(out_valid),
        .done(done),
        .error(error),
        .out_byte(out_byte)
    );

endmodule

`default_nettype wire
