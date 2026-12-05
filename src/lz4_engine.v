`default_nettype none

// Nibble-serial LZ4 block codec.
//
// All 16-bit registers (W, P, Q, E, A, T) are 4-nibble rings that rotate
// right by one nibble on every clock; the free-running phase counter nc says
// which nibble is at the bottom.  The rings share one 4-bit ALU: an ALU op
// starts at nc == 0 and lasts four clocks, the destination ring takes the
// ALU result in its top nibble, and flags (carry, zero) are valid on the
// last clock (nc == 3).  PSRAM transfers happen in "transaction" states and
// start on a fixed phase so that the PSRAM controller, which takes one
// nibble every three clocks, walks through the address and data nibbles in
// order.
//
// Compression: W = bytes received (history 0..W-1), P = current position,
// A = anchor (first pending literal), Q = end of the loaded window or of the
// match being extended, E = hash-table candidate and then match offset,
// T = scratch and PSRAM address.  cur holds the 4-byte window at P; it is
// also the compare reference, and its top byte is the output byte.
// Decompression: W = output position, P = literal / match count,
// A = token match nibble, E = match offset.
module lz4_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        start,
    input  wire        mode,
    input  wire        push,
    input  wire [7:0]  ibyte,
    input  wire        end_job,
    input  wire        pop,
    input  wire        ps_busy,
    input  wire        ps_done,
    input  wire        ps_strobe,
    input  wire [3:0]  ps_sd_in,
    output wire        ps_req,
    output wire        ps_we,
    output wire        ps_tbl,
    output wire [3:0]  ps_anib,
    output wire [3:0]  ps_pnib,
    output wire [7:0]  ps_wbyte,
    output wire        in_ready,
    output reg         out_valid,
    output wire        done,
    output reg         error,
    output wire [7:0]  out_byte
);
    localparam [5:0]
        IDLE = 6'd0,
        CLR = 6'd1,
        CHK1 = 6'd2,
        CHK2 = 6'd3,
        ADVP = 6'd4,
        SETPT = 6'd5,
        RD1 = 6'd6,
        RD2 = 6'd7,
        QPT = 6'd8,
        HASH = 6'd9,
        HASH2 = 6'd10,
        TRD = 6'd11,
        TWR = 6'd12,
        CC1 = 6'd13,
        CC2 = 6'd14,
        CMP1 = 6'd15,
        CMP2 = 6'd16,
        ALIGN = 6'd17,
        MATCH = 6'd18,
        PTQ = 6'd19,
        FIN = 6'd20,
        E1 = 6'd21,
        E2 = 6'd22,
        E3 = 6'd23,
        E4 = 6'd24,
        E5 = 6'd25,
        E6 = 6'd26,
        L0 = 6'd27,
        L1 = 6'd28,
        L3 = 6'd29,
        L4 = 6'd30,
        O1 = 6'd31,
        O2 = 6'd32,
        M1 = 6'd33,
        M2 = 6'd34,
        X1 = 6'd35,
        X2 = 6'd36,
        X3 = 6'd37,
        F1 = 6'd38,
        F2 = 6'd39,
        DT = 6'd40,
        DT1 = 6'd41,
        DT2 = 6'd42,
        DLX = 6'd43,
        DL = 6'd44,
        WIN1 = 6'd45,
        WIN2 = 6'd46,
        WIN3 = 6'd47,
        DW4 = 6'd48,
        DA = 6'd49,
        DA1 = 6'd50,
        DA2 = 6'd51,
        DA3 = 6'd52,
        DM = 6'd53,
        DMX = 6'd54,
        DC1 = 6'd55,
        DONE = 6'd56;

    // ALU operand / destination codes
    localparam [2:0] AZ = 3'd0, AW = 3'd1, AP = 3'd2, AQ = 3'd3,
                     AE = 3'd4, AA = 3'd5, AT = 3'd6;
    localparam [2:0] BZ = 3'd0, BP = 3'd1, BQ = 3'd2, BE = 3'd3,
                     BA = 3'd4, BK = 3'd5, BI = 3'd6, BIX = 3'd7;
    localparam [2:0] DN = 3'd0, DW = 3'd1, DP = 3'd2, DQ = 3'd3,
                     DE = 3'd4, DA_ = 3'd5, DT_ = 3'd6, DALL = 3'd7;
    // search context
    localparam [1:0] C_LOAD = 2'd0, C_ADV = 2'd1, C_EXT = 2'd2, C_DEC = 2'd3;

    reg [5:0]  state;
    reg [1:0]  nc;
    reg [1:0]  bc;
    reg [1:0]  ctx;
    reg  [15:0] W, P, Q, E, A, T;
    wire [31:0] cur;
    wire        cy, zacc;
    reg        in_full, end_flag;
    reg        ok, has_match, ll_long, ml_long, mx, dcopy;
    reg        opr;       // ALU op in progress (nc = 1..3)

    wire eof  = end_flag && !in_full;
    wire last = (nc == 2'd3);

    // ---------------- per-state control ----------------
    reg       alu_st;      // state performs an ALU op
    reg       txn;         // state performs a PSRAM transaction
    reg       we_c, tbl_c;
    reg [2:0] asel, bsel, dsel;
    reg       sub;
    reg [7:0] kconst;
    reg       need_ob, need_ib;
    reg [1:0] ob_mode;     // 0 none, 1 low byte (nc0,1), 2 high byte (nc2,3), 3 nc0 only
    reg       ob_sat;
    reg       ob_zero;

    always @* begin
        alu_st = 1'b0; txn = 1'b0; we_c = 1'b0; tbl_c = 1'b0;
        asel = AZ; bsel = BZ; dsel = DN; sub = 1'b0; kconst = 8'd1;
        need_ob = 1'b0; need_ib = 1'b0; ob_mode = 2'd0; ob_sat = 1'b0;
        ob_zero = 1'b0;
        case (state)
            CLR:   begin alu_st = 1; dsel = DALL; end
            CHK1:  begin alu_st = 1; asel = AW; bsel = BQ; sub = 1; dsel = DT_; end
            CHK2:  begin alu_st = 1; asel = AT; bsel = BK; sub = 1;
                         kconst = (ctx == C_LOAD) ? 8'd12 : 8'd9; end
            WIN1:  begin alu_st = 1; asel = AW; dsel = DT_; end
            WIN2:  begin txn = 1; we_c = 1; end
            WIN3:  begin alu_st = 1; asel = AW; bsel = BK; dsel = DW; end
            ADVP:  begin alu_st = 1; asel = AP; bsel = BK; dsel = DP; end
            SETPT: begin alu_st = 1; asel = AQ; dsel = DT_;
                         if (ctx == C_EXT) begin bsel = BE; sub = 1; end end
            RD1:   begin txn = 1; need_ob = 1; end
            RD2:   begin alu_st = 1; asel = AT; bsel = BK; dsel = DT_; end
            QPT:   begin alu_st = 1; asel = AT; dsel = DQ; end
            PTQ:   begin alu_st = 1; asel = AQ; dsel = DT_; end
            HASH:  begin alu_st = 1; dsel = DT_; end
            HASH2: begin alu_st = 1; end
            TRD:   begin txn = 1; tbl_c = 1; end
            TWR:   begin txn = 1; tbl_c = 1; we_c = 1; end
            CC1:   begin alu_st = 1; asel = AE; bsel = BP; sub = 1; end
            CC2:   begin alu_st = 1; asel = AE; dsel = DT_; end
            CMP1:  begin txn = 1; end
            CMP2:  begin alu_st = 1; asel = AT; bsel = BK;
                         dsel = ok ? DT_ : DN; end
            MATCH: begin alu_st = 1; asel = AP; bsel = BE; sub = 1; dsel = DE; end
            ALIGN: begin alu_st = 1; end
            FIN:   begin alu_st = 1; asel = AW; dsel = DP; end
            E1, M1:begin alu_st = 1; asel = AQ; bsel = BP; sub = 1; dsel = DT_; end
            E2, M2:begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd19;
                         sub = 1; dsel = DT_; end
            E3:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd15;
                         need_ob = 1; ob_mode = 2'd3; ob_sat = ml_long;
                         ob_zero = !has_match; end
            E4:    begin alu_st = 1; asel = AP; bsel = BA; sub = 1; dsel = DT_; end
            E5:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd15;
                         sub = 1; dsel = DT_; end
            E6:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd15;
                         ob_mode = 2'd3; ob_sat = ll_long; end
            X1:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd255;
                         sub = 1; end
            X2:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd255;
                         sub = 1; dsel = DT_; need_ob = 1; ob_mode = 2'd1;
                         ob_sat = 1; end
            X3:    begin alu_st = 1; asel = AT; need_ob = 1; ob_mode = 2'd1; end
            L0:    begin alu_st = 1; asel = AA; dsel = DT_; end
            L1:    begin alu_st = 1; asel = AT; bsel = BP; sub = 1; end
            L3:    begin txn = 1; need_ob = 1; end
            L4:    begin alu_st = 1; asel = AT; bsel = BK; dsel = DT_; end
            O1:    begin alu_st = 1; asel = AE; need_ob = 1; ob_mode = 2'd1; end
            O2:    begin alu_st = 1; asel = AE; need_ob = 1; ob_mode = 2'd2; end
            F1:    begin alu_st = 1; asel = AQ; dsel = DP; end
            F2:    begin alu_st = 1; asel = AQ; dsel = DA_; end
            DT1:   begin alu_st = 1; bsel = BIX; dsel = DA_; end
            DT2:   begin alu_st = 1; bsel = BIX; dsel = DP; end
            DLX, DMX:
                   begin alu_st = 1; asel = AP; bsel = BI; dsel = DP;
                         need_ib = 1; end
            DL:    begin alu_st = 1; bsel = BI; need_ib = 1; need_ob = 1;
                         ob_mode = 2'd1; end
            DW4:   begin alu_st = 1; asel = AP; bsel = BK; sub = 1; dsel = DP; end
            DA1:   begin alu_st = 1; bsel = BI; dsel = DE; end
            DA2:   begin alu_st = 1; asel = AE; bsel = BIX; dsel = DE;
                         need_ib = 1; end
            DA3:   begin alu_st = 1; asel = AW; bsel = BE; sub = 1; end
            DM:    begin alu_st = 1; asel = AA; bsel = BK; kconst = 8'd4;
                         dsel = DP; end
            DC1:   begin alu_st = 1; asel = AW; bsel = BE; sub = 1; dsel = DT_; end
            default: begin end
        endcase
    end

    // ---------------- ALU ----------------
    reg [3:0] a_n, b_n;
    always @* begin
        case (asel)
            AW: a_n = W[3:0];
            AP: a_n = P[3:0];
            AQ: a_n = Q[3:0];
            AE: a_n = E[3:0];
            AA: a_n = A[3:0];
            AT: a_n = T[3:0];
            default: a_n = 4'd0;
        endcase
        case (bsel)
            BP: b_n = P[3:0];
            BQ: b_n = Q[3:0];
            BE: b_n = E[3:0];
            BA: b_n = A[3:0];
            BK: b_n = nc[1] ? 4'd0 : (nc[0] ? kconst[7:4] : kconst[3:0]);
            // ibyte as a 16-bit value
            BI: b_n = nc[1] ? 4'd0 : (nc[0] ? ibyte[7:4] : ibyte[3:0]);
            // DT1: low token nibble; DT2: high token nibble; DA2: ibyte << 8
            BIX: b_n = (state == DA2) ?
                       (nc[1] ? (nc[0] ? ibyte[7:4] : ibyte[3:0]) : 4'd0) :
                       ((nc == 2'd0) ? ((state == DT2) ? ibyte[7:4] : ibyte[3:0])
                                     : 4'd0);
            default: b_n = 4'd0;
        endcase
    end

    wire       cin = (nc == 2'd0) ? sub : cy;
    wire [4:0] sum = {1'b0, a_n} + {1'b0, b_n ^ {4{sub}}} + {4'd0, cin};
    wire [3:0] res = sum[3:0];
    wire       cout = sum[4];
    wire       zero = ((nc == 2'd0) ? 1'b1 : zacc) && (res == 4'd0);

    // Serial hash nibble: cur has been rotated right by 4*nc bits.
    wire [3:0] hmask = nc[1] ? (nc[0] ? 4'b0000 : 4'b0111) : 4'b1111;
    wire [3:0] hnib  = cur[3:0] ^ cur[10:7] ^ cur[16:13] ^ (cur[24:21] & hmask);

    // ---------------- stall / run ----------------
    wire stall = (need_ob && out_valid) || (need_ib && !in_full) ||
                 ((state == CLR) && ps_busy);
    // an op starts only on nc == 0 and then runs for the whole rotation
    wire run   = (nc == 2'd0) ? (alu_st && !stall) : opr;
    wire tstrobe = ps_strobe && txn && tbl_c;

    // history transfers start at nc == 2, table transfers at nc == 1
    assign ps_req   = txn && !(need_ob && out_valid) && nc == {1'b0, !tbl_c};
    assign ps_we    = we_c;
    assign ps_tbl   = tbl_c;
    assign ps_anib  = T[3:0];
    assign ps_pnib  = P[3:0];
    assign ps_wbyte = (ctx == C_DEC) ? out_byte : ibyte;

    assign in_ready = (state != IDLE) && (state != DONE) && !in_full && !end_flag;
    assign done     = (state == DONE) && !out_valid;

    wire [3:0] dres = (state == HASH) ? hnib : res;
    wire d_all = (dsel == DALL);

    // OB serial input
    wire ob_alu = run && (
        (ob_mode == 2'd1 && !nc[1]) ||
        (ob_mode == 2'd2 &&  nc[1]) ||
        (ob_mode == 2'd3 && nc == 2'd0));
    wire [3:0] ob_in = ob_sat ? 4'hf : (ob_zero ? 4'h0 : res);
    wire ob_rd = ps_strobe && txn && !tbl_c && !we_c && (state != CMP1);
    wire cur_sh = ob_rd || ob_alu || (ps_strobe && state == CMP1) ||
                  (run && (state == HASH || state == HASH2 ||
                           (state == ALIGN && !nc[1])));
    wire [3:0] cur_top = ob_rd ? ps_sd_in : (ob_alu ? ob_in : cur[3:0]);
    assign out_byte = cur[31:24];

    // next state helpers
    wire ib_ff = (ibyte == 8'hff);

    // ring top-nibble inputs
    wire [3:0] w_top = (run && (dsel == DW  || d_all)) ? dres : W[3:0];
    wire [3:0] p_top = (run && (dsel == DP  || d_all)) ? dres : P[3:0];
    wire [3:0] q_top = (run && (dsel == DQ  || d_all)) ? dres : Q[3:0];
    wire [3:0] e_top = (run && (dsel == DE  || d_all)) ? dres :
                       (tstrobe && !we_c) ? ps_sd_in : E[3:0];
    wire [3:0] a_top = (run && (dsel == DA_ || d_all)) ? dres : A[3:0];
    wire [3:0] t_top = (run && (dsel == DT_ || d_all)) ? dres : T[3:0];

    always @(posedge clk) begin
        W <= {w_top, W[15:4]};
        P <= {p_top, P[15:4]};
        Q <= {q_top, Q[15:4]};
        E <= {e_top, E[15:4]};
        A <= {a_top, A[15:4]};
        T <= {t_top, T[15:4]};
    end
    // cur doubles as the output byte register: out_byte = cur[31:24].
    // Window loads, compares and the hash only run while out_valid is 0.
    lz4_ffm #(32) ff_cur (.clk(clk), .en(cur_sh), .d({cur_top, cur[31:4]}),
                          .q(cur));
    lz4_ffm #(2) ff_fl (.clk(clk), .en(run), .d({cout, zero}), .q({cy, zacc}));

    // ---------------- sequencer ----------------
    // Default successor is state + 1; `br` selects an explicit target.
    wire wait_st = (state == DT) || (state == DA);
    wire step = alu_st ? (run && last) :
                txn    ? ps_done :
                wait_st && (eof || in_full);
    reg       br;
    reg [5:0] tgt;
    reg       err;
    always @* begin
        br = 1'b0; tgt = CHK1; err = 1'b0;
        case (state)
            CLR:   if (ctx == C_DEC) begin br = 1; tgt = DT; end
            CHK1:  if (in_full) begin br = 1; tgt = WIN1; end
            CHK2:  begin br = 1;
                       if (cout) tgt = (ctx == C_ADV) ? ADVP : SETPT;
                       else if (eof) tgt = (ctx == C_EXT) ? E1 : FIN;
                       else tgt = CHK1;
                   end
            WIN3:  begin err = cout; if (ctx != C_DEC) br = 1; end
            RD2:   if (bc != 2'd3) begin br = 1; tgt = RD1; end
                   else if (ctx == C_EXT) begin br = 1; tgt = PTQ; end
            QPT:   if (ctx == C_EXT) begin br = 1; tgt = ok ? CHK1 : E1; end
            CC1:   if (cout) br = 1;
            CMP2:  begin br = 1;
                       if (ctx == C_EXT) tgt = (ok && bc != 2'd3) ? CMP1 : QPT;
                       else if (!ok) tgt = (bc == 2'd3) ? CHK1 : ALIGN;
                       else tgt = (bc == 2'd3) ? MATCH : CMP1;
                   end
            ALIGN: begin br = 1; tgt = (bc == 2'd3) ? CHK1 : ALIGN; end
            MATCH: br = 1;
            PTQ:   begin br = 1; tgt = CMP1; end
            E6:    if (ll_long) begin br = 1; tgt = X1; end
            L1:    if (zero) begin br = 1; tgt = has_match ? O1 : DONE; end
            L3:    if (ctx == C_DEC) begin br = 1; tgt = WIN1; end
            L4:    begin br = 1; tgt = L1; end
            O2:    if (!ml_long) begin br = 1; tgt = F1; end
            X1:    if (!cout) begin br = 1; tgt = X3; end
            X2:    begin br = 1; tgt = X1; end
            X3:    begin br = 1; tgt = mx ? F1 : L0; end
            F2:    br = 1;
            DT:    if (eof) begin br = 1; tgt = DONE; end
            DT2:   begin br = 1;
                       tgt = zero ? DA : ((ibyte[7:4] == 4'hf) ? DLX : DL);
                   end
            DLX:   begin err = eof || cout; br = 1; tgt = ib_ff ? DLX : DL; end
            DL:    err = eof;
            DW4:   begin br = 1;
                       tgt = zero ? (dcopy ? DT : DA) : (dcopy ? DC1 : DL);
                   end
            DA:    if (eof) begin br = 1; tgt = DONE; end
            DA2:   err = eof || zero;
            DA3:   err = !cout;
            // at nc == 3 the rings have rotated by three nibbles, so the
            // token's match nibble (A nibble 0) sits in A[7:4]
            DM:    if (A[7:4] != 4'hf) begin br = 1; tgt = DC1; end
            DMX:   begin err = eof || cout; if (ib_ff) br = 1; tgt = DMX; end
            DC1:   begin br = 1; tgt = L3; end
            default: begin end
        endcase
    end
    // eof while waiting for a byte that must arrive is an error immediately
    wire err_now = err && (step || (need_ib && eof));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            nc <= 2'd0; opr <= 1'b0;
            in_full <= 1'b0; end_flag <= 1'b0; out_valid <= 1'b0;
            error <= 1'b0;
        end else if (start) begin
            state <= CLR; nc <= nc + 2'd1; opr <= 1'b0;
            in_full <= 1'b0; end_flag <= 1'b0; out_valid <= 1'b0;
            error <= 1'b0;
        end else begin
            if (end_job) end_flag <= 1'b1;
            if (pop) out_valid <= 1'b0;
            nc <= nc + 2'd1;
            opr <= run && !last;

            if (err_now) begin
                error <= 1'b1;
                state <= DONE;
            end else if (step) begin
                state <= br ? tgt : state + 6'd1;
                case (state)
                    DT2, DLX, DMX, DL, DA1, DA2: in_full <= 1'b0;
                    WIN3: if (ctx != C_DEC) in_full <= 1'b0;
                    default: begin end
                endcase
                case (state)
                    E6, X2, X3, L3, O1, O2, DL: out_valid <= 1'b1;
                    default: begin end
                endcase
            end

            if (push) in_full <= 1'b1;
        end
    end

    // Job flags need no reset: each is written before it is read.
    always @(posedge clk) begin
        if (start) begin
            ctx <= mode ? C_DEC : C_LOAD;
            has_match <= 1'b0;
            mx <= 1'b0;
        end else begin
            if (ps_strobe && state == CMP1 && ps_sd_in != cur[3:0]) ok <= 1'b0;
            if (step && !err_now) begin
                case (state)
                    SETPT: bc <= (ctx == C_ADV) ? 2'd3 : 2'd0;
                    RD2, CMP2, ALIGN: bc <= bc + 2'd1;
                    PTQ, CC2: begin bc <= 2'd0; ok <= 1'b1; end
                    default: begin end
                endcase
                case (state)
                    CC1: ctx <= C_ADV;
                    MATCH: begin ctx <= C_EXT; has_match <= 1'b1; end
                    F2: begin ctx <= C_LOAD; has_match <= 1'b0; mx <= 1'b0; end
                    FIN: has_match <= 1'b0;
                    E2: ml_long <= cout && has_match;
                    E5: ll_long <= cout;
                    M1: mx <= 1'b1;
                    DT2: dcopy <= 1'b0;
                    DM: dcopy <= 1'b1;
                    default: begin end
                endcase
            end
        end
    end
endmodule

`default_nettype wire
