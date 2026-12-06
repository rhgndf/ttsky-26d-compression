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
    // One-hot sequencer: state X is st[X].  States are numbered in their
    // default order (the successor of X is X + 1).
    localparam integer
        IDLE = 0, CLR = 1, CHK1 = 2, CHK2 = 3, ADVP = 4, SETPT = 5, RD1 = 6,
        RD2 = 7, QPT = 8, HASH = 9, HASH2 = 10, TRD = 11, TWR = 12, CC1 = 13,
        CC2 = 14, CMP1 = 15, CMP2 = 16, ALIGN = 17, MATCH = 18, PTQ = 19,
        FIN = 20, E1 = 21, E2 = 22, E3 = 23, E4 = 24, E5 = 25, E6 = 26,
        L0 = 27, L1 = 28, L2 = 29, L3 = 30, O1 = 31, O2 = 32, M1 = 33,
        M2 = 34, X1 = 35, X2 = 36, X3 = 37, F1 = 38, F2 = 39, DT = 40,
        DT1 = 41, DT2 = 42, DLX = 43, DL = 44, WIN1 = 45, WIN2 = 46,
        WIN3 = 47, WIN4 = 48, DA = 49, DA1 = 50, DA2 = 51, DA3 = 52, DM = 53,
        DMX = 54, DC = 55, DONE = 56;
    localparam integer NS = 57;
    localparam [NS-1:0] ONE = 1;
    function [NS-1:0] oh(input integer i);
        oh = ONE << i;
    endfunction

    // ALU operand / destination selects, one bit per ring
    localparam [5:0] AZ = 6'b000000, AW = 6'b000001, AP = 6'b000010,
                     AQ = 6'b000100, AE = 6'b001000, AA = 6'b010000,
                     AT = 6'b100000;
    localparam [4:0] BZ = 5'b00000, BP = 5'b00001, BQ = 5'b00010,
                     BE = 5'b00100, BA = 5'b01000, BK = 5'b10000;
    localparam [5:0] DN = 6'b000000, DW = 6'b000001, DP = 6'b000010,
                     DQ = 6'b000100, DE = 6'b001000, DA_ = 6'b010000,
                     DT_ = 6'b100000, DALL = 6'b111111;
    // search context
    localparam [1:0] C_LOAD = 2'd0, C_ADV = 2'd1, C_EXT = 2'd2, C_DEC = 2'd3;

    (* fsm_encoding = "none" *)
    reg  [NS-1:0] st;
    reg [1:0]  nc;
    reg [1:0]  bc;
    (* fsm_encoding = "none" *)  // keep 2 bits; FSM recoding adds flops
    reg [1:0]  ctx;
    reg  [15:0] W, P, Q, E, A, T;
    reg  [31:0] cur;
    reg         cy, zacc;
    reg        in_full, end_flag;
    reg        ok, ll_long, ml_long, dcopy;
    reg        opr;       // ALU op in progress (nc = 1..3)

    wire eof  = end_flag && !in_full;
    wire has_match = (ctx == C_EXT);  // match found: extending or emitting it
    wire last = (nc == 2'd3);

    // ---------------- per-state control ----------------
    // Decoded from the one-hot state: each signal is an OR of state bits.
    reg       alu_st;      // state performs an ALU op
    reg       txn;         // state performs a PSRAM transaction
    reg       we_c, tbl_c;
    reg [5:0] asel, dsel;
    reg [4:0] bsel;
    reg       sub;
    reg [7:0] kconst;
    reg       khi;         // BK byte goes in nibbles 2,3
    reg       need_ob, need_ib;
    reg [1:0] ob_mode;     // 0 none, 1 low byte (nc0,1), 2 high byte (nc2,3), 3 nc0 only
    reg       ob_sat;
    reg       ob_zero;

    always @* begin
        alu_st = 1'b0; txn = 1'b0; we_c = 1'b0; tbl_c = 1'b0;
        asel = AZ; bsel = BZ; dsel = DN; sub = 1'b0; kconst = 8'd1; khi = 1'b0;
        need_ob = 1'b0; need_ib = 1'b0; ob_mode = 2'd0; ob_sat = 1'b0;
        ob_zero = 1'b0;
        (* parallel_case *) case (1'b1)
            st[CLR]:   begin alu_st = 1; dsel = DALL; end
            st[CHK1]:  begin alu_st = 1; asel = AW; bsel = BQ; sub = 1; dsel = DT_; end
            st[CHK2]:  begin alu_st = 1; asel = AT; bsel = BK; sub = 1;
                         kconst = (ctx == C_LOAD) ? 8'd12 : 8'd9; end
            st[WIN1]:  begin alu_st = 1; asel = AW; dsel = DT_; end
            st[WIN2]:  begin txn = 1; we_c = 1; end
            st[WIN3]:  begin alu_st = 1; asel = AW; bsel = BK; dsel = DW; end
            st[ADVP]:  begin alu_st = 1; asel = AP; bsel = BK; dsel = DP; end
            st[SETPT]: begin alu_st = 1; asel = AQ; dsel = DT_;
                         if (has_match) begin bsel = BE; sub = 1; end end
            st[RD1]:   begin txn = 1; need_ob = 1; end
            st[RD2]:   begin alu_st = 1; asel = AT; bsel = BK; dsel = DT_; end
            st[QPT]:   begin alu_st = 1; asel = AT; dsel = DQ; end
            st[PTQ]:   begin alu_st = 1; asel = AQ; dsel = DT_; end
            st[HASH]:  begin alu_st = 1; dsel = DT_; end
            st[HASH2]: begin alu_st = 1; end  // cur: 8 shifts in all, a full turn
            st[TRD]:   begin txn = 1; tbl_c = 1; end
            st[TWR]:   begin txn = 1; tbl_c = 1; we_c = 1; end
            st[CC1]:   begin alu_st = 1; asel = AE; bsel = BP; sub = 1; end
            st[CC2]:   begin alu_st = 1; asel = AE; dsel = DT_; end
            st[CMP1]:  begin txn = 1; end
            st[CMP2]:  begin alu_st = 1; asel = AT; bsel = BK;
                         dsel = ok ? DT_ : DN; end
            st[MATCH]: begin alu_st = 1; asel = AP; bsel = BE; sub = 1; dsel = DE; end
            st[ALIGN]: begin alu_st = 1; end  // cur: skip the uncompared bytes
            st[FIN]:   begin alu_st = 1; asel = AW; dsel = DP; end
            st[E1], st[M1]: begin alu_st = 1; asel = AQ; bsel = BP; sub = 1; dsel = DT_; end
            st[E2], st[M2]: begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd19;
                         sub = 1; dsel = DT_; end
            st[E3]:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd15;
                         need_ob = 1; ob_mode = 2'd3; ob_sat = ml_long;
                         ob_zero = !has_match; end
            st[E4]:    begin alu_st = 1; asel = AP; bsel = BA; sub = 1; dsel = DT_; end
            st[E5]:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd15;
                         sub = 1; dsel = DT_; end
            st[E6]:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd15;
                         ob_mode = 2'd3; ob_sat = ll_long; end
            st[X1]:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd255;
                         sub = 1; end
            st[X2]:    begin alu_st = 1; asel = AT; bsel = BK; kconst = 8'd255;
                         sub = 1; dsel = DT_; need_ob = 1; ob_mode = 2'd1;
                         ob_sat = 1; end
            st[X3]:    begin alu_st = 1; asel = AT; need_ob = 1; ob_mode = 2'd1; end
            st[L0]:    begin alu_st = 1; asel = AA; dsel = DT_; end
            st[L1]:    begin alu_st = 1; asel = AT; bsel = BP; sub = 1; end
            st[L2]:    begin txn = 1; need_ob = 1; end
            st[L3]:    begin alu_st = 1; asel = AT; bsel = BK; dsel = DT_; end
            st[O1]:    begin alu_st = 1; asel = AE; need_ob = 1; ob_mode = 2'd1; end
            st[O2]:    begin alu_st = 1; asel = AE; need_ob = 1; ob_mode = 2'd2; end
            st[F1]:    begin alu_st = 1; asel = AQ; dsel = DP; end
            st[F2]:    begin alu_st = 1; asel = AQ; dsel = DA_; end
            st[DT1]:   begin alu_st = 1; bsel = BK; kconst = {4'd0, ibyte[3:0]}; dsel = DA_; end
            st[DT2]:   begin alu_st = 1; bsel = BK; kconst = {4'd0, ibyte[7:4]}; dsel = DP; end
            st[DLX], st[DMX]:
                   begin alu_st = 1; asel = AP; bsel = BK; kconst = ibyte; dsel = DP;
                         need_ib = 1; end
            st[DL]:    begin alu_st = 1; bsel = BK; kconst = ibyte; need_ib = 1; need_ob = 1;
                         ob_mode = 2'd1; end
            st[WIN4]:  begin alu_st = 1; asel = AP; bsel = BK; sub = 1; dsel = DP; end
            st[DA1]:   begin alu_st = 1; bsel = BK; kconst = ibyte; dsel = DE; end
            st[DA2]:   begin alu_st = 1; asel = AE; bsel = BK; kconst = ibyte; khi = 1; dsel = DE;
                         need_ib = 1; end
            st[DA3]:   begin alu_st = 1; asel = AW; bsel = BE; sub = 1; end
            st[DM]:    begin alu_st = 1; asel = AA; bsel = BK; kconst = 8'd4;
                         dsel = DP; end
            st[DC]:    begin alu_st = 1; asel = AW; bsel = BE; sub = 1; dsel = DT_; end
            default: begin end
        endcase
    end

    // ---------------- ALU ----------------
    // asel / dsel bits: {T, A, E, Q, P, W}; bsel bits: {K, A, E, Q, P}
    wire [3:0] k_n = (nc[1] != khi) ? 4'd0 : (nc[0] ? kconst[7:4] : kconst[3:0]);
    wire [3:0] a_n = {4{asel[0]}} & W[3:0] | {4{asel[1]}} & P[3:0] |
                     {4{asel[2]}} & Q[3:0] | {4{asel[3]}} & E[3:0] |
                     {4{asel[4]}} & A[3:0] | {4{asel[5]}} & T[3:0];
    wire [3:0] b_n = {4{bsel[0]}} & P[3:0] | {4{bsel[1]}} & Q[3:0] |
                     {4{bsel[2]}} & E[3:0] | {4{bsel[3]}} & A[3:0] |
                     {4{bsel[4]}} & k_n;

    wire       cin = (nc == 2'd0) ? sub : cy;
    wire [4:0] sum = {1'b0, a_n} + {1'b0, b_n ^ {4{sub}}} + {4'd0, cin};
    wire [3:0] res = sum[3:0];
    wire       cout = sum[4];
    wire       zero = ((nc == 2'd0) ? 1'b1 : zacc) && (res == 4'd0);

    // Flags of the whole op for branches, valid on its last clock.  One
    // clock earlier nibble 3 of each ring is in bits 7:4, so its sum without
    // carry-in is precomputed then; the carry and zero of nibbles 0..2 are
    // in cy and zacc.  This keeps the adder out of the next-state logic.
    wire [3:0] a3 = {4{asel[0]}} & W[7:4] | {4{asel[1]}} & P[7:4] |
                    {4{asel[2]}} & Q[7:4] | {4{asel[3]}} & E[7:4] |
                    {4{asel[4]}} & A[7:4] | {4{asel[5]}} & T[7:4];
    wire [3:0] b3 = {4{bsel[0]}} & P[7:4] | {4{bsel[1]}} & Q[7:4] |
                    {4{bsel[2]}} & E[7:4] | {4{bsel[3]}} & A[7:4] |
                    {4{bsel[4] && khi}} & kconst[7:4];
    wire [4:0] s3 = {1'b0, a3} + {1'b0, b3 ^ {4{sub}}};
    reg        g3, p3, z3;   // nibble 3: carry out, sum 15, sum 0 (mod 16)
    always @(posedge clk) begin
        g3 <= s3[4];
        p3 <= (s3 == 5'd15);
        z3 <= (s3[3:0] == 4'd0);
    end
    wire cout_f = g3 || (p3 && cy);
    wire zero_f = zacc && (cy ? p3 : z3);

    // Serial hash nibble: cur has been rotated right by 4*nc bits.
    wire [3:0] hmask = nc[1] ? (nc[0] ? 4'b0000 : 4'b0111) : 4'b1111;
    wire [3:0] hnib  = cur[3:0] ^ cur[10:7] ^ cur[16:13] ^ (cur[24:21] & hmask);

    // ---------------- stall / run ----------------
    wire stall = (need_ob && out_valid) || (need_ib && !in_full) ||
                 (st[CLR] && ps_busy);
    // an op starts only on nc == 0 and then runs for the whole rotation
    wire run   = (nc == 2'd0) ? (alu_st && !stall) : opr;
    wire tstrobe = ps_strobe && txn && tbl_c;

    // requested one clock early: history transfers start at nc == 0,
    // table transfers at nc == 3 (see psram_quad.v)
    assign ps_req   = txn && !(need_ob && out_valid) && nc == {1'b1, !tbl_c};
    assign ps_we    = we_c;
    assign ps_tbl   = tbl_c;
    assign ps_anib  = T[3:0];
    assign ps_pnib  = P[3:0];
    assign ps_wbyte = (ctx == C_DEC) ? out_byte : ibyte;

    assign in_ready = !st[IDLE] && !st[DONE] && !in_full && !end_flag;
    assign done     = st[DONE] && !out_valid;

    wire [3:0] dres = st[HASH] ? hnib : res;

    // cur serial input: PSRAM history reads and output bytes from the ALU
    wire ob_alu = run && (
        (ob_mode == 2'd1 && !nc[1]) ||
        (ob_mode == 2'd2 &&  nc[1]) ||
        (ob_mode == 2'd3 && nc == 2'd0));
    wire [3:0] ob_in = ob_zero ? 4'h0 : (ob_sat ? 4'hf : res);
    wire hist_rd = ps_strobe && txn && !tbl_c && !we_c && !st[CMP1];
    wire cur_sh = hist_rd || ob_alu || (ps_strobe && st[CMP1]) ||
                  (run && (st[HASH] || st[HASH2] ||
                           (st[ALIGN] && !nc[1])));
    wire [3:0] cur_top = hist_rd ? ps_sd_in : (ob_alu ? ob_in : cur[3:0]);
    assign out_byte = cur[31:24];

    // next state helpers
    wire ib_ff = (ibyte == 8'hff);

    // ring top-nibble inputs
    wire [3:0] w_top = (run && dsel[0]) ? dres : W[3:0];
    wire [3:0] p_top = (run && dsel[1]) ? dres : P[3:0];
    wire [3:0] q_top = (run && dsel[2]) ? dres : Q[3:0];
    wire [3:0] e_top = (run && dsel[3]) ? dres :
                       (tstrobe && !we_c) ? ps_sd_in : E[3:0];
    wire [3:0] a_top = (run && dsel[4]) ? dres : A[3:0];
    wire [3:0] t_top = (run && dsel[5]) ? dres : T[3:0];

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
    always @(posedge clk) begin
        if (cur_sh) cur <= {cur_top, cur[31:4]};
        if (run) {cy, zacc} <= {cout, zero};
    end

    // ---------------- sequencer ----------------
    // The successor of state X is X + 1 unless X branches (br): then `tgt`
    // names it, fall-through included.  br depends on the state alone, so
    // the late ALU flags (cout, zero) only reach the few target bits they
    // choose between.  ALU states step when their op ends (opr is only set
    // by an ALU state, and is clear again when the next state begins).
    wire wait_st = st[DT] || st[DA];
    wire step = (opr && last) || (txn && ps_done) ||
                (wait_st && (end_flag || in_full));   // eof or a byte
    reg          br;
    reg [NS-1:0] tgt;
    reg          err;
    always @* begin
        br = 1'b1; tgt = {NS{1'bx}}; err = 1'b0;
        (* parallel_case *) case (1'b1)
            st[CLR]:   tgt = (ctx == C_DEC) ? oh(DT) : oh(CHK1);
            st[CHK1]:  tgt = in_full ? oh(WIN1) : oh(CHK2);
            st[CHK2]:  tgt = cout_f ? ((ctx == C_ADV) ? oh(ADVP) : oh(SETPT)) :
                             eof  ? (has_match ? oh(E1) : oh(FIN)) : oh(CHK1);
            st[WIN3]:  begin err = cout_f;
                           tgt = (ctx == C_DEC) ? oh(WIN4) : oh(CHK1); end
            st[RD2]:   tgt = (bc != 2'd3) ? oh(RD1) :
                             has_match ? oh(PTQ) : oh(QPT);
            st[QPT]:   tgt = !has_match ? oh(HASH) : ok ? oh(CHK1) : oh(E1);
            st[CC1]:   tgt = cout_f ? oh(CHK1) : oh(CC2);
            st[CMP2]:  tgt = has_match ? ((ok && bc != 2'd3) ? oh(CMP1) : oh(QPT)) :
                             !ok ? ((bc == 2'd3) ? oh(CHK1) : oh(ALIGN)) :
                             (bc == 2'd3) ? oh(MATCH) : oh(CMP1);
            st[ALIGN]: tgt = (bc == 2'd3) ? oh(CHK1) : oh(ALIGN);
            st[MATCH]: tgt = oh(CHK1);
            st[PTQ]:   tgt = oh(CMP1);
            st[E6]:    tgt = ll_long ? oh(X1) : oh(L0);
            st[L1]:    tgt = !zero_f ? oh(L2) : has_match ? oh(O1) : oh(DONE);
            st[L2]:    tgt = (ctx == C_DEC) ? oh(WIN1) : oh(L3);
            st[L3]:    tgt = oh(L1);
            st[O2]:    tgt = ml_long ? oh(M1) : oh(F1);
            st[X1]:    tgt = cout_f ? oh(X2) : oh(X3);
            st[X2]:    tgt = oh(X1);
            st[X3]:    tgt = ll_long ? oh(L0) : oh(F1);
            st[F2]:    tgt = oh(CHK1);
            st[DT]:    tgt = eof ? oh(DONE) : oh(DT1);
            st[DT2]:   tgt = zero_f ? oh(DA) : (ibyte[7:4] == 4'hf) ? oh(DLX) : oh(DL);
            st[DLX]:   begin err = cout_f; tgt = ib_ff ? oh(DLX) : oh(DL); end
            st[WIN4]:  tgt = zero_f ? (dcopy ? oh(DT) : oh(DA)) :
                                    (dcopy ? oh(DC) : oh(DL));
            st[DA]:    tgt = eof ? oh(DONE) : oh(DA1);
            // at nc == 3 the rings have rotated by three nibbles, so the
            // token's match nibble (A nibble 0) sits in A[7:4]
            st[DM]:    tgt = (A[7:4] != 4'hf) ? oh(DC) : oh(DMX);
            st[DMX]:   begin err = cout_f; tgt = ib_ff ? oh(DMX) : oh(DC); end
            st[DC]:    tgt = oh(L2);
            st[DA2]:   begin br = 1'b0; err = zero_f; end
            st[DA3]:   begin br = 1'b0; err = !cout_f; end
            default:   br = 1'b0;
        endcase
    end
    // An error stops the job: DONE follows one clock later.  Waiting with
    // eof for a byte that must arrive is an error at once.
    wire err_now = (err && step) || (need_ib && eof);

    always @(posedge clk or negedge rst_n)
        if (!rst_n)     st <= oh(IDLE);
        else if (start) st <= oh(CLR);
        else if (error) st <= oh(DONE);
        else if (step)  st <= br ? tgt : st << 1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            nc <= 2'd0; opr <= 1'b0;
            in_full <= 1'b0; end_flag <= 1'b0; out_valid <= 1'b0;
            error <= 1'b0;
        end else if (start) begin
            nc <= nc + 2'd1; opr <= 1'b0;
            in_full <= 1'b0; end_flag <= 1'b0; out_valid <= 1'b0;
            error <= 1'b0;
        end else begin
            if (end_job) end_flag <= 1'b1;
            if (pop) out_valid <= 1'b0;
            nc <= nc + 2'd1;
            opr <= run && !last;

            if (err_now) error <= 1'b1;
            if (error) begin
                opr <= 1'b0;
            end else if (step) begin
                (* parallel_case *) case (1'b1)
                    st[DT2], st[DLX], st[DMX], st[DL], st[DA1], st[DA2]: in_full <= 1'b0;
                    st[WIN3]: if (ctx != C_DEC) in_full <= 1'b0;
                    default: begin end
                endcase
                (* parallel_case *) case (1'b1)
                    st[E6], st[X2], st[X3], st[L2], st[O1], st[O2], st[DL]: out_valid <= 1'b1;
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
        end else begin
            if (ps_strobe && st[CMP1] && ps_sd_in != cur[3:0]) ok <= 1'b0;
            if (step) begin
                (* parallel_case *) case (1'b1)
                    st[SETPT]: bc <= (ctx == C_ADV) ? 2'd3 : 2'd0;
                    st[RD2], st[CMP2], st[ALIGN]: bc <= bc + 2'd1;
                    st[PTQ], st[CC2]: begin bc <= 2'd0; ok <= 1'b1; end
                    default: begin end
                endcase
                (* parallel_case *) case (1'b1)
                    st[CC1]: ctx <= C_ADV;
                    st[MATCH]: ctx <= C_EXT;
                    st[F2]: ctx <= C_LOAD;
                    st[E2]: ml_long <= cout_f;
                    st[E5]: ll_long <= cout_f;
                    st[X3]: ll_long <= 1'b0;  // X1-X3 next extend the match length
                    st[DT2]: dcopy <= 1'b0;
                    st[DM]: dcopy <= 1'b1;
                    default: begin end
                endcase
            end
        end
    end
endmodule

`default_nettype wire
