`default_nettype none

// Nibble-serial LZ4 block codec.
//
// All 16-bit registers (W, P, Q, E, A, T) are 4-nibble rings that rotate
// right by one nibble on every clock; the free-running phase counter nc says
// which nibble is at the bottom.  The rings share one 4-bit ALU: an ALU op
// starts at nc == 0 and takes one nibble per clock, its result nibbles reach
// the destination ring one clock later (see "ALU"), and its flags (carry,
// zero) are ready on its last clock (nc == 3).  PSRAM transfers happen in
// "transaction" states and start on a fixed phase so that the PSRAM
// controller, which takes one nibble every three clocks, walks through the
// address and data nibbles in order.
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

    // State classes.  ALU states run one op and end after its last nibble,
    // transaction states end on ps_done, DT and DA end when an input byte or
    // EOF is there.  Branching states (BR_ST) name their successor in the
    // sequencer below; the others go on to the next state.
    localparam [NS-1:0]
        TXN_ST  = oh(WIN2) | oh(RD1) | oh(TRD) | oh(TWR) | oh(CMP1) | oh(L2),
        WAIT_ST = oh(DT) | oh(DA),
        ALU_ST  = ~(TXN_ST | WAIT_ST | oh(IDLE) | oh(DONE)),
        BR_ST   = oh(CLR) | oh(CHK1) | oh(CHK2) | oh(WIN3) | oh(RD2) | oh(QPT) |
                  oh(CC1) | oh(CMP2) | oh(ALIGN) | oh(MATCH) | oh(PTQ) |
                  oh(E6) | oh(L1) | oh(L2) | oh(L3) | oh(O2) | oh(X1) | oh(X2) |
                  oh(X3) | oh(F2) | oh(DT) | oh(DT2) | oh(DLX) | oh(WIN4) |
                  oh(DA) | oh(DM) | oh(DMX) | oh(DC);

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
    reg [NS-1:0] st;
    reg [1:0]  nc;
    reg [1:0]  bc;
    (* fsm_encoding = "none" *)  // keep 2 bits; FSM recoding adds flops
    reg [1:0]  ctx;
    reg  [15:0] W, P, Q, E, A, T;
    reg  [31:0] cur;
    reg        in_full, end_flag;
    reg        ok, ll_long, ml_long, dcopy;
    reg        opr;       // ALU op in progress (nc = 1..3)
    reg        op_end;    // opr && last, registered: the op's last clock
    reg        op_stay;   // !op_end, a second flop to share its many loads
    reg        nc2, nc3;  // nc == 2, nc == 3: lightly loaded copies

    wire eof  = end_flag && !in_full;
    wire has_match = (ctx == C_EXT);  // match found: extending or emitting it
    wire last = (nc == 2'd3);
    wire alu_st = ~|(st & ~ALU_ST);   // st is one-hot: fewer terms this way
    wire txn    = |(st & TXN_ST);

    // ---------------- per-state control ----------------
    // Decoded from the one-hot state: each signal is an OR of state bits.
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
        we_c = 1'b0; tbl_c = 1'b0;
        asel = AZ; bsel = BZ; dsel = DN; sub = 1'b0; kconst = 8'd1; khi = 1'b0;
        need_ob = 1'b0; need_ib = 1'b0; ob_mode = 2'd0; ob_sat = 1'b0;
        ob_zero = 1'b0;
        (* parallel_case *) case (1'b1)
            st[CLR]:   dsel = DALL;
            st[CHK1]:  begin asel = AW; bsel = BQ; sub = 1; dsel = DT_; end
            st[CHK2]:  begin asel = AT; bsel = BK; sub = 1;
                         kconst = (ctx == C_LOAD) ? 8'd12 : 8'd9; end
            st[WIN1]:  begin asel = AW; dsel = DT_; end
            st[WIN2]:  we_c = 1;
            st[WIN3]:  begin asel = AW; bsel = BK; dsel = DW; end
            st[ADVP]:  begin asel = AP; bsel = BK; dsel = DP; end
            st[SETPT]: begin asel = AQ; dsel = DT_;
                         if (has_match) begin bsel = BE; sub = 1; end end
            st[RD1]:   need_ob = 1;
            st[RD2]:   begin asel = AT; bsel = BK; dsel = DT_; end
            st[QPT]:   begin asel = AT; dsel = DQ; end
            st[PTQ]:   begin asel = AQ; dsel = DT_; end
            st[HASH]:  dsel = DT_;  // the hash nibble is an extra operand
            st[TRD]:   tbl_c = 1;
            st[TWR]:   begin tbl_c = 1; we_c = 1; end
            st[CC1]:   begin asel = AE; bsel = BP; sub = 1; end
            st[CC2]:   begin asel = AE; dsel = DT_; end
            st[CMP2]:  begin asel = AT; bsel = BK; dsel = ok ? DT_ : DN; end
            st[MATCH]: begin asel = AP; bsel = BE; sub = 1; dsel = DE; end
            st[FIN]:   begin asel = AW; dsel = DP; end
            st[E1], st[M1]: begin asel = AQ; bsel = BP; sub = 1; dsel = DT_; end
            st[E2], st[M2]: begin asel = AT; bsel = BK; kconst = 8'd19;
                         sub = 1; dsel = DT_; end
            st[E3]:    begin asel = AT; bsel = BK; kconst = 8'd15;
                         need_ob = 1; ob_mode = 2'd3; ob_sat = ml_long;
                         ob_zero = !has_match; end
            st[E4]:    begin asel = AP; bsel = BA; sub = 1; dsel = DT_; end
            st[E5]:    begin asel = AT; bsel = BK; kconst = 8'd15;
                         sub = 1; dsel = DT_; end
            st[E6]:    begin asel = AT; bsel = BK; kconst = 8'd15;
                         ob_mode = 2'd3; ob_sat = ll_long; end
            st[X1]:    begin asel = AT; bsel = BK; kconst = 8'd255; sub = 1; end
            st[X2]:    begin asel = AT; bsel = BK; kconst = 8'd255; sub = 1;
                         dsel = DT_; need_ob = 1; ob_mode = 2'd1; ob_sat = 1; end
            st[X3]:    begin asel = AT; need_ob = 1; ob_mode = 2'd1; end
            st[L0]:    begin asel = AA; dsel = DT_; end
            st[L1]:    begin asel = AT; bsel = BP; sub = 1; end
            st[L2]:    need_ob = 1;
            st[L3]:    begin asel = AT; bsel = BK; dsel = DT_; end
            st[O1]:    begin asel = AE; need_ob = 1; ob_mode = 2'd1; end
            st[O2]:    begin asel = AE; need_ob = 1; ob_mode = 2'd2; end
            st[F1]:    begin asel = AQ; dsel = DP; end
            st[F2]:    begin asel = AQ; dsel = DA_; end
            st[DT1]:   begin bsel = BK; kconst = {4'd0, ibyte[3:0]}; dsel = DA_; end
            st[DT2]:   begin bsel = BK; kconst = {4'd0, ibyte[7:4]}; dsel = DP; end
            st[DLX], st[DMX]:
                       begin asel = AP; bsel = BK; kconst = ibyte; dsel = DP;
                         need_ib = 1; end
            st[DL]:    begin bsel = BK; kconst = ibyte; need_ib = 1; need_ob = 1;
                         ob_mode = 2'd1; end
            st[WIN4]:  begin asel = AP; bsel = BK; sub = 1; dsel = DP; end
            st[DA1]:   begin bsel = BK; kconst = ibyte; dsel = DE; end
            st[DA2]:   begin asel = AE; bsel = BK; kconst = ibyte; khi = 1; dsel = DE;
                         need_ib = 1; end
            st[DA3]:   begin asel = AW; bsel = BE; sub = 1; end
            st[DM]:    begin asel = AA; bsel = BK; kconst = 8'd4; dsel = DP; end
            st[DC]:    begin asel = AW; bsel = BE; sub = 1; dsel = DT_; end
            default: begin end
        endcase
    end

    // ---------------- stall / run ----------------
    wire stall = (need_ob && out_valid) || (need_ib && !in_full) ||
                 (st[CLR] && ps_busy);
    // an op starts only on nc == 0 and then runs for the whole rotation
    wire run   = (nc == 2'd0) ? (alu_st && !stall) : opr;
    // output byte nibbles from the ALU (as they enter stage 1)
    wire ob_alu = run && (
        (ob_mode == 2'd1 && !nc[1]) ||
        (ob_mode == 2'd2 &&  nc[1]) ||
        (ob_mode == 2'd3 && nc == 2'd0));

    // ---------------- ALU ----------------
    // Two stages.  Stage 1 registers the operand nibbles at the bottom of the
    // rings (nibble nc).  Stage 2 adds them a clock later, when that nibble
    // has moved to the top of its ring, and writes the sum into the
    // destination ring at bits 11:8, where the nibble goes next.  An op's last
    // nibble lands on the first clock of the next state, before anything
    // reads it.
    // asel / dsel bits: {T, A, E, Q, P, W}; bsel bits: {K, A, E, Q, P}
    wire [3:0] k_n = (nc[1] != khi) ? 4'd0 : (nc[0] ? kconst[7:4] : kconst[3:0]);
    // Serial hash nibble: cur has been rotated right by 4*nc bits.
    wire [3:0] hmask = nc[1] ? (nc[0] ? 4'b0000 : 4'b0111) : 4'b1111;
    wire [3:0] hnib  = cur[3:0] ^ cur[10:7] ^ cur[16:13] ^ (cur[24:21] & hmask);
    wire [3:0] a_n = {4{asel[0]}} & W[3:0] | {4{asel[1]}} & P[3:0] |
                     {4{asel[2]}} & Q[3:0] | {4{asel[3]}} & E[3:0] |
                     {4{asel[4]}} & A[3:0] | {4{asel[5]}} & T[3:0] |
                     {4{st[HASH]}} & hnib;
    wire [3:0] b_n = {4{bsel[0]}} & P[3:0] | {4{bsel[1]}} & Q[3:0] |
                     {4{bsel[2]}} & E[3:0] | {4{bsel[3]}} & A[3:0] |
                     {4{bsel[4]}} & k_n;

    reg  [3:0] a_s, b_s;     // stage 2 operands, b inverted for sub
    reg  [5:0] wr;           // stage 2 destination rings
    reg        ob_s, ob_zero_s, ob_sat_s;  // stage 2 output-byte nibble
    reg        cy, zacc;     // carry into stage 2, op result zero so far
    always @(posedge clk) begin
        a_s <= a_n;
        b_s <= b_n ^ {4{sub}};
        wr <= run ? dsel : DN;
        ob_s <= ob_alu;
        ob_zero_s <= ob_zero;
        ob_sat_s <= ob_sat;
    end
    wire [4:0] sum  = {1'b0, a_s} + {1'b0, b_s} + {4'd0, cy};
    wire [3:0] res  = sum[3:0];
    wire       zero = zacc && (res == 4'd0);
    // preset while stage 1 takes nibble 0: carry in = sub, nothing nonzero yet
    always @(posedge clk) begin
        cy   <= (nc == 2'd0) ? sub : sum[4];
        zacc <= (nc == 2'd0) || zero;
    end

    // Flags of the whole op for branches, used on its last clock (nc == 3),
    // when stage 2 adds nibble 2 and cy, zacc cover nibbles 0..1.  Nibble 3's
    // operands are picked at nc == 1 from bits 11:8 and summed at nc == 2
    // without carry in; nibble 2 is summed without carry in too, so cy only
    // enters at the end (carry lookahead).
    wire [3:0] a3 = {4{asel[0]}} & W[11:8] | {4{asel[1]}} & P[11:8] |
                    {4{asel[2]}} & Q[11:8] | {4{asel[3]}} & E[11:8] |
                    {4{asel[4]}} & A[11:8] | {4{asel[5]}} & T[11:8];
    wire [3:0] b3 = {4{bsel[0]}} & P[11:8] | {4{bsel[1]}} & Q[11:8] |
                    {4{bsel[2]}} & E[11:8] | {4{bsel[3]}} & A[11:8] |
                    {4{bsel[4] && khi}} & kconst[7:4];
    reg  [3:0] a3_s, b3_s;
    reg        g3, p3, z3;   // nibble 3 without carry in: carry out, sum 15, sum 0
    wire [4:0] s3 = {1'b0, a3_s} + {1'b0, b3_s};
    always @(posedge clk) begin
        a3_s <= a3;
        b3_s <= b3 ^ {4{sub}};
        g3 <= s3[4];
        p3 <= (s3 == 5'd15);
        z3 <= (s3[3:0] == 4'd0);
    end
    wire [4:0] s2 = {1'b0, a_s} + {1'b0, b_s};
    wire c2 = s2[4] || (s2 == 5'd15 && cy);   // carry into nibble 3
    wire cout_f = g3 || (p3 && c2);
    wire zero_f = zacc && (cy ? s2 == 5'd15 : s2[3:0] == 4'd0) && (c2 ? p3 : z3);

    // ---------------- PSRAM ----------------
    // requested one clock early: history transfers start at nc == 0,
    // table transfers at nc == 3 (see psram_quad.v).  RD1 and L2 read into
    // cur, so they wait until the output byte is taken.
    assign ps_req   = txn && !((st[RD1] || st[L2]) && out_valid) &&
                      (tbl_c ? nc2 : nc3);
    assign ps_we    = we_c;
    assign ps_tbl   = tbl_c;
    assign ps_anib  = T[3:0];
    assign ps_pnib  = P[3:0];
    assign ps_wbyte = (ctx == C_DEC) ? out_byte : ibyte;

    assign in_ready = !st[IDLE] && !st[DONE] && !in_full && !end_flag;
    assign done     = st[DONE] && !out_valid;

    // Ring writes: stage 2 into bits 11:8, table read data into the top of E.
    wire [3:0] e_top = (ps_strobe && st[TRD]) ? ps_sd_in : E[3:0];
    always @(posedge clk) begin
        W <= {W[3:0], wr[0] ? res : W[15:12], W[11:4]};
        P <= {P[3:0], wr[1] ? res : P[15:12], P[11:4]};
        Q <= {Q[3:0], wr[2] ? res : Q[15:12], Q[11:4]};
        E <= {e_top,  wr[3] ? res : E[15:12], E[11:4]};
        A <= {A[3:0], wr[4] ? res : A[15:12], A[11:4]};
        T <= {T[3:0], wr[5] ? res : T[15:12], T[11:4]};
    end

    // cur doubles as the output byte register: out_byte = cur[31:24].
    // Window loads, compares and the hash only run while out_valid is 0.  Its
    // serial input takes PSRAM history reads and output nibbles from stage 2;
    // O2's last nibble lands one clock after out_valid rises, long before the
    // host can read it.  cur also turns in HASH and HASH2 (eight shifts, a
    // full turn) and in the first half of ALIGN (skipping a byte); cur_rot is
    // registered from the next state so that the enable of the 32 cur flops
    // comes from flip-flops.
    reg  cur_rot;
    wire [3:0] ob_in = ob_zero_s ? 4'h0 : (ob_sat_s ? 4'hf : res);
    wire hist_rd = ps_strobe && (st[RD1] || st[L2]);
    wire cur_sh = hist_rd || ob_s || (ps_strobe && st[CMP1]) || cur_rot;
    wire [3:0] cur_top = hist_rd ? ps_sd_in : (ob_s ? ob_in : cur[3:0]);
    assign out_byte = cur[31:24];
    always @(posedge clk)
        if (cur_sh) cur <= {cur_top, cur[31:4]};

    // ---------------- sequencer ----------------
    // Each state ends on the condition of its class, so no single "step"
    // signal has to reach every state flop.  leave[X]: state X ends now.
    // Branching states name their successor in `nxt`; the late ALU flags
    // (cout_f, zero_f) only reach the few target bits they choose between.
    wire wake = end_flag || in_full;   // DT / DA: eof or a byte
    wire [NS-1:0] adv  = (ALU_ST & {NS{op_end}}) | (TXN_ST & {NS{ps_done}}) |
                         (WAIT_ST & {NS{wake}});
    wire [NS-1:0] stay = (ALU_ST & {NS{op_stay}}) | (TXN_ST & {NS{!ps_done}}) |
                         (WAIT_ST & {NS{!wake}}) | oh(IDLE) | oh(DONE);  // ~adv
    wire [NS-1:0] leave = st & adv;
    wire ib_ff = (ibyte == 8'hff);
    reg [NS-1:0] nxt;
    reg          err;
    always @* begin
        nxt = {NS{1'b0}}; err = 1'b0;
        (* parallel_case *) case (1'b1)
            leave[CLR]:   nxt = (ctx == C_DEC) ? oh(DT) : oh(CHK1);
            leave[CHK1]:  nxt = in_full ? oh(WIN1) : oh(CHK2);
            leave[CHK2]:  nxt = cout_f ? ((ctx == C_ADV) ? oh(ADVP) : oh(SETPT)) :
                                eof  ? (has_match ? oh(E1) : oh(FIN)) : oh(CHK1);
            leave[WIN3]:  begin err = cout_f;
                              nxt = (ctx == C_DEC) ? oh(WIN4) : oh(CHK1); end
            leave[RD2]:   nxt = (bc != 2'd3) ? oh(RD1) :
                                has_match ? oh(PTQ) : oh(QPT);
            leave[QPT]:   nxt = !has_match ? oh(HASH) : ok ? oh(CHK1) : oh(E1);
            leave[CC1]:   nxt = cout_f ? oh(CHK1) : oh(CC2);
            leave[CMP2]:  nxt = has_match ? ((ok && bc != 2'd3) ? oh(CMP1) : oh(QPT)) :
                                !ok ? ((bc == 2'd3) ? oh(CHK1) : oh(ALIGN)) :
                                (bc == 2'd3) ? oh(MATCH) : oh(CMP1);
            leave[ALIGN]: nxt = (bc == 2'd3) ? oh(CHK1) : oh(ALIGN);
            leave[MATCH]: nxt = oh(CHK1);
            leave[PTQ]:   nxt = oh(CMP1);
            leave[E6]:    nxt = ll_long ? oh(X1) : oh(L0);
            leave[L1]:    nxt = !zero_f ? oh(L2) : has_match ? oh(O1) : oh(DONE);
            leave[L2]:    nxt = (ctx == C_DEC) ? oh(WIN1) : oh(L3);
            leave[L3]:    nxt = oh(L1);
            leave[O2]:    nxt = ml_long ? oh(M1) : oh(F1);
            leave[X1]:    nxt = cout_f ? oh(X2) : oh(X3);
            leave[X2]:    nxt = oh(X1);
            leave[X3]:    nxt = ll_long ? oh(L0) : oh(F1);
            leave[F2]:    nxt = oh(CHK1);
            leave[DT]:    nxt = eof ? oh(DONE) : oh(DT1);
            leave[DT2]:   nxt = zero_f ? oh(DA) :
                                (ibyte[7:4] == 4'hf) ? oh(DLX) : oh(DL);
            leave[DLX]:   begin err = cout_f; nxt = ib_ff ? oh(DLX) : oh(DL); end
            leave[WIN4]:  nxt = zero_f ? (dcopy ? oh(DT) : oh(DA)) :
                                       (dcopy ? oh(DC) : oh(DL));
            leave[DA]:    nxt = eof ? oh(DONE) : oh(DA1);
            // at nc == 3 the rings have rotated by three nibbles, so the
            // token's match nibble (A nibble 0) sits in A[7:4]
            leave[DM]:    nxt = (A[7:4] != 4'hf) ? oh(DC) : oh(DMX);
            leave[DMX]:   begin err = cout_f; nxt = ib_ff ? oh(DMX) : oh(DC); end
            leave[DC]:    nxt = oh(L2);
            leave[DA2]:   err = zero_f;
            leave[DA3]:   err = !cout_f;
            default: begin end
        endcase
    end
    // An error stops the job: DONE follows one clock later.  Waiting with
    // eof for a byte that must arrive is an error at once.
    wire err_now = err || (need_ib && eof);

    wire [NS-1:0] st_n = (st & stay) | ((leave & ~BR_ST) << 1) | nxt;
    always @(posedge clk or negedge rst_n)
        if (!rst_n)     st <= oh(IDLE);
        else if (start) st <= oh(CLR);
        else if (error) st <= oh(DONE);
        else            st <= st_n;
    // HASH, HASH2 and ALIGN do not branch on ALU flags, so their st_n bits are
    // early.  START can leave one stray shift in CLR: cur is reloaded before
    // it is read.
    always @(posedge clk)
        cur_rot <= !error &&
                   (st_n[HASH] || st_n[HASH2] || (st_n[ALIGN] && nc[1] == nc[0]));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            nc <= 2'd0; nc2 <= 1'b0; nc3 <= 1'b0;
            opr <= 1'b0; op_end <= 1'b0; op_stay <= 1'b1;
            in_full <= 1'b0; end_flag <= 1'b0; out_valid <= 1'b0;
            error <= 1'b0;
        end else if (start) begin
            nc <= nc + 2'd1; nc2 <= (nc == 2'd1); nc3 <= (nc == 2'd2);
            opr <= 1'b0; op_end <= 1'b0; op_stay <= 1'b1;
            in_full <= 1'b0; end_flag <= 1'b0; out_valid <= 1'b0;
            error <= 1'b0;
        end else begin
            if (end_job) end_flag <= 1'b1;
            if (pop) out_valid <= 1'b0;
            nc <= nc + 2'd1; nc2 <= (nc == 2'd1); nc3 <= (nc == 2'd2);
            opr <= run && !last;
            op_end <= opr && nc == 2'd2;
            op_stay <= !(opr && nc == 2'd2);

            if (err_now) error <= 1'b1;
            if (error) begin
                opr <= 1'b0;
                op_end <= 1'b0;
                op_stay <= 1'b1;
            end else begin
                (* parallel_case *) case (1'b1)
                    leave[DT2], leave[DLX], leave[DMX], leave[DL], leave[DA1],
                    leave[DA2]: in_full <= 1'b0;
                    leave[WIN3]: if (ctx != C_DEC) in_full <= 1'b0;
                    default: begin end
                endcase
                (* parallel_case *) case (1'b1)
                    leave[E6], leave[X2], leave[X3], leave[L2], leave[O1],
                    leave[O2], leave[DL]: out_valid <= 1'b1;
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
            (* parallel_case *) case (1'b1)
                leave[SETPT]: bc <= (ctx == C_ADV) ? 2'd3 : 2'd0;
                leave[RD2], leave[CMP2], leave[ALIGN]: bc <= bc + 2'd1;
                leave[PTQ], leave[CC2]: begin bc <= 2'd0; ok <= 1'b1; end
                default: begin end
            endcase
            (* parallel_case *) case (1'b1)
                leave[CC1]: ctx <= C_ADV;
                leave[MATCH]: ctx <= C_EXT;
                leave[F2]: ctx <= C_LOAD;
                leave[E2]: ml_long <= cout_f;
                leave[E5]: ll_long <= cout_f;
                leave[X3]: ll_long <= 1'b0;  // X1-X3 next extend the match length
                leave[DT2]: dcopy <= 1'b0;
                leave[DM]: dcopy <= 1'b1;
                default: begin end
            endcase
        end
    end
endmodule

`default_nettype wire
