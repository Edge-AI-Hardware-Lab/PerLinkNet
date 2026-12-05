// param_bcast.v -- UltraRAM parameter store that broadcasts the PerLinkNet weights to every instance.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module param_bcast #(
    parameter WFILE = "p3_weights.hex",
    parameter RFILE = "p3_requant.hex"
)(
    input  wire                  clk,
    input  wire                  rstn,
    input  wire                  win_start,

    input  wire                  w_ld_en,
    input  wire [`W_AW-1:0]      w_ld_addr,
    input  wire [71:0]           w_ld_data,

    output reg                   sch_busy,
    output reg                   sch_go,
    output reg                   sch_done,
    output reg                   sch_pp,
    output reg  [`LAY_AW-1:0]    sch_layer,

    output reg                   b_mac_en,
    output reg                   b_acc_first,
    output reg                   b_acc_last,
    output wire [`LANES*8-1:0]   b_w,
    output reg  [`ACT_AW-1:0]    b_rd_addr,
    output reg                   b_rd_pad,

    output reg                   b_gap_en,
    output reg  [5:0]            b_gap_ch,
    output reg                   b_gap_clr,

    output reg                   b_rq_en,
    output reg                   b_rq_src,
    output reg  [5:0]            b_rq_idx,
    output reg  signed [31:0]    b_rq_bias,
    output reg  [15:0]           b_rq_mult,
    output reg  [5:0]            b_rq_shift,
    output reg                   b_rq_relu,
    output reg                   b_wb_en,
    output reg  [`ACT_AW-1:0]    b_wb_addr,

    output reg                   b_logit_en,
    output reg  [5:0]            b_logit_idx,
    output reg                   b_logit_head
);

    (* ram_style = "ultra" *)
    reg [71:0] wmem [0:4095];
    reg [63:0] rqmem [0:511];
    initial $readmemh(RFILE, rqmem);
`ifndef SYNTHESIS
    initial $readmemh(WFILE, wmem);
`endif

    reg [127:0] sched [0:`NLAYER-1];

    function [127:0] mk;
        input [1:0]  op;
        input [7:0]  oh, ow;
        input [2:0]  oclog;
        input [3:0]  ocg;
        input [6:0]  ic;
        input [2:0]  iclog;
        input [1:0]  kh;
        input [2:0]  kw;
        input [1:0]  pad;
        input [3:0]  iwlog;
        input [8:0]  ih, iw;
        input [13:0] ibase, obase;
        input [11:0] wbase;
        input [8:0]  rqbase;
        input        twod, isin, head;
        begin
            mk = 128'd0;
            mk[  1:  0] = op;
            mk[  6:  2] = oh[4:0] - 5'd1;
            mk[ 14:  7] = ow[7:0] - 8'd1;
            mk[ 17: 15] = oclog;
            mk[ 21: 18] = ocg - 4'd1;
            mk[ 27: 22] = ic[5:0] - 6'd1;
            mk[ 30: 28] = iclog;
            mk[ 32: 31] = kh - 2'd1;
            mk[ 35: 33] = kw - 3'd1;
            mk[ 37: 36] = pad;
            mk[ 41: 38] = iwlog;
            mk[ 49: 42] = ih[7:0] - 8'd1;
            mk[ 57: 50] = iw[7:0] - 8'd1;
            mk[ 71: 58] = ibase;
            mk[ 85: 72] = obase;
            mk[ 97: 86] = wbase;
            mk[106: 98] = rqbase;
            mk[107]     = twod;
            mk[108]     = isin;
            mk[109]     = head;
        end
    endfunction

    initial begin

        sched[ 0] = mk(`OP_CONV,16, 16, 4,  2,  1,  0,  3, 3,  1,  5,  32, 32, `AB_TILE0, `AB_A,       0,   0,  1, 1, 0);
        sched[ 1] = mk(`OP_CONV, 8,  8, 5,  4, 16,  4,  3, 3,  1,  4,  16, 16, `AB_A,     `AB_B,      18,  16,  1, 0, 0);
        sched[ 2] = mk(`OP_CONV, 4,  4, 5,  4, 32,  5,  3, 3,  1,  3,   8,  8, `AB_B,     `AB_A,     594,  48,  1, 0, 0);
        sched[ 3] = mk(`OP_GAP,  4,  4, 5,  1,  1,  0,  1, 1,  0,  3,   4,  4, `AB_A,     `AB_V,    1746,  80,  1, 0, 0);
        sched[ 4] = mk(`OP_CONV, 1,128, 4,  2,  2,  1,  1, 7,  3,  8,   1,256, `AB_IQ0,   `AB_B,    1746, 112,  0, 1, 0);
        sched[ 5] = mk(`OP_CONV, 1, 64, 5,  4, 16,  4,  1, 5,  2,  7,   1,128, `AB_B,     `AB_A,    1774, 128,  0, 0, 0);
        sched[ 6] = mk(`OP_CONV, 1, 32, 5,  4, 32,  5,  1, 3,  1,  6,   1, 64, `AB_A,     `AB_B,    2094, 160,  0, 0, 0);

        sched[ 7] = mk(`OP_GAP,  1, 32, 5,  1,  1,  0,  1, 1,  0,  6,   1, 32, `AB_B,     `AB_V+32, 2478, 192,  0, 0, 0);
        sched[ 8] = mk(`OP_FC,   1,  1, 6,  8, 64,  6,  1, 1,  0,  0,   1,  1, `AB_V,     `AB_F,    2478, 224,  0, 0, 0);
        sched[ 9] = mk(`OP_FC,   1,  1, 5,  4, 64,  6,  1, 1,  0,  0,   1,  1, `AB_F,     `AB_M1,   2990, 288,  0, 0, 0);
        sched[10] = mk(`OP_FCL,  1,  1, 4,  2, 32,  5,  1, 1,  0,  0,   1,  1, `AB_M1,    `AB_M1,   3246, 320,  0, 0, 0);
        sched[11] = mk(`OP_FC,   1,  1, 5,  4, 64,  6,  1, 1,  0,  0,   1,  1, `AB_F,     `AB_F1,   3310, 336,  0, 0, 0);
        sched[12] = mk(`OP_FCL,  1,  1, 5,  4, 32,  5,  1, 1,  0,  0,   1,  1, `AB_F1,    `AB_F1,   3566, 368,  0, 0, 1);
    end

    localparam S_IDLE = 3'd0, S_LOAD = 3'd1, S_RUN = 3'd2,
               S_TAIL = 3'd3, S_NEXT = 3'd4, S_END = 3'd5;

    reg [2:0]  st;
    reg [`LAY_AW-1:0] lay;
    reg [127:0] cw;

    wire [1:0]  op    = cw[1:0];
    wire [4:0]  OHm   = cw[6:2];
    wire [7:0]  OWm   = cw[14:7];
    wire [2:0]  OCLOG = cw[17:15];
    wire [3:0]  OCGm  = cw[21:18];
    wire [5:0]  ICm   = cw[27:22];
    wire [2:0]  ICLOG = cw[30:28];
    wire [1:0]  KHm   = cw[32:31];
    wire [2:0]  KWm   = cw[35:33];
    wire [1:0]  PAD   = cw[37:36];
    wire [3:0]  IWLOG = cw[41:38];
    wire [7:0]  IHm   = cw[49:42];
    wire [7:0]  IWm   = cw[57:50];
    wire [13:0] IBASE = cw[71:58];
    wire [13:0] OBASE = cw[85:72];
    wire [11:0] WBASE = cw[97:86];
    wire [8:0]  RQBASE= cw[106:98];
    wire        TWOD  = cw[107];
    wire        ISIN  = cw[108];
    wire        HEAD  = cw[109];

    reg [4:0]  py;
    reg [7:0]  px;
    reg [3:0]  gi;
    reg [5:0]  ici;
    reg [1:0]  kyi;
    reg [2:0]  kxi;
    reg [13:0] pidx;
    reg [11:0] waddr;

    reg [11:0] gp;
    reg [5:0]  gc;

    reg [6:0]  rqn;
    reg [5:0]  rqi;
    reg [3:0]  rqg;
    reg [13:0] rqpx;

    wire last_kx = (kxi == KWm);
    wire last_ky = (kyi == KHm);
    wire last_ic = (ici == ICm);
    wire last_g  = (gi  == OCGm);
    wire last_px = (px  == OWm);
    wire last_py = (py  == OHm[4:0]);
    wire grp_end = last_kx & last_ky & last_ic;
    wire pix_end = grp_end & last_g;
    wire lay_end = pix_end & last_px & last_py;

    wire [5:0]  GOC     = (6'd1 << OCLOG) - 6'd1;
    wire [11:0] GPIXm   = (({7'b0, OHm} + 12'd1) * ({4'b0, OWm} + 12'd1)) - 12'd1;
    wire        gc_end  = (gc == GOC);
    wire        gap_end = gc_end && (gp == GPIXm);

    wire signed [9:0] iy = TWOD ? ($signed({5'b0, py}) * 2 - $signed({8'b0, PAD})
                                   + $signed({8'b0, kyi})) : 10'sd0;
    wire signed [9:0] ix = $signed({2'b0, px}) * 2 - $signed({8'b0, PAD})
                           + $signed({7'b0, kxi});
    wire pad_y = TWOD && ((iy < 0) || (iy > $signed({2'b0, IHm})));
    wire pad_x = (ix < 0) || (ix > $signed({2'b0, IWm}));
    wire [13:0] ibase_r = IBASE + (ISIN ? (sch_pp ? 14'h0600 : 14'h0000) : 14'h0000);
    wire [13:0] rd_a    = ibase_r +
                          ((({4'b0, iy[9:0]} << IWLOG) + {4'b0, ix[9:0]}) << ICLOG)
                          + {8'b0, ici};
    wire [13:0] gap_rd  = IBASE + ({2'b0, gp} << OCLOG) + {8'b0, gc};

    wire [13:0] wb_a = OBASE + ((rqpx << OCLOG) + ({10'b0, rqg} << 3) + {8'b0, rqi});
    wire [13:0] wb_g = OBASE + {8'b0, rqi};
    wire [8:0]  rq_a = RQBASE + (op == `OP_GAP ? {3'b0, rqi} :
                                 (({5'b0, rqg} << 3) + {3'b0, rqi}));
    wire [63:0] rqw  = rqmem[rq_a];

    reg  [71:0] wm_q;
    wire        wm_en = (st == S_RUN) && (op != `OP_GAP);
    always @(posedge clk) if (w_ld_en) wmem[w_ld_addr] <= w_ld_data;
    always @(posedge clk) begin
        if (!rstn)      wm_q <= 72'd0;
        else if (wm_en) wm_q <= wmem[waddr];
    end
    assign b_w = wm_q[`LANES*8-1:0];

    integer dummy;
    always @(posedge clk) begin
        if (!rstn) begin
            st <= S_IDLE; lay <= 0; cw <= 128'd0; sch_pp <= 1'b0;
            sch_busy <= 1'b0; sch_go <= 1'b0; sch_done <= 1'b0; sch_layer <= 0;
            py <= 0; px <= 0; gi <= 0; ici <= 0; kyi <= 0; kxi <= 0;
            pidx <= 0; waddr <= 0; gp <= 0; gc <= 0;
            rqn <= 0; rqi <= 0; rqg <= 0; rqpx <= 0;
            b_mac_en <= 1'b0; b_acc_first <= 1'b0; b_acc_last <= 1'b0;
            b_rd_addr <= 0; b_rd_pad <= 1'b0;
            b_gap_en <= 1'b0; b_gap_ch <= 0; b_gap_clr <= 1'b0;
            b_rq_en <= 1'b0; b_rq_src <= 1'b0; b_rq_idx <= 0;
            b_rq_bias <= 0; b_rq_mult <= 0; b_rq_shift <= 0; b_rq_relu <= 1'b0;
            b_wb_en <= 1'b0; b_wb_addr <= 0;
            b_logit_en <= 1'b0; b_logit_idx <= 0; b_logit_head <= 1'b0;
        end else begin

            b_mac_en    <= 1'b0;
            b_acc_first <= 1'b0;
            b_acc_last  <= 1'b0;
            b_gap_en    <= 1'b0;
            b_gap_clr   <= 1'b0;
            b_rq_en     <= 1'b0;
            b_wb_en     <= 1'b0;
            b_logit_en  <= 1'b0;
            sch_go      <= 1'b0;
            sch_done    <= 1'b0;

            if (rqn != 0) begin
                b_rq_en    <= 1'b1;
                b_rq_src   <= (op == `OP_GAP);
                b_rq_idx   <= rqi;
                b_rq_bias  <= rqw[63:32];
                b_rq_mult  <= rqw[31:16];
                b_rq_shift <= rqw[13:8];
                b_rq_relu  <= rqw[0];
                if (op == `OP_FCL) begin
                    b_logit_en   <= 1'b1;
                    b_logit_idx  <= ({2'b0, rqg} << 3) + rqi[2:0];
                    b_logit_head <= HEAD;
                end else begin
                    b_wb_en   <= 1'b1;
                    b_wb_addr <= (op == `OP_GAP) ? wb_g : wb_a;
                end
                rqi <= rqi + 6'd1;
                rqn <= rqn - 7'd1;
            end

            case (st)

            S_IDLE: if (win_start) begin
                        st       <= S_LOAD;
                        lay      <= 0;
                        sch_busy <= 1'b1;
                        sch_go   <= 1'b1;

                        sch_pp   <= ~sch_pp;
                    end

            S_LOAD: begin
                        cw   <= sched[lay];
                        sch_layer <= lay;
                        py <= 0; px <= 0; gi <= 0; ici <= 0; kyi <= 0; kxi <= 0;
                        pidx <= 0; gp <= 0; gc <= 0;
                        waddr <= sched[lay][97:86];
                        b_gap_clr <= (sched[lay][1:0] == `OP_GAP);
                        st <= S_RUN;
                    end

            S_RUN: begin
                    if (op == `OP_GAP) begin

                        b_gap_en  <= 1'b1;
                        b_gap_ch  <= gc;
                        b_rd_addr <= gap_rd;
                        b_rd_pad  <= 1'b0;

                        b_acc_first <= (gp == 12'd0);
                        if (gc_end) begin
                            gc <= 6'd0;
                            if (gap_end) begin
                                rqn  <= {1'b0, GOC} + 7'd1;
                                rqi  <= 6'd0;
                                rqg  <= 4'd0;
                                rqpx <= 14'd0;
                                st   <= S_TAIL;
                            end else begin
                                gp <= gp + 12'd1;
                            end
                        end else begin
                            gc <= gc + 6'd1;
                        end
                    end else begin
                        b_mac_en    <= 1'b1;
                        b_acc_first <= (ici == 0) && (kyi == 0) && (kxi == 0);
                        b_acc_last  <= grp_end;
                        b_rd_addr   <= rd_a;
                        b_rd_pad    <= pad_y | pad_x;
                        waddr       <= waddr + 12'd1;

                        if (grp_end) begin
                            rqn  <= `LANES;
                            rqi  <= 0;
                            rqg  <= gi;
                            rqpx <= pidx;
                        end

                        if (!last_kx) kxi <= kxi + 3'd1;
                        else begin
                            kxi <= 0;
                            if (!last_ky) kyi <= kyi + 2'd1;
                            else begin
                                kyi <= 0;
                                if (!last_ic) ici <= ici + 6'd1;
                                else begin
                                    ici <= 0;
                                    if (!last_g) gi <= gi + 4'd1;
                                    else begin
                                        gi    <= 0;
                                        pidx  <= pidx + 14'd1;
                                        waddr <= WBASE;
                                        if (!last_px) px <= px + 8'd1;
                                        else begin
                                            px <= 0;
                                            if (!last_py) py <= py + 5'd1;
                                            else st <= S_TAIL;
                                        end
                                    end
                                end
                            end
                        end
                    end
                end

            S_TAIL: if (rqn == 0) st <= S_NEXT;

            S_NEXT: begin
                        if (lay == `NLAYER-1) st <= S_END;
                        else begin lay <= lay + 1'b1; st <= S_LOAD; end
                    end

            S_END:  begin
                        sch_busy <= 1'b0;
                        sch_done <= 1'b1;
                        st       <= S_IDLE;
                    end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
