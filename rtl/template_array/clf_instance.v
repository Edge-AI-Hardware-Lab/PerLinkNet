// clf_instance.v -- One classifier instance: input staging, PerLinkNet layers on 8 MAC lanes (or the template engine in the P3_TPL build), window gate and identity output.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module clf_instance #(
    parameter integer NCTX  = 1,

    parameter integer CTXW  = `NTRK_LOG,
    parameter SFILE = "p3_sigmoid.hex"
)(
    input  wire                    clk,
    input  wire                    rstn,

    input  wire                    ch_valid,
    input  wire [`M_CH_LOG-1:0]    ch_idx,
    input  wire signed [`IQ_W-1:0] ch_i,
    input  wire signed [`IQ_W-1:0] ch_q,
    input  wire                    accept,

    input  wire                    pix_valid,
    input  wire [`M_CH_LOG-1:0]    pix_idx,
    input  wire signed [7:0]       pix_snr,
    input  wire                    pix_row_last,

    input  wire                    win_start,
    input  wire [`SPEC_HIST_LOG-1:0] win_row,
    input  wire                    spec_frame,
    input  wire                    gap_in_win,

    input  wire                    my_valid,

    input  wire                    my_valid_bnd,
    input  wire [`M_CH_LOG-1:0]    my_lo,
    input  wire [`M_CH_LOG-1:0]    my_hi,
    input  wire [`NTRK_LOG-1:0]    my_trk,
    input  wire [7:0]              my_pwr,
    input  wire                    dbuf_wr,
    input  wire [`DESC_W-1:0]      dbuf_data,

    input  wire                    sch_go,
    input  wire                    sch_done,
    input  wire                    sch_pp,
    input  wire                    b_mac_en,
    input  wire                    b_acc_first,
    input  wire                    b_acc_last,
    input  wire [`LANES*8-1:0]     b_w,
    input  wire [`ACT_AW-1:0]      b_rd_addr,
    input  wire                    b_rd_pad,
    input  wire                    b_gap_en,
    input  wire [5:0]              b_gap_ch,
    input  wire                    b_gap_clr,
    input  wire                    b_rq_en,
    input  wire                    b_rq_src,
    input  wire [5:0]              b_rq_idx,
    input  wire signed [31:0]      b_rq_bias,
    input  wire [15:0]             b_rq_mult,
    input  wire [5:0]              b_rq_shift,
    input  wire                    b_rq_relu,
    input  wire                    b_wb_en,
    input  wire [`ACT_AW-1:0]      b_wb_addr,
    input  wire                    b_logit_en,
    input  wire [5:0]              b_logit_idx,
    input  wire                    b_logit_head,
`ifdef P3_TPL

    input  wire [3:0]              t_sv,
    input  wire [255:0]            t_sd,
    input  wire [7:0]              t_slab,
    input  wire [4:0]              t_sj,
    input  wire                    t_slast,
    input  wire                    t_send,
    input  wire [6:0]              t_b1, t_b2, t_b3,

    output wire                    o_tpl_v,
    output wire [`NTRK_LOG+38:0]   o_tpl_d,
`endif

    output reg  [3:0]              o_proto,
    output reg  [3:0]              o_model,
    output reg  [4:0]              o_air,
    output reg  [7:0]              o_conf,
    output reg  [`NTRK_LOG-1:0]    o_trk,
    output reg                     o_valid,
    output wire                    o_conv,
    output reg  [15:0]             o_nwin,

    input  wire [CTXW-1:0]         exp_ctx,
    input  wire [5:0]              exp_idx,
    output wire signed [`SCR_W-1:0] exp_val,

    output reg                     o_start,
    output reg                     o_done,
    output reg                     o_win_ok,
    output reg                     dbuf_ovf,
    output reg                     o_rv
);
    localparam integer FM_BASE  = 14'h0C00;
    localparam integer FM_BYTES = 14'h24C0 - 14'h0C00;

    localparam         SWP      = (NCTX > 1);

    wire                dpop_empty;
    wire [`DESC_W-1:0]  ddat;
    reg                 dpop;

    desc_fifo u_dbuf (
        .clk(clk), .rstn(rstn), .flush(1'b0),
        .wr(dbuf_wr), .din(dbuf_data),
        .rd(dpop), .empty(dpop_empty), .dout(ddat), .ovf(dbuf_ovf_i));
    wire dbuf_ovf_i;
    always @(posedge clk) dbuf_ovf <= dbuf_ovf_i;

    reg [`M_CH_LOG-1:0] t_base;
    reg [1:0]           t_shift;
    reg [`M_CH_LOG-1:0] c_mid;
    reg [3:0]           agc_sh;
    reg                 hop_in_win;
    reg                 clr_scores;
    reg [`NTRK_LOG-1:0] cur_trk;
    reg                 owned;

    wire [7:0] dsp_lo  = {1'b0, ddat[`D_LO_H:`D_LO_L]};
    wire [7:0] dsp_hi  = {1'b0, ddat[`D_HI_H:`D_HI_L]};

    wire [7:0] dmid    = dsp_lo + dsp_hi;
    wire [8:0] dspan   = dsp_hi - dsp_lo + 9'd1;
    wire [1:0] dshift  = (dspan <= 9'd32) ? 2'd0 : (dspan <= 9'd64) ? 2'd1 : 2'd2;
    wire [8:0] dwidth  = 9'd32 << dshift;
    wire signed [9:0] dctr = $signed({1'b0, dsp_lo})
                           - $signed({1'b0, (dwidth - dspan) >> 1});
    wire signed [9:0] dmax = $signed({1'b0, 9'd128}) - $signed({1'b0, dwidth});
    wire [`M_CH_LOG-1:0] dbase = (dctr < 0)    ? 7'd0 :
                                 (dctr > dmax) ? dmax[6:0] : dctr[6:0];
    wire [7:0] dpw   = ddat[`D_PWR_H:`D_PWR_L];
    wire [4:0] dpexp = dpw[7:3];
    wire [3:0] dsh   = (dpexp[4:1] > 4'd6) ? (dpexp[4:1] - 4'd6) : 4'd0;

    reg                 p_v;
    reg [`M_CH_LOG-1:0] p_tbase, p_cmid;
    reg [1:0]           p_tshift;
    reg [3:0]           p_agc;

    reg [`NTRK_LOG-1:0] stg_trk, cls_trk, p_trk;
    reg [`M_CH_LOG-1:0] cls_cmid;
    reg                 stg_fresh, p_fresh;
    wire [`M_CH_LOG-1:0] dcm  = dmid[7:1];
    wire [`M_CH_LOG-1:0] cdev = (dcm >= c_mid) ? (dcm - c_mid) : (c_mid - dcm);
    wire d_same   = owned && !ddat[`D_NEW] && (ddat[`D_TRK_H:`D_TRK_L] == cur_trk);
    wire d_retune = d_same && (cdev >= `HOP_DC);
    wire d_now    = !owned || d_retune;
    wire geo_sw   = spec_frame && (win_row == `TILE_T-1);

    always @(posedge clk) begin
        if (!rstn) begin
            dpop <= 1'b0; t_base <= 0; t_shift <= 0; c_mid <= 0; agc_sh <= 0;
            hop_in_win <= 1'b0; clr_scores <= 1'b0; cur_trk <= 0; owned <= 1'b0;
            p_v <= 1'b0; p_tbase <= 0; p_tshift <= 0; p_cmid <= 0; p_agc <= 0;
            stg_trk <= 0; cls_trk <= 0; p_trk <= 0; stg_fresh <= 1'b0; p_fresh <= 1'b0;
        end else begin
            dpop       <= 1'b0;
            clr_scores <= 1'b0;
            if (win_start) hop_in_win <= 1'b0;

            if (geo_sw) begin
                cls_trk   <= stg_trk;
                cls_cmid  <= c_mid;
                if (SWP && stg_fresh) clr_scores <= 1'b1;
                stg_fresh <= p_v ? p_fresh : 1'b0;
                if (p_v) stg_trk <= p_trk;
            end

            if (geo_sw && p_v) begin
                t_base <= p_tbase; t_shift <= p_tshift; c_mid <= p_cmid; agc_sh <= p_agc;
                p_v    <= 1'b0;
            end

            if (!dpop_empty && !dpop) dpop <= 1'b1;
            if (dpop) begin
                if (ddat[`D_CLOSE]) begin
                    owned      <= 1'b0;
                    p_v        <= 1'b0;
                    hop_in_win <= 1'b1;
                end else begin
                    owned   <= 1'b1;
                    cur_trk <= ddat[`D_TRK_H:`D_TRK_L];
                    if (d_now) begin
                        t_base  <= dbase;
                        t_shift <= dshift;
                        c_mid   <= dcm;
                        agc_sh  <= dsh;
                        p_v     <= 1'b0;
                        if (d_retune) hop_in_win <= 1'b1;
                        stg_trk   <= ddat[`D_TRK_H:`D_TRK_L];
                        stg_fresh <= ddat[`D_NEW] | (stg_fresh & d_same);
                    end else begin
                        p_tbase <= dbase; p_tshift <= dshift; p_cmid <= dcm; p_agc <= dsh;
                        p_v     <= 1'b1;
                        p_trk   <= ddat[`D_TRK_H:`D_TRK_L];
                        p_fresh <= ddat[`D_NEW] | (p_v & p_fresh & (ddat[`D_TRK_H:`D_TRK_L] == p_trk));
                    end

                    if (ddat[`D_NEW] && !SWP) clr_scores <= 1'b1;
                end
            end
        end
    end
`ifndef SYNTHESIS

    always @(posedge clk) if (rstn && geo_sw && dpop && !ddat[`D_CLOSE] && !d_now)
        $display("[%0t] GEO VIOLATION: deferred descriptor popped on the window boundary", $time);
`endif

    reg signed [7:0] trow [0:`TILE_F-1];
    reg [`TILE_F-1:0] trow_hit;
    reg               flushing;
    reg [4:0]         fl_i;
    reg [4:0]         cap_row;
    reg [5:0]         rows_done;

    wire               geo_use_p = geo_sw && p_v;
    wire signed [9:0]  pd_c   = $signed({3'b0, pix_idx}) - $signed({3'b0, t_base});
    wire [9:0]         pbin_c = pd_c >>> t_shift;
    wire               pin_c  = (pd_c >= 0) && (pbin_c < `TILE_F) && (pd_c < ({3'b0, 9'd32} << t_shift));
    wire signed [9:0]  pd_p   = $signed({3'b0, pix_idx}) - $signed({3'b0, p_tbase});
    wire [9:0]         pbin_p = pd_p >>> p_tshift;
    wire               pin_p  = (pd_p >= 0) && (pbin_p < `TILE_F) && (pd_p < ({3'b0, 9'd32} << p_tshift));

    wire              my_valid_px = (SWP && geo_sw) ? my_valid_bnd : my_valid;
    wire              pin    = my_valid_px && (geo_use_p ? pin_p : pin_c);
    wire [4:0]        pb     = geo_use_p ? pbin_p[4:0] : pbin_c[4:0];
    wire signed [7:0] tprev  = trow[pb];

    reg [8:0]  iq_cnt;
    reg [`ACT_AW-1:0] iq_qa;
    reg        iq_phase;
    reg signed [`IQ_W-1:0] iq_qh;

    wire [8:0] iq_cnt_e = win_start ? 9'd0 : iq_cnt;
    wire       iq_hit = ch_valid && accept && my_valid && (ch_idx == c_mid)
                        && !iq_phase && (iq_cnt_e < `IQ_WIN);
    wire signed [`IQ_W-1:0] iq_is = ch_i >>> agc_sh;
    wire signed [`IQ_W-1:0] iq_qs = ch_q >>> agc_sh;
    function signed [7:0] sat8;
        input signed [`IQ_W-1:0] v;
        begin
            if      (v >  16'sd127)  sat8 =  8'sd127;
            else if (v < -16'sd128)  sat8 = -8'sd128;
            else                     sat8 = v[7:0];
        end
    endfunction

    reg [`ACT_AW-1:0] wq_a [0:3];
    reg [7:0]         wq_d [0:3];
    reg [2:0]         wq_wp, wq_rp;
    wire              wq_ne = (wq_wp != wq_rp);
    wire [1:0]        wq_wi = wq_wp[1:0];
    wire [1:0]        wq_ri = wq_rp[1:0];

    wire [13:0] tile_base = sch_pp ? `AB_TILE0 : `AB_TILE1;

    wire [13:0] iqw_base  = (win_start ? ~sch_pp : sch_pp) ? `AB_IQ0 : `AB_IQ1;

    reg [7:0] inbuf [0:3071];
`ifndef P3_TPL
    reg [7:0] fmbuf [0:FM_BYTES-1];
`endif

    integer z;
    always @(posedge clk) begin
        if (!rstn) begin
            trow_hit <= {`TILE_F{1'b0}};
            flushing <= 1'b0; fl_i <= 5'd0; cap_row <= 5'd0; rows_done <= 6'd0;
            iq_cnt <= 9'd0; iq_phase <= 1'b0; iq_qa <= {`ACT_AW{1'b0}};
            iq_qh <= {`IQ_W{1'b0}};
            wq_wp <= 3'd0; wq_rp <= 3'd0;
            for (z = 0; z < `TILE_F; z = z + 1) trow[z] <= -8'sd128;
        end else begin

            if (win_start) begin
                rows_done <= 6'd0;
                iq_cnt    <= 9'd0;
            end

            if (pix_valid && pin && !flushing) begin
                if (!trow_hit[pb]) begin
                    trow[pb]     <= pix_snr;
                    trow_hit[pb] <= 1'b1;
                end else if (pix_snr > tprev) begin
                    trow[pb] <= pix_snr;
                end
            end

            if (pix_row_last && my_valid) begin
                flushing <= 1'b1;
                fl_i     <= 5'd0;
                cap_row  <= win_row[4:0];
            end
            if (flushing) begin
                wq_a[wq_wi] <= tile_base + {4'b0, cap_row, fl_i};
                wq_d[wq_wi] <= trow_hit[fl_i] ? trow[fl_i] : 8'h80;
                wq_wp       <= wq_wp + 3'd1;
                trow[fl_i]  <= -8'sd128;
                trow_hit[fl_i] <= 1'b0;
                if (fl_i == `TILE_F-1) begin
                    flushing  <= 1'b0;
                    if (rows_done != 6'd63) rows_done <= rows_done + 6'd1;
                end
                fl_i <= fl_i + 5'd1;
            end else if (iq_hit) begin

                wq_a[wq_wi] <= iqw_base + {4'b0, iq_cnt_e[7:0], 1'b0};
                wq_d[wq_wi] <= sat8(iq_is);
                wq_wp       <= wq_wp + 3'd1;

                iq_qa       <= iqw_base + {4'b0, iq_cnt_e[7:0], 1'b1};
                iq_qh       <= iq_qs;
                iq_phase    <= 1'b1;
                iq_cnt      <= iq_cnt_e + 9'd1;
            end else if (iq_phase) begin

                wq_a[wq_wi] <= iq_qa;
                wq_d[wq_wi] <= sat8(iq_qh);
                wq_wp       <= wq_wp + 3'd1;
                iq_phase    <= 1'b0;
            end

            if (wq_ne) begin
                inbuf[wq_a[wq_ri][11:0]] <= wq_d[wq_ri];
                wq_rp <= wq_rp + 3'd1;
            end
        end
    end

`ifndef P3_TPL

    reg                d1_mac, d1_first, d1_last, d1_pad, d1_gap, d1_in;
    reg [`LANES*8-1:0] d1_w;
    reg [5:0]          d1_gapch;
    reg                d2_mac, d2_first, d2_last, d2_gap;
    reg [`LANES*8-1:0] d2_w;
    reg [5:0]          d2_gapch;
    reg signed [7:0]   a2;

    reg [7:0] in_q_r, fm_q_r;
    wire      is_in = (b_rd_addr < FM_BASE);
    wire signed [7:0] act1 = d1_pad ? 8'sd0
                           : (d1_in ? $signed(in_q_r) : $signed(fm_q_r));

    always @(posedge clk) begin
        in_q_r <= inbuf[b_rd_addr[11:0]];
        fm_q_r <= fmbuf[b_rd_addr - FM_BASE];
    end

    always @(posedge clk) begin
        if (!rstn) begin
            d1_mac <= 0; d1_first <= 0; d1_last <= 0; d1_pad <= 0;
            d1_gap <= 0; d1_in <= 0; d1_w <= 0; d1_gapch <= 0;
            d2_mac <= 0; d2_first <= 0; d2_last <= 0; d2_gap <= 0;
            d2_w <= 0; d2_gapch <= 0; a2 <= 0;
        end else begin
            d1_mac <= b_mac_en; d1_first <= b_acc_first; d1_last <= b_acc_last;
            d1_pad <= b_rd_pad; d1_gap <= b_gap_en; d1_in <= is_in;
            d1_w   <= b_w;      d1_gapch <= b_gap_ch;
            d2_mac <= d1_mac;   d2_first <= d1_first;  d2_last <= d1_last;
            d2_gap <= d1_gap;   d2_w   <= d1_w;        d2_gapch <= d1_gapch;
            a2     <= act1;
        end
    end

    wire signed [15:0] prod [0:`LANES-1];
    (* use_dsp = "yes" *) reg signed [15:0] p2 [0:`LANES-1];
    (* use_dsp = "yes" *) reg signed [`ACC_W-1:0] acc  [0:`LANES-1];
    reg  signed [`ACC_W-1:0] sacc [0:`LANES-1];
    wire signed [`ACC_W-1:0] acc_nx [0:`LANES-1];

    genvar l;
    generate
        for (l = 0; l < `LANES; l = l + 1) begin : LANE
            assign prod[l]   = act1 * $signed(d1_w[8*l +: 8]);
            assign acc_nx[l] = d2_first ? {{(`ACC_W-16){p2[l][15]}}, p2[l]}
                                        : (acc[l] + {{(`ACC_W-16){p2[l][15]}}, p2[l]});
            always @(posedge clk) begin
                if (!rstn) begin
                    p2[l] <= 16'sd0; acc[l] <= 0; sacc[l] <= 0;
                end else begin
                    p2[l] <= prod[l];
                    if (d2_mac) acc[l] <= acc_nx[l];

                    if (d2_mac && d2_last) sacc[l] <= acc_nx[l];
                end
            end
        end
    endgenerate

    (* ram_style = "distributed" *) reg signed [19:0] gacc [0:`C_AIR-1];
    wire signed [19:0] gcur = gacc[d2_gapch[4:0]];
    wire signed [19:0] gadd = {{12{a2[7]}}, a2};
    always @(posedge clk)
        if (d2_gap) gacc[d2_gapch[4:0]] <= d2_first ? gadd : (gcur + gadd);

    reg               r1_en, r1_src, r1_wb, r1_lg, r1_relu, r1_head;
    reg [5:0]         r1_idx, r1_lgidx, r1_sh;
    reg signed [31:0] r1_bias;
    reg [15:0]        r1_mult;
    reg [`ACT_AW-1:0] r1_wba;
    reg               r2_en, r2_src, r2_wb, r2_lg, r2_relu, r2_head;
    reg [5:0]         r2_idx, r2_lgidx, r2_sh;
    reg signed [31:0] r2_bias;
    reg [15:0]        r2_mult;
    reg [`ACT_AW-1:0] r2_wba;

    reg               r3_en, r3_wb, r3_lg, r3_relu, r3_head;
    reg [5:0]         r3_lgidx, r3_sh;
    reg [`ACT_AW-1:0] r3_wba;

    always @(posedge clk) begin
        if (!rstn) begin
            r1_en <= 0; r2_en <= 0; r1_wb <= 0; r2_wb <= 0;
            r1_lg <= 0; r2_lg <= 0;
            r3_en <= 0; r3_wb <= 0; r3_lg <= 0;
        end else begin
            r1_en <= b_rq_en;   r1_src <= b_rq_src;  r1_idx  <= b_rq_idx;
            r1_bias <= b_rq_bias; r1_mult <= b_rq_mult; r1_sh <= b_rq_shift;
            r1_relu <= b_rq_relu; r1_wb <= b_wb_en;   r1_wba <= b_wb_addr;
            r1_lg <= b_logit_en;  r1_lgidx <= b_logit_idx; r1_head <= b_logit_head;

            r2_en <= r1_en;     r2_src <= r1_src;    r2_idx  <= r1_idx;
            r2_bias <= r1_bias; r2_mult <= r1_mult;  r2_sh   <= r1_sh;
            r2_relu <= r1_relu; r2_wb <= r1_wb;      r2_wba  <= r1_wba;
            r2_lg <= r1_lg;     r2_lgidx <= r1_lgidx; r2_head <= r1_head;

            r3_en <= r2_en;     r3_wb <= r2_wb;      r3_wba  <= r2_wba;
            r3_sh <= r2_sh;     r3_relu <= r2_relu;
            r3_lg <= r2_lg;     r3_lgidx <= r2_lgidx; r3_head <= r2_head;
        end
    end

    wire signed [`ACC_W-1:0] rq_src_v = r2_src ? {{(`ACC_W-20){gacc[r2_idx[4:0]][19]}},
                                                  gacc[r2_idx[4:0]]}
                                               : sacc[r2_idx[2:0]];
    wire signed [`ACC_W:0]   rq_sum = {rq_src_v[`ACC_W-1], rq_src_v}
                                    + {r2_bias[31], r2_bias};

    (* use_dsp = "yes" *) reg signed [48:0] rq_mul;
    always @(posedge clk) rq_mul <= rq_sum * $signed({1'b0, r2_mult});

    wire signed [48:0]       rq_rnd = rq_mul + ((49'sd1 << r3_sh) >>> 1);
    wire signed [48:0]       rq_sh  = rq_rnd >>> r3_sh;
    wire signed [8:0]        rq_c9  = (rq_sh >  49'sd127) ?  9'sd127 :
                                      (rq_sh < -49'sd128) ? -9'sd128 : rq_sh[8:0];
    wire signed [7:0]        rq_i8  = (r3_relu && (rq_c9 < 0)) ? 8'sd0 : rq_c9[7:0];
    wire signed [`LOGIT_W-1:0] rq_lg = (rq_sh >  49'sd32767) ?  16'sd32767 :
                                       (rq_sh < -49'sd32768) ? -16'sd32768 :
                                       rq_sh[`LOGIT_W-1:0];

    reg               wb_en_r;
    reg [`ACT_AW-1:0] wb_a_r;
    reg signed [7:0]  wb_d_r;
    always @(posedge clk) begin
        if (!rstn) wb_en_r <= 1'b0;
        else begin
            wb_en_r <= r3_wb;
            wb_a_r  <= r3_wba;
            wb_d_r  <= rq_i8;
        end
    end
    always @(posedge clk) if (wb_en_r) fmbuf[wb_a_r - FM_BASE] <= wb_d_r;
`else

    wire [13:0]        tpl_rd_addr;
    reg  [7:0]         in_q_r;
    always @(posedge clk) in_q_r <= inbuf[tpl_rd_addr[11:0]];
    wire               tpl_rv, tpl_fd;
    wire [1:0]         tpl_lab;
    wire signed [27:0] tpl_score;
    wire [1:0]         tpl_bsel;
    tpl_engine u_tpl (
        .clk(clk), .rstn(rstn), .go(sch_go), .pp(sch_pp), .cmid(cls_cmid),
        .b1(t_b1), .b2(t_b2), .b3(t_b3),
        .rd_addr(tpl_rd_addr), .rd_data(in_q_r),
        .s_v(t_sv), .s_d(t_sd), .s_lab(t_slab), .s_j(t_sj), .s_last(t_slast), .s_end(t_send),
        .res_v(tpl_rv), .res_lab(tpl_lab), .res_score(tpl_score), .feat_done(tpl_fd),
        .bsel_o(tpl_bsel));

    reg                        r3_lg, r3_head;
    reg  [5:0]                 r3_lgidx;
    reg  signed [`LOGIT_W-1:0] rq_lg;
    reg  [6:0]                 em_n;
    reg                        em_on;
    reg  [1:0]                 em_lab;
    always @(posedge clk) begin
        if (!rstn) begin
            r3_lg <= 1'b0; r3_head <= 1'b0; r3_lgidx <= 6'd0; rq_lg <= 0; em_on <= 1'b0; em_n <= 7'd0;
        end else begin
            r3_lg <= 1'b0;
            if (tpl_rv) begin em_on <= 1'b1; em_n <= 7'd0; em_lab <= tpl_lab; end
            else if (em_on) begin
                r3_lg    <= 1'b1;
                r3_head  <= (em_n >= 7'd16);
                r3_lgidx <= (em_n >= 7'd16) ? (em_n[5:0] - 6'd16) : em_n[5:0];
                rq_lg    <= ((em_n >= 7'd16) && ((em_n - 7'd16) == {5'd0, em_lab})) ? 16'sd64 : 16'sd0;
                if (em_n == 7'd47) em_on <= 1'b0;
                em_n <= em_n + 7'd1;
            end
        end
    end
`endif

    reg win_ok_l;
    always @(posedge clk) begin
        if (!rstn) begin
            win_ok_l <= 1'b0; o_win_ok <= 1'b0;
        end else begin
            if (win_start) begin
                win_ok_l <= my_valid && owned && !gap_in_win && !hop_in_win
                            && (rows_done >= `TILE_T) && (iq_cnt >= `IQ_WIN);
                o_win_ok <= my_valid && owned && !gap_in_win && !hop_in_win
                            && (rows_done >= `TILE_T) && (iq_cnt >= `IQ_WIN);
            end

            if (!SWP && clr_scores) win_ok_l <= 1'b0;
        end
    end

    reg win_apply;
    always @(posedge clk) begin
        if (!rstn) win_apply <= 1'b0;
        else       win_apply <= sch_done;
    end

    wire [3:0] sa_m;
    wire [4:0] sa_a;
    wire [7:0] sa_c;
    wire       sa_rv;
    wire [15:0] sa_nw;

    wire [`NTRK_LOG-1:0] sc_trk = SWP ? cls_trk : cur_trk;

    score_accum #(.NCTX(NCTX), .CTXW(CTXW), .SFILE(SFILE)) u_sc (
        .clk(clk), .rstn(rstn),
        .ctx(sc_trk[CTXW-1:0]),
        .clr(clr_scores),
        .logit_en(r3_lg), .logit_head(r3_head), .logit_idx(r3_lgidx),
        .logit_val(rq_lg),
        .win_apply(win_apply), .win_ok(win_ok_l),
        .best_m(sa_m), .best_a(sa_a), .conf(sa_c), .conv(o_conv),
        .result_valid(sa_rv),
        .exp_ctx(exp_ctx), .exp_idx(exp_idx), .exp_val(exp_val),
        .n_win(sa_nw));

    reg [7:0] pm_rom [0:`C_MODEL-1];
    integer pmi;
    initial for (pmi = 0; pmi < `C_MODEL; pmi = pmi + 1)
        pm_rom[pmi] = {pmi[3:2], 2'b00, pmi[1:0], 2'b00};

    always @(posedge clk) begin
        if (!rstn) begin
            o_proto <= 4'd0; o_model <= 4'd0; o_air <= 5'd0; o_conf <= 8'd0;
            o_trk <= 0; o_valid <= 1'b0; o_nwin <= 16'd0; o_rv <= 1'b0;
        end else begin
            o_rv <= sa_rv;
            if (sa_rv) begin
                o_proto <= pm_rom[sa_m][7:4];
                o_model <= pm_rom[sa_m][3:0];
                o_air   <= sa_a;
                o_conf  <= sa_c;
                o_trk   <= sc_trk;
                o_valid <= owned;
                o_nwin  <= sa_nw;
            end
        end
    end

`ifdef P3_TPL

    assign o_tpl_v = tpl_rv & win_ok_l;
    assign o_tpl_d = {sc_trk, cls_cmid, tpl_bsel, tpl_lab, tpl_score};
`endif

    always @(posedge clk) begin
        if (!rstn) begin o_start <= 1'b0; o_done <= 1'b0; end
        else begin
            o_start <= sch_go;

            o_done  <= r3_lg && r3_head && (r3_lgidx == `C_AIR-1);
        end
    end
endmodule

`default_nettype wire
