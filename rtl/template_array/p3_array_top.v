// p3_array_top.v -- Top level of the classifier array: front end, dispatcher, instances, sweeper and score accumulation.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module p3_array_top #(
    parameter integer N      = `N_INST,
    parameter CFILE  = "pfb_coefw.hex",
    parameter TWFILE = "fft_tw.hex",
    parameter WFILE  = "p3_weights.hex",
    parameter RFILE  = "p3_requant.hex",
    parameter SFILE  = "p3_sigmoid.hex",
    parameter TFILE0 = "", parameter TFILE1 = "", parameter TFILE2 = "", parameter TFILE3 = ""
)(
    input  wire                    clk,
    input  wire                    rstn,

    input  wire                    in_valid,
    input  wire signed [`IQ_W-1:0] in_i,
    input  wire signed [`IQ_W-1:0] in_q,
    input  wire                    ts_discont,

    input  wire                    w_ld_en,
    input  wire [`W_AW-1:0]        w_ld_addr,
    input  wire [71:0]             w_ld_data,
`ifdef P3_TPL

    input  wire                    t_ld_en,
    input  wire [1:0]              t_ld_bank,
    input  wire [16:0]             t_ld_addr,
    input  wire [71:0]             t_ld_data,
    input  wire                    t_ld_len,
    input  wire                    t_ld_bnd,

    input  wire [16:0]             t_rb_addr,
    output wire [255:0]            t_rb_d,
    output wire [7:0]              t_rb_lab,
    output wire [N:0]              tpl_v,
    output wire [(N+1)*(`NTRK_LOG+39)-1:0] tpl_d,
`endif

    output wire [(N+1)*32-1:0]     id_row,
    output wire [(N+1)*16-1:0]     id_nwin,
    output wire [N:0]              id_start,
    output wire [N:0]              id_done,

    output wire                    sch_busy,
    output wire                    trk_overflow,
    output wire [N:0]              dbuf_ovf,
    output wire [31:0]             win_total,
    output wire [31:0]             win_gapped,
    output wire [31:0]             n_bind,
    output wire [31:0]             n_hop,
    output wire [31:0]             n_overflow,
    output wire [`NTRK_LOG:0]      ring_n,

    input  wire [`N_INST_LOG-1:0]  exp_inst,
    input  wire [`NTRK_LOG-1:0]    exp_ctx,
    input  wire [5:0]              exp_idx,
    output wire signed [`SCR_W-1:0] exp_val
);

    wire                    ch_valid;
    wire [`M_CH_LOG-1:0]    ch_idx;
    wire signed [`IQ_W-1:0] ch_i, ch_q;
    wire                    pix_valid, pix_row_last, spec_frame;
    wire [`M_CH_LOG-1:0]    pix_idx;
    wire [7:0]              pix_raw;
    wire signed [7:0]       pix_snr;
    wire [31:0]             spec_ts;
    wire                    gap_in_win, gap_in_frame;
    wire                    win_start, win_pre;
    wire [`SPEC_HIST_LOG-1:0] win_row;
    wire                    desc_valid;
    wire [`DESC_W-1:0]      desc;

    frontend_top #(.CFILE(CFILE), .TWFILE(TWFILE)) u_fe (
        .clk(clk), .rstn(rstn),
        .in_valid(in_valid), .in_i(in_i), .in_q(in_q), .ts_discont(ts_discont),
        .ch_valid(ch_valid), .ch_idx(ch_idx), .ch_i(ch_i), .ch_q(ch_q),
        .pix_valid(pix_valid), .pix_idx(pix_idx), .pix_raw(pix_raw),
        .pix_snr(pix_snr), .spec_frame(spec_frame), .pix_row_last(pix_row_last),
        .spec_ts(spec_ts),
        .gap_in_win(gap_in_win), .gap_in_frame(gap_in_frame),
        .win_start(win_start), .win_pre(win_pre), .win_row(win_row),
        .win_total(win_total), .win_gapped(win_gapped),
        .desc_valid(desc_valid), .desc(desc), .trk_overflow(trk_overflow));

    wire                    r_ch_valid;
    wire [`M_CH_LOG-1:0]    r_ch_idx;
    wire signed [`IQ_W-1:0] r_ch_i, r_ch_q;
    wire [N-1:0]            acc_vec;
    wire [N-1:0]            inst_valid;
    wire [N*`M_CH_LOG-1:0]  inst_lo, inst_hi;
    wire [N*`NTRK_LOG-1:0]  inst_trk;
    wire [N*8-1:0]          inst_pwr;
    wire [N-1:0]            dbuf_wr;
    wire [`DESC_W-1:0]      dbuf_data;
    wire [N-1:0]            inst_conv;
    wire [N-1:0]            free_vec;
    wire                    swp_push, swp_close, swp_req_ack;
    wire [`NTRK_LOG-1:0]    swp_push_trk;
    wire [`M_CH_LOG-1:0]    swp_push_lo, swp_push_hi;
    wire [7:0]              swp_push_pwr;
    wire                    swp_req;
    wire [`NTRK_LOG-1:0]    swp_req_trk;
    wire [`M_CH_LOG-1:0]    swp_req_lo, swp_req_hi;
    wire [7:0]              swp_req_pwr;

    dispatcher #(.N(N)) u_disp (
        .clk(clk), .rstn(rstn),
        .desc_valid(desc_valid), .desc(desc),
        .ch_valid(ch_valid), .ch_idx(ch_idx), .ch_i(ch_i), .ch_q(ch_q),
        .r_ch_valid(r_ch_valid), .r_ch_idx(r_ch_idx),
        .r_ch_i(r_ch_i), .r_ch_q(r_ch_q), .acc_vec(acc_vec),
        .inst_valid(inst_valid), .inst_lo(inst_lo), .inst_hi(inst_hi),
        .inst_trk(inst_trk), .inst_pwr(inst_pwr),
        .dbuf_wr(dbuf_wr), .dbuf_data(dbuf_data),
        .win_start(win_start), .inst_conv(inst_conv),
        .swp_push(swp_push), .swp_push_trk(swp_push_trk),
        .swp_push_lo(swp_push_lo), .swp_push_hi(swp_push_hi),
        .swp_push_pwr(swp_push_pwr), .swp_close(swp_close),
        .swp_req(swp_req), .swp_req_trk(swp_req_trk),
        .swp_req_lo(swp_req_lo), .swp_req_hi(swp_req_hi),
        .swp_req_pwr(swp_req_pwr), .swp_req_ack(swp_req_ack),
        .free_vec(free_vec),
        .n_bind(n_bind), .n_hop(n_hop), .n_overflow(n_overflow));

    wire                sch_go, sch_done, sch_pp;
    wire [`LAY_AW-1:0]  sch_layer;
    wire                b_mac_en, b_acc_first, b_acc_last, b_rd_pad;
    wire [`LANES*8-1:0] b_w;
    wire [`ACT_AW-1:0]  b_rd_addr, b_wb_addr;
    wire                b_gap_en, b_gap_clr, b_rq_en, b_rq_src, b_rq_relu;
    wire                b_wb_en, b_logit_en, b_logit_head;
    wire [5:0]          b_gap_ch, b_rq_idx, b_rq_shift, b_logit_idx;
    wire signed [31:0]  b_rq_bias;
    wire [15:0]         b_rq_mult;

`ifndef P3_TPL
    param_bcast #(.WFILE(WFILE), .RFILE(RFILE)) u_par (
        .clk(clk), .rstn(rstn), .win_start(win_start),
        .w_ld_en(w_ld_en), .w_ld_addr(w_ld_addr), .w_ld_data(w_ld_data),
        .sch_busy(sch_busy), .sch_go(sch_go), .sch_done(sch_done),
        .sch_pp(sch_pp), .sch_layer(sch_layer),
        .b_mac_en(b_mac_en), .b_acc_first(b_acc_first), .b_acc_last(b_acc_last),
        .b_w(b_w), .b_rd_addr(b_rd_addr), .b_rd_pad(b_rd_pad),
        .b_gap_en(b_gap_en), .b_gap_ch(b_gap_ch), .b_gap_clr(b_gap_clr),
        .b_rq_en(b_rq_en), .b_rq_src(b_rq_src), .b_rq_idx(b_rq_idx),
        .b_rq_bias(b_rq_bias), .b_rq_mult(b_rq_mult), .b_rq_shift(b_rq_shift),
        .b_rq_relu(b_rq_relu), .b_wb_en(b_wb_en), .b_wb_addr(b_wb_addr),
        .b_logit_en(b_logit_en), .b_logit_idx(b_logit_idx),
        .b_logit_head(b_logit_head));
`else
    wire [3:0]   t_sv;  wire [255:0] t_sd;  wire [7:0] t_slab;  wire [4:0] t_sj;
    wire         t_slast, t_send;  wire [6:0] t_b1, t_b2, t_b3;
    tpl_bcast #(.TFILE0(TFILE0), .TFILE1(TFILE1), .TFILE2(TFILE2), .TFILE3(TFILE3)) u_tplb (
        .clk(clk), .rstn(rstn), .win_start(win_start),
        .t_ld_en(t_ld_en), .t_ld_bank(t_ld_bank), .t_ld_addr(t_ld_addr), .t_ld_data(t_ld_data),
        .t_ld_len(t_ld_len), .t_ld_bnd(t_ld_bnd), .rb_addr(t_rb_addr),
        .sch_busy(sch_busy), .sch_go(sch_go), .sch_done(sch_done), .sch_pp(sch_pp),
        .s_v(t_sv), .s_d(t_sd), .s_lab(t_slab), .s_j(t_sj), .s_last(t_slast), .s_end(t_send),
        .b1(t_b1), .b2(t_b2), .b3(t_b3));
    assign t_rb_d   = t_sd;
    assign t_rb_lab = t_slab;
    assign sch_layer = 0;
    assign b_mac_en = 1'b0; assign b_acc_first = 1'b0; assign b_acc_last = 1'b0; assign b_rd_pad = 1'b0;
    assign b_w = 0; assign b_rd_addr = 0; assign b_wb_addr = 0;
    assign b_gap_en = 1'b0; assign b_gap_clr = 1'b0; assign b_rq_en = 1'b0; assign b_rq_src = 1'b0;
    assign b_rq_relu = 1'b0; assign b_wb_en = 1'b0; assign b_logit_en = 1'b0; assign b_logit_head = 1'b0;
    assign b_gap_ch = 0; assign b_rq_idx = 0; assign b_rq_shift = 0; assign b_logit_idx = 0;
    assign b_rq_bias = 0; assign b_rq_mult = 0;
`endif

    wire signed [`SCR_W-1:0] exp_v [0:N];
    wire [3:0] o_proto [0:N];
    wire [3:0] o_model [0:N];
    wire [4:0] o_air   [0:N];
    wire [7:0] o_conf  [0:N];
    wire [`NTRK_LOG-1:0] o_trk [0:N];
    wire [15:0] o_nwin [0:N];
    wire [N:0] o_valid, o_conv, o_winok, o_rv;

    genvar i;
    generate
        for (i = 0; i < N; i = i + 1) begin : INST
            clf_instance #(.NCTX(1), .CTXW(`NTRK_LOG), .SFILE(SFILE)) u (
                .clk(clk), .rstn(rstn),
                .ch_valid(r_ch_valid), .ch_idx(r_ch_idx),
                .ch_i(r_ch_i), .ch_q(r_ch_q), .accept(acc_vec[i]),
                .pix_valid(pix_valid), .pix_idx(pix_idx), .pix_snr(pix_snr),
                .pix_row_last(pix_row_last),
                .win_start(win_start), .win_row(win_row),
                .spec_frame(spec_frame), .gap_in_win(gap_in_win),
                .my_valid(inst_valid[i]), .my_valid_bnd(inst_valid[i]),
                .my_lo(inst_lo[i*`M_CH_LOG +: `M_CH_LOG]),
                .my_hi(inst_hi[i*`M_CH_LOG +: `M_CH_LOG]),
                .my_trk(inst_trk[i*`NTRK_LOG +: `NTRK_LOG]),
                .my_pwr(inst_pwr[i*8 +: 8]),
                .dbuf_wr(dbuf_wr[i]), .dbuf_data(dbuf_data),
                .sch_go(sch_go), .sch_done(sch_done), .sch_pp(sch_pp),
                .b_mac_en(b_mac_en), .b_acc_first(b_acc_first),
                .b_acc_last(b_acc_last), .b_w(b_w),
                .b_rd_addr(b_rd_addr), .b_rd_pad(b_rd_pad),
                .b_gap_en(b_gap_en), .b_gap_ch(b_gap_ch), .b_gap_clr(b_gap_clr),
                .b_rq_en(b_rq_en), .b_rq_src(b_rq_src), .b_rq_idx(b_rq_idx),
                .b_rq_bias(b_rq_bias), .b_rq_mult(b_rq_mult),
                .b_rq_shift(b_rq_shift), .b_rq_relu(b_rq_relu),
                .b_wb_en(b_wb_en), .b_wb_addr(b_wb_addr),
                .b_logit_en(b_logit_en), .b_logit_idx(b_logit_idx),
                .b_logit_head(b_logit_head),
`ifdef P3_TPL
                .t_sv(t_sv), .t_sd(t_sd), .t_slab(t_slab), .t_sj(t_sj), .t_slast(t_slast),
                .t_send(t_send), .t_b1(t_b1), .t_b2(t_b2), .t_b3(t_b3),
                .o_tpl_v(tpl_v[i]), .o_tpl_d(tpl_d[i*(`NTRK_LOG+39) +: (`NTRK_LOG+39)]),
`endif
                .o_proto(o_proto[i]), .o_model(o_model[i]), .o_air(o_air[i]),
                .o_conf(o_conf[i]), .o_trk(o_trk[i]), .o_valid(o_valid[i]),
                .o_conv(o_conv[i]), .o_nwin(o_nwin[i]),
                .exp_ctx({`NTRK_LOG{1'b0}}), .exp_idx(exp_idx),
                .exp_val(exp_v[i]),
                .o_start(id_start[i]), .o_done(id_done[i]),
                .o_win_ok(o_winok[i]), .dbuf_ovf(dbuf_ovf[i]), .o_rv(o_rv[i]));
            assign inst_conv[i] = o_conv[i];
        end
    endgenerate

    wire                 s_valid, s_dbuf_wr;
    wire                 s_valid_nx;
    wire [`M_CH_LOG-1:0] s_lo, s_hi;
    wire [`NTRK_LOG-1:0] s_trk;
    wire [7:0]           s_pwr;
    wire [`DESC_W-1:0]   s_dbuf_data;
    wire [`NTRK-1:0]     ring_vec;
    wire                 s_accept = r_ch_valid && s_valid &&
                                    (r_ch_idx >= s_lo) && (r_ch_idx <= s_hi);

    wire                 win_bnd  = spec_frame && (win_row == `TILE_T-1);

    sweeper u_swp (
        .clk(clk), .rstn(rstn),
        .win_pre(win_pre), .win_start(win_start), .win_bnd(win_bnd),
        .swp_push(swp_push), .swp_push_trk(swp_push_trk),
        .swp_push_lo(swp_push_lo), .swp_push_hi(swp_push_hi),
        .swp_push_pwr(swp_push_pwr), .swp_close(swp_close),
        .swp_req(swp_req), .swp_req_trk(swp_req_trk),
        .swp_req_lo(swp_req_lo), .swp_req_hi(swp_req_hi),
        .swp_req_pwr(swp_req_pwr), .swp_req_ack(swp_req_ack),
        .s_valid(s_valid), .s_valid_nx(s_valid_nx), .s_lo(s_lo), .s_hi(s_hi), .s_trk(s_trk),
        .s_pwr(s_pwr), .s_dbuf_wr(s_dbuf_wr), .s_dbuf_data(s_dbuf_data),

        .s_result_valid(o_rv[N]), .s_conf(o_conf[N]), .s_result_trk(o_trk[N]),
        .ring_n(ring_n), .ring_vec(ring_vec));

    clf_instance #(.NCTX(`NTRK), .CTXW(`NTRK_LOG), .SFILE(SFILE)) u_sweepinst (
        .clk(clk), .rstn(rstn),
        .ch_valid(r_ch_valid), .ch_idx(r_ch_idx),
        .ch_i(r_ch_i), .ch_q(r_ch_q), .accept(s_accept),
        .pix_valid(pix_valid), .pix_idx(pix_idx), .pix_snr(pix_snr),
        .pix_row_last(pix_row_last),
        .win_start(win_start), .win_row(win_row),
        .spec_frame(spec_frame), .gap_in_win(gap_in_win),
        .my_valid(s_valid), .my_valid_bnd(s_valid_nx), .my_lo(s_lo), .my_hi(s_hi),
        .my_trk(s_trk), .my_pwr(s_pwr),
        .dbuf_wr(s_dbuf_wr), .dbuf_data(s_dbuf_data),
        .sch_go(sch_go), .sch_done(sch_done), .sch_pp(sch_pp),
        .b_mac_en(b_mac_en), .b_acc_first(b_acc_first),
        .b_acc_last(b_acc_last), .b_w(b_w),
        .b_rd_addr(b_rd_addr), .b_rd_pad(b_rd_pad),
        .b_gap_en(b_gap_en), .b_gap_ch(b_gap_ch), .b_gap_clr(b_gap_clr),
        .b_rq_en(b_rq_en), .b_rq_src(b_rq_src), .b_rq_idx(b_rq_idx),
        .b_rq_bias(b_rq_bias), .b_rq_mult(b_rq_mult),
        .b_rq_shift(b_rq_shift), .b_rq_relu(b_rq_relu),
        .b_wb_en(b_wb_en), .b_wb_addr(b_wb_addr),
        .b_logit_en(b_logit_en), .b_logit_idx(b_logit_idx),
        .b_logit_head(b_logit_head),
`ifdef P3_TPL
        .t_sv(t_sv), .t_sd(t_sd), .t_slab(t_slab), .t_sj(t_sj), .t_slast(t_slast),
        .t_send(t_send), .t_b1(t_b1), .t_b2(t_b2), .t_b3(t_b3),
        .o_tpl_v(tpl_v[N]), .o_tpl_d(tpl_d[N*(`NTRK_LOG+39) +: (`NTRK_LOG+39)]),
`endif
        .o_proto(o_proto[N]), .o_model(o_model[N]), .o_air(o_air[N]),
        .o_conf(o_conf[N]), .o_trk(o_trk[N]), .o_valid(o_valid[N]),
        .o_conv(o_conv[N]), .o_nwin(o_nwin[N]),
        .exp_ctx(exp_ctx), .exp_idx(exp_idx), .exp_val(exp_v[N]),
        .o_start(id_start[N]), .o_done(id_done[N]),
        .o_win_ok(o_winok[N]), .dbuf_ovf(dbuf_ovf[N]), .o_rv(o_rv[N]));

    generate
        for (i = 0; i <= N; i = i + 1) begin : ROW
            assign id_row[i*32 +: 32] = {3'd0, o_winok[i], o_conv[i], o_valid[i],
                                         o_trk[i], o_conf[i], o_air[i],
                                         o_model[i], o_proto[i]};
            assign id_nwin[i*16 +: 16] = o_nwin[i];
        end
    endgenerate

    assign exp_val = exp_v[exp_inst];

`ifndef SYNTHESIS
    integer viol_start, viol_done;
    initial begin viol_start = 0; viol_done = 0; end
    always @(posedge clk) if (rstn) begin
        if ((|id_start) && !(&id_start)) begin
            viol_start = viol_start + 1;
            $display("[%0t] VIOLATION: instances did not START together (%b)",
                     $time, id_start);
        end
        if ((|id_done) && !(&id_done)) begin
            viol_done = viol_done + 1;
            $display("[%0t] VIOLATION: instances did not FINISH together (%b)",
                     $time, id_done);
        end
        if (|dbuf_ovf) begin
            $display("[%0t] VIOLATION: descriptor buffer overflowed (%b)",
                     $time, dbuf_ovf);
        end
    end
`endif
endmodule

`default_nettype wire
