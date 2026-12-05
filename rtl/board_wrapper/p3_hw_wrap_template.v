// p3_hw_wrap_template.v -- Board wrapper of the template array: AXI control, template table loading, replay and record DMA streams, AD9361 sample interface.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`timescale 1ns / 1ps
`default_nettype none
`include "p3_defs.vh"

module p3_hw_wrap #(
    parameter integer N        = `N_INST,
    parameter integer REP_AW   = 10,
    parameter integer REC_AW   = 9,
    parameter integer LIVE_AW  = 9,
    parameter integer Q_AW     = 6,
    parameter integer PREFILL  = 256,
    parameter integer RST_LEAD = 64
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi, ASSOCIATED_RESET rstn" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rstn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rstn,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 dclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axis_rep:m_axis_rec, ASSOCIATED_RESET drstn" *)
    input  wire        dclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 drstn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        drstn,

    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 adc_clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_RESET adc_rst" *)
    input  wire        adc_clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 adc_rst RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_HIGH" *)
    input  wire        adc_rst,
    input  wire        adc_valid,
    input  wire [15:0] adc_i,
    input  wire [15:0] adc_q,
    input  wire [7:0]  ctrl_out,

    input  wire [63:0] s_axis_rep_tdata,
    input  wire        s_axis_rep_tvalid,
    output wire        s_axis_rep_tready,

    output reg  [63:0] m_axis_rec_tdata,
    output reg         m_axis_rec_tvalid,
    input  wire        m_axis_rec_tready,
    output reg         m_axis_rec_tlast,

    input  wire [11:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [11:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready
);
    localparam [31:0] ID_CODE = 32'h5033_4857;
    localparam [7:0]  VERSION = 8'd1;
    localparam [7:0]  T_DESC = 8'h01, T_ROUTE = 8'h02, T_SWP = 8'h03,
                      T_RES  = 8'h04, T_WIN   = 8'h05, T_PAD = 8'hFF;
    localparam integer NR = N + 1;
    localparam integer EW = 28;
    localparam integer RW = (NR > 32) ? 6 : 5;
    localparam [RW-1:0] NRW = N;
    localparam [7:0]  N8    = N, REP8 = REP_AW, REC8 = REC_AW, LEAD8 = RST_LEAD;
`ifdef P3_TPL
    localparam [7:0]  T_TPL = 8'h06;
    localparam integer TW   = `NTRK_LOG + 39;
    localparam integer TPB  = 2560;
    localparam [7:0]  TW8   = TW;
    localparam [15:0] TPB16 = TPB;
`endif

    reg        r_src, r_run, r_flush, r_rec_en;
    reg        live_arm;
    reg [2:0]  r_shift;
    reg [47:0] r_nsamp;
    reg [7:0]  r_pace;
    reg [31:0] r_scratch;
    reg [11:0] r_waddr;
    reg [71:0] r_wdata;
    reg [5:0]  r_exp_inst;
    reg [4:0]  r_exp_ctx;
    reg [5:0]  r_exp_idx;
    reg        clr_pulse, wld_go, pad_wr;
    reg [15:0] pad_val;
`ifdef P3_TPL

    reg [16:0] r_taddr;  reg [1:0] r_tbank;  reg [71:0] r_td;  reg [31:0] r_twcnt;
    reg        tgo;      reg [16:0] tg_addr; reg [1:0] tg_bank; reg [71:0] tg_data;
    reg [11:0] r_tlen0, r_tlen1, r_tlen2, r_tlen3;
    reg [20:0] r_tbnd;
    reg        tapply, trel, rb_go;
    reg [16:0] r_rbaddr; reg [1:0] r_rbbank;
`endif

    reg [47:0]  samp_cnt;
    reg [63:0]  tcyc;
    reg         tcyc_on;
    reg [111:0] st_q, st_q2;
    reg         cap_q, cap_q2;
    always @(posedge clk) begin
        st_q   <= {samp_cnt, tcyc};
        st_q2  <= st_q;
        cap_q  <= r_rec_en & tcyc_on;
        cap_q2 <= cap_q;
    end

    (* ASYNC_REG = "TRUE" *) reg fl_d_cs1, fl_d_cs2;
    always @(posedge dclk) begin fl_d_cs1 <= r_flush; fl_d_cs2 <= fl_d_cs1; end
    wire drst = ~drstn | fl_d_cs2;

    (* ASYNC_REG = "TRUE" *) reg [2:0] lv_a_cs1, lv_a_cs2;
    always @(posedge adc_clk) begin
        lv_a_cs1 <= {~rstn, r_flush, live_arm & r_src};
        lv_a_cs2 <= lv_a_cs1;
    end
    wire arst_live = adc_rst | lv_a_cs2[2] | lv_a_cs2[1];
    wire live_on_a = lv_a_cs2[0];

    wire nrst = ~rstn | r_flush;

    wire        rep_full, rep_empty, rep_wovf;
    wire [63:0] rep_q;
    wire [REP_AW:0] rep_wused, rep_rused;
    wire        rep_rd;
    assign s_axis_rep_tready = ~rep_full & ~drst;

    p3_afifo #(.DW(64), .AW(REP_AW)) u_rep_fifo (
        .wr_clk(dclk), .wr_rst(drst),
        .wr_en(s_axis_rep_tvalid & s_axis_rep_tready), .wr_data(s_axis_rep_tdata),
        .wr_full(rep_full), .wr_ovf(rep_wovf), .wr_used(rep_wused),
        .rd_clk(clk), .rd_rst(nrst),
        .rd_en(rep_rd), .rd_data(rep_q), .rd_empty(rep_empty), .rd_used(rep_rused));

    wire        lv_full, lv_empty, lv_wovf;
    wire [31:0] lv_q;
    wire [LIVE_AW:0] lv_wused, lv_rused;
    wire        lv_rd;

    p3_afifo #(.DW(32), .AW(LIVE_AW)) u_live_fifo (
        .wr_clk(adc_clk), .wr_rst(arst_live),
        .wr_en(adc_valid & live_on_a), .wr_data({adc_q, adc_i}),
        .wr_full(lv_full), .wr_ovf(lv_wovf), .wr_used(lv_wused),
        .rd_clk(clk), .rd_rst(nrst),
        .rd_en(lv_rd), .rd_data(lv_q), .rd_empty(lv_empty), .rd_used(lv_rused));

    reg [31:0] lovf_bin_a, lovf_gray_a;
    always @(posedge adc_clk) begin
        if (arst_live) begin lovf_bin_a <= 32'd0; lovf_gray_a <= 32'd0; end
        else if (lv_wovf) begin
            lovf_bin_a  <= lovf_bin_a + 32'd1;
            lovf_gray_a <= (lovf_bin_a + 32'd1) ^ ((lovf_bin_a + 32'd1) >> 1);
        end
    end
    (* ASYNC_REG = "TRUE" *) reg [31:0] lovf_gs1, lovf_gs2;
    always @(posedge clk) begin lovf_gs1 <= lovf_gray_a; lovf_gs2 <= lovf_gs1; end
    reg [31:0] lovf_bin, lovf_dec;
    integer k;
    always @(*) begin
        lovf_dec[31] = lovf_gs2[31];
        for (k = 30; k >= 0; k = k-1) lovf_dec[k] = lovf_dec[k+1] ^ lovf_gs2[k];
    end
    always @(posedge clk) lovf_bin <= lovf_dec;

    (* ASYNC_REG = "TRUE" *) reg [7:0] co_cs1, co_cs2;
    always @(posedge clk) begin co_cs1 <= ctrl_out; co_cs2 <= co_cs1; end

    localparam [2:0] P_IDLE = 3'd0, P_FILL = 3'd1, P_RST = 3'd2, P_LEAD = 3'd3,
                     P_RUN  = 3'd4, P_DONE = 3'd5, P_ZERO = 3'd6, P_RST2 = 3'd7;
    localparam [15:0] ZPRE = 16'd1280, ZDRAIN = 16'd2048;
    reg [2:0]  ps;
    reg [7:0]  pcnt;
    reg [15:0] zc, dc;
    reg [7:0]  ph;
    reg        arr_rst_req;
    reg [1:0]  arr_rstn_p;
    reg        iv_r, iv_real, tsd_r;
    reg [15:0] ii_r, iq_r;
    reg [63:0] cyc;
    reg [31:0] starve;
    reg        starve_seen, more_ok, fill_ok;
    wire [7:0] pace = (r_pace < 8'd4) ? 8'd4 : r_pace;

    reg [63:0] ub;
    reg [1:0]  ucnt;
    reg        upend;

    reg [31:0] lb;
    reg        lval, lpend;
    reg [31:0] lovf_last;
    reg        disc_pend;

    wire src_ok  = r_src ? lval : (ucnt != 2'd0);
    wire slot    = (ps == P_RUN) && (ph == 8'd0);
    wire take    = slot && src_ok && more_ok;
    wire prefetch_ok = (ps == P_LEAD) || (ps == P_RUN);
    assign rep_rd = prefetch_ok && !r_src && (ucnt == 2'd0) && !upend && !rep_empty;
    assign lv_rd  = prefetch_ok &&  r_src && !lval && !lpend && !lv_empty;

    always @(posedge clk) begin
        if (!rstn) begin
            ps <= P_IDLE; pcnt <= 8'd0; ph <= 8'd0; arr_rst_req <= 1'd1; live_arm <= 1'b0;
            zc <= 16'd0; dc <= 16'd0;
            iv_r <= 1'b0; iv_real <= 1'b0; tsd_r <= 1'b0; ii_r <= 16'd0; iq_r <= 16'd0;
            samp_cnt <= 48'd0; tcyc <= 64'd0; tcyc_on <= 1'b0; cyc <= 64'd0;
            starve <= 32'd0; starve_seen <= 1'b0; more_ok <= 1'b0; fill_ok <= 1'b0;
            ub <= 64'd0; ucnt <= 2'd0; upend <= 1'b0;
            lb <= 32'd0; lval <= 1'b0; lpend <= 1'b0; lovf_last <= 32'd0; disc_pend <= 1'b0;
        end else begin
            cyc     <= clr_pulse ? 64'd0 : cyc + 64'd1;
            more_ok <= (r_nsamp == 48'd0) || (samp_cnt < r_nsamp);
            fill_ok <= r_src || (rep_rused >= PREFILL);
            iv_r    <= 1'b0;
            iv_real <= 1'b0;
            tsd_r   <= 1'b0;
            live_arm <= r_run && ((ps == P_LEAD) || (ps == P_RUN));
            if (iv_real) samp_cnt <= samp_cnt + 48'd1;
            if (tcyc_on) tcyc <= tcyc + 64'd1;
            if (clr_pulse) begin starve <= 32'd0; starve_seen <= 1'b0; end

            upend <= rep_rd;
            if (upend) begin ub <= rep_q; ucnt <= 2'd2; end
            else if (take && !r_src) begin ub <= {32'd0, ub[63:32]}; ucnt <= ucnt - 2'd1; end
            lpend <= lv_rd;
            if (lpend) begin lb <= lv_q; lval <= 1'b1; end
            else if (take && r_src) lval <= 1'b0;
            if (lovf_bin != lovf_last) begin lovf_last <= lovf_bin; disc_pend <= 1'b1; end

            if (!r_run) begin
                ps <= P_IDLE;
            end else begin
                case (ps)
                P_IDLE: begin ps <= P_FILL; tcyc_on <= 1'b0; tcyc <= 64'd0;
                              samp_cnt <= 48'd0; end
                P_FILL: if (fill_ok) begin ps <= P_RST; pcnt <= 8'd0; arr_rst_req <= 1'b1; end
                P_RST:  begin
                            pcnt <= pcnt + 8'd1;
                            if (pcnt == 8'd7) begin
                                ps <= P_ZERO; pcnt <= 8'd0; zc <= 16'd0; dc <= 16'd0; ph <= 8'd0;
                                arr_rst_req <= 1'b0;
                            end
                        end
                P_ZERO: begin
                            ph <= (ph == pace - 8'd1) ? 8'd0 : ph + 8'd1;
                            if (zc != ZPRE) begin
                                if (ph == 8'd0) begin
                                    iv_r <= 1'b1; ii_r <= 16'd0; iq_r <= 16'd0; zc <= zc + 16'd1;
                                end
                            end else begin
                                dc <= dc + 16'd1;
                                if (dc == ZDRAIN - 16'd1) begin ps <= P_RST2; pcnt <= 8'd0; arr_rst_req <= 1'b1; end
                            end
                        end
                P_RST2: begin
                            pcnt <= pcnt + 8'd1;
                            if (pcnt == 8'd7) begin ps <= P_LEAD; pcnt <= 8'd0; arr_rst_req <= 1'b0; end
                        end
                P_LEAD: begin
                            pcnt <= pcnt + 8'd1;
                            if (pcnt == LEAD8 - 8'd1) begin ps <= P_RUN; ph <= 8'd0; end
                        end
                P_RUN:  begin
                            ph <= (ph == pace - 8'd1) ? 8'd0 : ph + 8'd1;
                            if (slot && !more_ok) ps <= P_DONE;
                            else if (take) begin
                                iv_r    <= 1'b1;
                                iv_real <= 1'b1;

                                ii_r  <= r_src ? (lb[15:0]  << r_shift) : ub[15:0];
                                iq_r  <= r_src ? (lb[31:16] << r_shift) : ub[31:16];
                                tsd_r <= r_src & disc_pend;
                                if (r_src) disc_pend <= 1'b0;
                                if (!tcyc_on) begin tcyc_on <= 1'b1; tcyc <= 64'd0; end
                            end else if (slot) begin
                                starve <= starve + 32'd1;
                                if (!r_src) starve_seen <= 1'b1;
                            end
                        end
                default: ;
                endcase
            end
            if (ps == P_IDLE || ps == P_FILL) begin
                ub <= 64'd0; ucnt <= 2'd0; lval <= 1'b0;
            end
`ifdef P3_TPL

            if (trel && ps == P_IDLE && !r_run) arr_rst_req <= 1'b0;
`endif
        end
    end
    always @(posedge clk) arr_rstn_p <= {arr_rstn_p[0], rstn & ~arr_rst_req};

    wire                     w_ld_en_w;
    reg                      w_ld_en_r;
    reg  [`W_AW-1:0]         w_ld_addr_r;
    reg  [71:0]              w_ld_data_r;
    wire [NR*32-1:0]         id_row;
    wire [NR*16-1:0]         id_nwin;
    wire [N:0]               id_start, id_done, dbuf_ovf;
    wire                     sch_busy, trk_overflow;
    wire [31:0]              win_total, win_gapped, n_bind, n_hop, n_overflow;
    wire [`NTRK_LOG:0]       ring_n;
    wire signed [`SCR_W-1:0] exp_val;
    wire                     prb_desc_valid, prb_swp_push, prb_swp_close;
    wire [`DESC_W-1:0]       prb_desc;
    wire [N-1:0]             prb_inst_valid;
    wire [N*`M_CH_LOG-1:0]   prb_inst_lo, prb_inst_hi;
    wire [N*`NTRK_LOG-1:0]   prb_inst_trk;
    wire [N*8-1:0]           prb_inst_pwr;
    wire [`NTRK_LOG-1:0]     prb_swp_trk;
    wire [`M_CH_LOG-1:0]     prb_swp_lo, prb_swp_hi;
    wire [7:0]               prb_swp_pwr;
`ifdef P3_TPL
    reg                      t_ld_en_r, t_ld_len_r, t_ld_bnd_r;
    reg  [1:0]               t_ld_bank_r;
    reg  [16:0]              t_ld_addr_r;
    reg  [71:0]              t_ld_data_r;
    wire [255:0]             rb_d_w;
    wire [7:0]               rb_lab_w;
    wire [N:0]               tpl_v_w;
    wire [(N+1)*TW-1:0]      tpl_d_w;
`endif

    p3_array_top_prb #(.N(N)) u_arr (
        .clk(clk), .rstn(arr_rstn_p[1]),
        .in_valid(iv_r), .in_i(ii_r), .in_q(iq_r),
        .ts_discont(tsd_r),
        .w_ld_en(w_ld_en_r), .w_ld_addr(w_ld_addr_r), .w_ld_data(w_ld_data_r),
`ifdef P3_TPL
        .t_ld_en(t_ld_en_r), .t_ld_bank(t_ld_bank_r), .t_ld_addr(t_ld_addr_r),
        .t_ld_data(t_ld_data_r), .t_ld_len(t_ld_len_r), .t_ld_bnd(t_ld_bnd_r),
        .t_rb_addr(r_rbaddr), .t_rb_d(rb_d_w), .t_rb_lab(rb_lab_w),
        .tpl_v(tpl_v_w), .tpl_d(tpl_d_w),
`endif
        .id_row(id_row), .id_nwin(id_nwin), .id_start(id_start), .id_done(id_done),
        .sch_busy(sch_busy), .trk_overflow(trk_overflow), .dbuf_ovf(dbuf_ovf),
        .win_total(win_total), .win_gapped(win_gapped), .n_bind(n_bind),
        .n_hop(n_hop), .n_overflow(n_overflow), .ring_n(ring_n),
        .exp_inst(r_exp_inst), .exp_ctx(r_exp_ctx), .exp_idx(r_exp_idx), .exp_val(exp_val),
        .prb_desc_valid(prb_desc_valid), .prb_desc(prb_desc),
        .prb_inst_valid(prb_inst_valid), .prb_inst_lo(prb_inst_lo),
        .prb_inst_hi(prb_inst_hi), .prb_inst_trk(prb_inst_trk), .prb_inst_pwr(prb_inst_pwr),
        .prb_swp_push(prb_swp_push), .prb_swp_close(prb_swp_close),
        .prb_swp_trk(prb_swp_trk), .prb_swp_lo(prb_swp_lo), .prb_swp_hi(prb_swp_hi),
        .prb_swp_pwr(prb_swp_pwr));

    reg        d_v_q, s_v_q, s_c_q;
    reg [63:0] d_q;
    reg [EW-1:0] s_e_q;
    always @(posedge clk) begin
        d_v_q <= prb_desc_valid;
        d_q   <= prb_desc;
        s_v_q <= prb_swp_push | prb_swp_close;
        s_c_q <= prb_swp_close;
        s_e_q <= {prb_swp_pwr, prb_swp_hi, prb_swp_lo, prb_swp_trk, prb_swp_push};
    end

    reg  [EW-1:0] e_q  [0:N-1];
    reg  [EW-1:0] e_qq [0:N-1];
    reg  [EW-1:0] e_q2 [0:N-1];
    reg  [N-1:0]  e_chg;
    integer ie, ic, ir, ip;
    always @(posedge clk) begin
        for (ie = 0; ie < N; ie = ie+1) begin
            e_q[ie]  <= {prb_inst_pwr[ie*8 +: 8], prb_inst_hi[ie*`M_CH_LOG +: `M_CH_LOG],
                         prb_inst_lo[ie*`M_CH_LOG +: `M_CH_LOG],
                         prb_inst_trk[ie*`NTRK_LOG +: `NTRK_LOG], prb_inst_valid[ie]};
            e_qq[ie]  <= e_q[ie];
            e_chg[ie] <= (e_q[ie] != e_qq[ie]);
            e_q2[ie]  <= e_q[ie];
        end
    end
    reg [4:0]    r_idx;
    reg [EW-1:0] r_ent;
    reg          r_any, r_multi;
    always @(*) begin
        r_idx = 5'd0; r_ent = {EW{1'b0}};
        for (ic = N-1; ic >= 0; ic = ic-1)
            if (e_chg[ic]) r_idx = ic[4:0];
        for (ic = 0; ic < N; ic = ic+1)
            r_ent = r_ent | (e_q2[ic] & {EW{e_chg[ic]}});
        r_any   = |e_chg;
        r_multi = |(e_chg & (e_chg - 1'b1));
    end

    reg  [47:0]  rw_q  [0:NR-1];
    reg  [47:0]  rw_qq [0:NR-1];
    reg  [47:0]  rw_q2 [0:NR-1];
    reg  [NR-1:0] rw_chg;
    always @(posedge clk) begin
        for (ir = 0; ir < NR; ir = ir+1) begin
            rw_q[ir]   <= {id_nwin[ir*16 +: 16], id_row[ir*32 +: 32]};
            rw_qq[ir]  <= rw_q[ir];
            rw_chg[ir] <= (rw_q[ir] != rw_qq[ir]);
            rw_q2[ir]  <= rw_q[ir];
        end
    end

    reg         w_v_q;
    reg [127:0] w_p_q;
    always @(posedge clk) begin
        w_v_q <= id_start[0];
        w_p_q <= {win_gapped, n_hop[15:0], n_overflow[7:0], trk_overflow, |dbuf_ovf,
                  ring_n[5:0], n_bind, win_total};
    end

    wire         dq_empty, dq_full, dq_ovf;
    wire [175:0] dq_dout;
    wire         dq_pop;
    p3_sfifo #(.DW(176), .AW(Q_AW)) u_dq (
        .clk(clk), .rst(nrst), .push(d_v_q & cap_q), .din({d_q, st_q}),
        .pop(dq_pop), .dout(dq_dout), .empty(dq_empty), .full(dq_full), .ovf(dq_ovf));

    wire         sq_empty, sq_full, sq_ovf;
    wire [EW+112:0] sq_dout;
    wire         sq_pop;
    p3_sfifo #(.DW(EW+113), .AW(Q_AW)) u_sq (
        .clk(clk), .rst(nrst), .push(s_v_q & cap_q), .din({s_c_q, s_e_q, st_q}),
        .pop(sq_pop), .dout(sq_dout), .empty(sq_empty), .full(sq_full), .ovf(sq_ovf));

    wire         rq_empty, rq_full, rq_ovf;
    wire [EW+116:0] rq_dout;
    wire         rq_pop;
    p3_sfifo #(.DW(EW+117), .AW(Q_AW)) u_rq (
        .clk(clk), .rst(nrst), .push(r_any & cap_q2), .din({r_idx, r_ent, st_q2}),
        .pop(rq_pop), .dout(rq_dout), .empty(rq_empty), .full(rq_full), .ovf(rq_ovf));

    reg  [47:0]  rs_val  [0:NR-1];
    reg  [111:0] rs_st   [0:NR-1];
    reg  [NR-1:0] rs_pend;
    reg  [RW-1:0] rs_i;
    reg          rs_ovw;
    wire         xq_empty, xq_full, xq_ovf;
    wire [RW+159:0] xq_dout;
    wire         xq_pop;
    wire         rs_push = rs_pend[rs_i] & ~xq_full;
    p3_sfifo #(.DW(RW+160), .AW(Q_AW)) u_xq (
        .clk(clk), .rst(nrst), .push(rs_push),
        .din({rs_i, rs_val[rs_i], rs_st[rs_i]}),
        .pop(xq_pop), .dout(xq_dout), .empty(xq_empty), .full(xq_full), .ovf(xq_ovf));
    always @(posedge clk) begin
        if (nrst) begin
            rs_pend <= {NR{1'b0}}; rs_i <= {RW{1'b0}}; rs_ovw <= 1'b0;
        end else begin
            if (clr_pulse) rs_ovw <= 1'b0;
            rs_i <= (rs_i == NRW) ? {RW{1'b0}} : rs_i + 1'b1;
            for (ip = 0; ip < NR; ip = ip+1) begin
                if (rw_chg[ip] & cap_q2) begin
                    rs_val[ip]  <= rw_q2[ip];
                    rs_st[ip]   <= st_q2;
                    rs_pend[ip] <= 1'b1;
                    if (rs_pend[ip] && !(rs_push && rs_i == ip)) rs_ovw <= 1'b1;
                end else if (rs_push && rs_i == ip) begin
                    rs_pend[ip] <= 1'b0;
                end
            end
        end
    end

`ifdef P3_TPL

    reg  [N:0]    tp_v_q;
    reg  [TW-1:0] tp_d_q [0:NR-1];
    reg  [TW-1:0] tp_val [0:NR-1];
    reg  [111:0]  tp_st  [0:NR-1];
    reg  [NR-1:0] tp_pend;
    reg  [RW-1:0] tp_i;
    reg           tp_ovw;
    integer       it, iu;
    wire          tq_empty, tq_full, tq_ovf;
    wire [RW+TW+111:0] tq_dout;
    wire          tq_pop;
    wire          tp_push = tp_pend[tp_i] & ~tq_full;
    always @(posedge clk) begin
        tp_v_q <= tpl_v_w;
        for (it = 0; it < NR; it = it+1) tp_d_q[it] <= tpl_d_w[it*TW +: TW];
    end
    p3_sfifo #(.DW(RW+TW+112), .AW(Q_AW)) u_tq (
        .clk(clk), .rst(nrst), .push(tp_push),
        .din({tp_i, tp_val[tp_i], tp_st[tp_i]}),
        .pop(tq_pop), .dout(tq_dout), .empty(tq_empty), .full(tq_full), .ovf(tq_ovf));
    always @(posedge clk) begin
        if (nrst) begin
            tp_pend <= {NR{1'b0}}; tp_i <= {RW{1'b0}}; tp_ovw <= 1'b0;
        end else begin
            if (clr_pulse) tp_ovw <= 1'b0;
            tp_i <= (tp_i == NRW) ? {RW{1'b0}} : tp_i + 1'b1;
            for (iu = 0; iu < NR; iu = iu+1) begin
                if (tp_v_q[iu] & cap_q) begin
                    tp_val[iu]  <= tp_d_q[iu];
                    tp_st[iu]   <= st_q;
                    tp_pend[iu] <= 1'b1;
                    if (tp_pend[iu] && !(tp_push && tp_i == iu)) tp_ovw <= 1'b1;
                end else if (tp_push && tp_i == iu) begin
                    tp_pend[iu] <= 1'b0;
                end
            end
        end
    end
`endif

    reg         wn_v, wn_ovw;
    reg [127:0] wn_p;
    reg [111:0] wn_st;
    wire        wn_pop;
    always @(posedge clk) begin
        if (nrst) begin wn_v <= 1'b0; wn_ovw <= 1'b0; end
        else begin
            if (clr_pulse) wn_ovw <= 1'b0;
            if (w_v_q & cap_q) begin
                if (wn_v && !wn_pop) wn_ovw <= 1'b1;
                wn_v <= 1'b1; wn_p <= w_p_q; wn_st <= st_q;
            end else if (wn_pop) wn_v <= 1'b0;
        end
    end

    wire           rec_full, rec_empty, rec_wovf;
    wire [255:0]   rec_q;
    wire [REC_AW:0] rec_wused, rec_rused;
    wire           rec_rd;
    reg  [255:0]   rec_wd;
    reg            rec_we;
    reg  [15:0]    pad_left;
    wire           room = (rec_wused < ((1 << REC_AW) - 4));

    wire g_d = room & ~dq_empty;
    wire g_r = room &  dq_empty & ~rq_empty;
    wire g_s = room &  dq_empty &  rq_empty & ~sq_empty;
    wire g_w = room &  dq_empty &  rq_empty &  sq_empty & wn_v;
    wire g_x = room &  dq_empty &  rq_empty &  sq_empty & ~wn_v & ~xq_empty;
`ifdef P3_TPL
    wire g_t = room &  dq_empty &  rq_empty &  sq_empty & ~wn_v &  xq_empty & ~tq_empty;
    wire g_p = room &  dq_empty &  rq_empty &  sq_empty & ~wn_v &  xq_empty &  tq_empty & (pad_left != 16'd0);
    assign tq_pop = g_t;
`else
    wire g_p = room &  dq_empty &  rq_empty &  sq_empty & ~wn_v &  xq_empty & (pad_left != 16'd0);
`endif
    assign dq_pop = g_d;
    assign rq_pop = g_r;
    assign sq_pop = g_s;
    assign wn_pop = g_w;
    assign xq_pop = g_x;

    function [255:0] mkrec;
        input [7:0] ty; input [7:0] sb; input [111:0] st; input [127:0] pl;
        begin mkrec = {pl, ty, sb, st[111:64], st[63:0]}; end
    endfunction

    reg [31:0] n_rec, n_drop, n_desc, n_route, n_swp, n_res, n_win;
    reg        drop_seen, multi_seen;
`ifdef P3_TPL
    reg [31:0] n_tpl;
    wire       g_any = g_d | g_r | g_s | g_w | g_x | g_t | g_p;
    wire       q_ovf = dq_ovf | rq_ovf | sq_ovf | xq_ovf | tq_ovf | rec_wovf;
`else
    wire       g_any = g_d | g_r | g_s | g_w | g_x | g_p;
    wire       q_ovf = dq_ovf | rq_ovf | sq_ovf | xq_ovf | rec_wovf;
`endif
    always @(posedge clk) begin
        if (nrst) begin
            rec_we <= 1'b0; rec_wd <= 256'd0; pad_left <= 16'd0;
            n_rec <= 32'd0; n_drop <= 32'd0; n_desc <= 32'd0; n_route <= 32'd0;
            n_swp <= 32'd0; n_res <= 32'd0; n_win <= 32'd0;
            drop_seen <= 1'b0; multi_seen <= 1'b0;
`ifdef P3_TPL
            n_tpl <= 32'd0;
`endif
        end else begin
            rec_we <= g_any;
            case (1'b1)
            g_d: rec_wd <= mkrec(T_DESC, 8'd0, dq_dout[111:0], {64'd0, dq_dout[175:112]});
            g_r: rec_wd <= mkrec(T_ROUTE, {3'd0, rq_dout[EW+116:EW+112]}, rq_dout[111:0],
                                 {{(128-EW){1'b0}}, rq_dout[EW+111:112]});
            g_s: rec_wd <= mkrec(T_SWP, {7'd0, sq_dout[EW+112]}, sq_dout[111:0],
                                 {{(128-EW){1'b0}}, sq_dout[EW+111:112]});
            g_w: rec_wd <= mkrec(T_WIN, 8'd0, wn_st, wn_p);
            g_x: rec_wd <= mkrec(T_RES, {{(8-RW){1'b0}}, xq_dout[RW+159:160]}, xq_dout[111:0],
                                 {80'd0, xq_dout[159:112]});
`ifdef P3_TPL
            g_t: rec_wd <= mkrec(T_TPL, {{(8-RW){1'b0}}, tq_dout[RW+TW+111:TW+112]}, tq_dout[111:0],
                                 {{(128-TW){1'b0}}, tq_dout[TW+111:112]});
`endif
            g_p: rec_wd <= mkrec(T_PAD, 8'd0, 112'd0, 128'd0);
            default: ;
            endcase
            if (pad_wr) pad_left <= pad_val;
            else if (g_p) pad_left <= pad_left - 16'd1;
            if (clr_pulse) begin
                n_rec <= 32'd0; n_drop <= 32'd0; n_desc <= 32'd0; n_route <= 32'd0;
                n_swp <= 32'd0; n_res <= 32'd0; n_win <= 32'd0;
                drop_seen <= 1'b0; multi_seen <= 1'b0;
`ifdef P3_TPL
                n_tpl <= 32'd0;
`endif
            end else begin
                if (rec_we) n_rec <= n_rec + 32'd1;
                if (g_d) n_desc  <= n_desc + 32'd1;
                if (g_r) n_route <= n_route + 32'd1;
                if (g_s) n_swp   <= n_swp + 32'd1;
                if (g_x) n_res   <= n_res + 32'd1;
                if (g_w) n_win   <= n_win + 32'd1;
`ifdef P3_TPL
                if (g_t) n_tpl   <= n_tpl + 32'd1;
`endif
                if (q_ovf) begin
                    n_drop <= n_drop + 32'd1; drop_seen <= 1'b1;
                end
                if (r_multi & cap_q2) multi_seen <= 1'b1;
            end
        end
    end

    p3_afifo #(.DW(256), .AW(REC_AW)) u_rec_fifo (
        .wr_clk(clk), .wr_rst(nrst),
        .wr_en(rec_we), .wr_data(rec_wd),
        .wr_full(rec_full), .wr_ovf(rec_wovf), .wr_used(rec_wused),
        .rd_clk(dclk), .rd_rst(drst),
        .rd_en(rec_rd), .rd_data(rec_q), .rd_empty(rec_empty), .rd_used(rec_rused));

    reg [255:0] sbuf;
    reg [1:0]   sbeat;
    reg         sv, spend;
    assign rec_rd = ~sv & ~spend & ~rec_empty;
    always @(posedge dclk) begin
        if (drst) begin
            sv <= 1'b0; spend <= 1'b0; sbeat <= 2'd0;
            m_axis_rec_tvalid <= 1'b0; m_axis_rec_tlast <= 1'b0; m_axis_rec_tdata <= 64'd0;
        end else begin
            spend <= rec_rd;
            if (m_axis_rec_tvalid && m_axis_rec_tready) m_axis_rec_tvalid <= 1'b0;
            if (sv && (!m_axis_rec_tvalid || m_axis_rec_tready)) begin
                m_axis_rec_tdata  <= sbuf[sbeat*64 +: 64];
                m_axis_rec_tvalid <= 1'b1;
                m_axis_rec_tlast  <= (sbeat == 2'd3);
                sbeat <= sbeat + 2'd1;
                if (sbeat == 2'd3) sv <= 1'b0;
            end
            if (spend) begin sbuf <= rec_q; sv <= 1'b1; sbeat <= 2'd0; end
        end
    end

    reg [31:0] r_wcnt;
    always @(posedge clk) begin
        if (!rstn) begin
            w_ld_en_r <= 1'b0; w_ld_addr_r <= {`W_AW{1'b0}}; w_ld_data_r <= 72'd0;
        end else begin
            w_ld_en_r <= wld_go;
            if (wld_go) begin w_ld_addr_r <= r_waddr[`W_AW-1:0]; w_ld_data_r <= r_wdata; end
        end
    end

`ifdef P3_TPL

    reg [2:0]  ap_st;
    reg        arr_up_d, tw_pend, tw_err;
    reg [16:0] tw_addr;  reg [1:0] tw_bank;  reg [71:0] tw_data;
    reg [15:0] n_apply;
    always @(posedge clk) begin
        if (!rstn) begin
            ap_st <= 3'd0; arr_up_d <= 1'b0; tw_pend <= 1'b0; tw_err <= 1'b0; n_apply <= 16'd0;
            t_ld_en_r <= 1'b0; t_ld_len_r <= 1'b0; t_ld_bnd_r <= 1'b0;
            t_ld_bank_r <= 2'd0; t_ld_addr_r <= 17'd0; t_ld_data_r <= 72'd0;
            tw_addr <= 17'd0; tw_bank <= 2'd0; tw_data <= 72'd0;
        end else begin
            arr_up_d   <= arr_rstn_p[1];
            t_ld_en_r  <= 1'b0; t_ld_len_r <= 1'b0; t_ld_bnd_r <= 1'b0;
            if (tgo) begin
                if (tw_pend) tw_err <= 1'b1;
                tw_pend <= 1'b1; tw_addr <= tg_addr; tw_bank <= tg_bank; tw_data <= tg_data;
            end
            if (ap_st != 3'd0) begin
                case (ap_st)
                3'd1: begin t_ld_len_r <= 1'b1; t_ld_bank_r <= 2'd0; t_ld_data_r <= {60'd0, r_tlen0}; end
                3'd2: begin t_ld_len_r <= 1'b1; t_ld_bank_r <= 2'd1; t_ld_data_r <= {60'd0, r_tlen1}; end
                3'd3: begin t_ld_len_r <= 1'b1; t_ld_bank_r <= 2'd2; t_ld_data_r <= {60'd0, r_tlen2}; end
                3'd4: begin t_ld_len_r <= 1'b1; t_ld_bank_r <= 2'd3; t_ld_data_r <= {60'd0, r_tlen3}; end
                default: begin t_ld_bnd_r <= 1'b1; t_ld_data_r <= {51'd0, r_tbnd}; end
                endcase
                ap_st <= (ap_st == 3'd5) ? 3'd0 : ap_st + 3'd1;
            end else if (tapply || (arr_rstn_p[1] && !arr_up_d)) begin
                ap_st <= 3'd1; n_apply <= n_apply + 16'd1;
            end else if (tw_pend && !tgo) begin
                t_ld_en_r <= 1'b1; t_ld_bank_r <= tw_bank; t_ld_addr_r <= tw_addr; t_ld_data_r <= tw_data;
                tw_pend <= 1'b0;
            end
        end
    end

    reg [3:0]  rb_cnt;
    reg        rb_done, rb_bad;
    reg [65:0] rb_q;
    always @(posedge clk) begin
        if (!rstn) begin
            rb_cnt <= 4'd0; rb_done <= 1'b0; rb_bad <= 1'b0; rb_q <= 66'd0;
        end else begin
            if (rb_go) begin rb_cnt <= 4'd8; rb_done <= 1'b0; rb_bad <= 1'b0; end
            else if (rb_cnt != 4'd0) begin
                rb_cnt <= rb_cnt - 4'd1;
                if (sch_busy || !arr_rstn_p[1]) rb_bad <= 1'b1;
                if (rb_cnt == 4'd1) begin
                    rb_q    <= {rb_lab_w[2*r_rbbank +: 2], rb_d_w[64*r_rbbank +: 64]};
                    rb_done <= 1'b1;
                end
            end
        end
    end
`endif

    reg        aw_en;
    reg [11:0] wa;
    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_awready <= 1'b0; s_axi_wready <= 1'b0; aw_en <= 1'b1; wa <= 12'd0;
        end else if (~s_axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
            s_axi_awready <= 1'b1; s_axi_wready <= 1'b1; wa <= s_axi_awaddr; aw_en <= 1'b0;
        end else begin
            s_axi_awready <= 1'b0; s_axi_wready <= 1'b0;
            if (s_axi_bready && s_axi_bvalid) aw_en <= 1'b1;
        end
    end
    wire wr_en = s_axi_awready & s_axi_wready & s_axi_awvalid & s_axi_wvalid;
    always @(posedge clk) begin
        if (!rstn) s_axi_bvalid <= 1'b0;
        else if (wr_en) s_axi_bvalid <= 1'b1;
        else if (s_axi_bready && s_axi_bvalid) s_axi_bvalid <= 1'b0;
    end
    assign s_axi_bresp = 2'b00;

    always @(posedge clk) begin
        if (!rstn) begin
            r_src <= 1'b0; r_run <= 1'b0; r_flush <= 1'b0; r_rec_en <= 1'b0; r_shift <= 3'd0;
            r_nsamp <= 48'd0; r_pace <= 8'd4; r_scratch <= 32'd0;
            r_waddr <= 12'd0; r_wdata <= 72'd0; r_wcnt <= 32'd0;
            r_exp_inst <= 6'd0; r_exp_ctx <= 5'd0; r_exp_idx <= 6'd0;
            clr_pulse <= 1'b0; wld_go <= 1'b0; pad_wr <= 1'b0; pad_val <= 16'd0;
`ifdef P3_TPL
            r_taddr <= 17'd0; r_tbank <= 2'd0; r_td <= 72'd0; r_twcnt <= 32'd0;
            tgo <= 1'b0; tg_addr <= 17'd0; tg_bank <= 2'd0; tg_data <= 72'd0;
            r_tlen0 <= 12'd0; r_tlen1 <= 12'd0; r_tlen2 <= 12'd0; r_tlen3 <= 12'd0;
            r_tbnd <= {7'd127, 7'd127, 7'd127};
            tapply <= 1'b0; trel <= 1'b0; rb_go <= 1'b0; r_rbaddr <= 17'd0; r_rbbank <= 2'd0;
`endif
        end else begin
            clr_pulse <= 1'b0; wld_go <= 1'b0; pad_wr <= 1'b0;
            if (wld_go) begin r_waddr <= r_waddr + 12'd1; r_wcnt <= r_wcnt + 32'd1; end
            if (clr_pulse) r_wcnt <= 32'd0;
`ifdef P3_TPL
            tgo <= 1'b0; tapply <= 1'b0; trel <= 1'b0; rb_go <= 1'b0;
            if (tgo) begin r_taddr <= r_taddr + 17'd1; r_twcnt <= r_twcnt + 32'd1; end
            if (clr_pulse) r_twcnt <= 32'd0;
`endif
            if (wr_en) begin
                case (wa[11:2])
                10'h001: begin
                    r_src    <= s_axi_wdata[0];
                    r_run    <= s_axi_wdata[1];
                    clr_pulse <= s_axi_wdata[2];
                    r_flush  <= s_axi_wdata[3];
                    r_rec_en <= s_axi_wdata[4];
                    r_shift  <= s_axi_wdata[10:8];
                end
                10'h00A: r_nsamp[31:0]  <= s_axi_wdata;
                10'h00B: r_nsamp[47:32] <= s_axi_wdata[15:0];
                10'h00C: r_pace <= s_axi_wdata[7:0];
                10'h016: begin pad_wr <= 1'b1; pad_val <= s_axi_wdata[15:0]; end
                10'h018: r_waddr <= s_axi_wdata[11:0];
                10'h019: r_wdata[31:0]  <= s_axi_wdata;
                10'h01A: r_wdata[63:32] <= s_axi_wdata;
                10'h01B: r_wdata[71:64] <= s_axi_wdata[7:0];
                10'h01C: wld_go <= 1'b1;
                10'h01D: begin
                    r_exp_inst <= s_axi_wdata[5:0];
                    r_exp_ctx  <= s_axi_wdata[12:8];
                    r_exp_idx  <= s_axi_wdata[21:16];
                end
                10'h027: r_scratch <= s_axi_wdata;
`ifdef P3_TPL
                10'h030: begin r_taddr <= s_axi_wdata[16:0]; r_tbank <= s_axi_wdata[21:20]; end
                10'h031: r_td[31:0]  <= s_axi_wdata;
                10'h032: r_td[63:32] <= s_axi_wdata;
                10'h033: begin
                    r_td[71:64] <= s_axi_wdata[7:0];
                    tgo <= 1'b1; tg_addr <= r_taddr; tg_bank <= r_tbank;
                    tg_data <= {s_axi_wdata[7:0], r_td[63:0]};
                end
                10'h035: begin r_tlen0 <= s_axi_wdata[11:0]; r_tlen1 <= s_axi_wdata[27:16]; end
                10'h036: begin r_tlen2 <= s_axi_wdata[11:0]; r_tlen3 <= s_axi_wdata[27:16]; end
                10'h037: r_tbnd <= s_axi_wdata[20:0];
                10'h038: begin tapply <= s_axi_wdata[0]; trel <= s_axi_wdata[1]; end
                10'h039: begin r_rbaddr <= s_axi_wdata[16:0]; r_rbbank <= s_axi_wdata[21:20]; rb_go <= 1'b1; end
`endif
                default: ;
                endcase
            end
        end
    end

    reg [11:0] ra;
    reg        ra_v, rv_pend, rbusy;
    reg [31:0] rd_reg, rd_row, rd_nw;
    reg [1:0]  rd_grp;
    reg [31:0] sh_cyc_hi, sh_samp_hi, sh_tcyc_hi;
    wire [5:0] ridx = ra[7:2];
    wire [63:0] dbuf_ovf64 = {{(63-N){1'b0}}, dbuf_ovf};
`ifdef P3_TPL
    wire       ovw_any = rs_ovw | wn_ovw | tp_ovw;
`else
    wire       ovw_any = rs_ovw | wn_ovw;
`endif
    wire [7:0] sts = {starve_seen, |lovf_bin, ovw_any, multi_seen, drop_seen,
                      ps == P_FILL, ps == P_DONE, ps == P_RUN};
    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_arready <= 1'b0; s_axi_rvalid <= 1'b0; s_axi_rdata <= 32'd0;
            ra <= 12'd0; ra_v <= 1'b0; rv_pend <= 1'b0; rbusy <= 1'b0;
            rd_reg <= 32'd0; rd_row <= 32'd0; rd_nw <= 32'd0;
            rd_grp <= 2'd0; sh_cyc_hi <= 32'd0; sh_samp_hi <= 32'd0; sh_tcyc_hi <= 32'd0;
        end else begin
            s_axi_arready <= 1'b0;
            ra_v    <= 1'b0;
            rv_pend <= ra_v;
            if (s_axi_arvalid && !s_axi_arready && !rbusy) begin
                s_axi_arready <= 1'b1;
                ra    <= s_axi_araddr;
                ra_v  <= 1'b1;
                rbusy <= 1'b1;
            end
            if (ra_v) begin
                rd_grp <= ra[11:8] == 4'h1 ? 2'd1 : ra[11:8] == 4'h2 ? 2'd2 : 2'd0;
                rd_row <= (ridx < NR) ? id_row[ridx*32 +: 32] : 32'd0;
                rd_nw  <= (ridx < NR) ? {16'd0, id_nwin[ridx*16 +: 16]} : 32'd0;
                case (ra[9:2])
                8'h00: rd_reg <= ID_CODE;
                8'h01: rd_reg <= {21'd0, r_shift, 3'd0, r_rec_en, r_flush, 1'b0, r_run, r_src};
                8'h02: rd_reg <= {13'd0, |dbuf_ovf, trk_overflow, sch_busy, 8'd0, sts};
                8'h03: rd_reg <= {VERSION, REC8, REP8, N8};
                8'h04: begin rd_reg <= cyc[31:0];      sh_cyc_hi  <= cyc[63:32];       end
                8'h05: rd_reg <= sh_cyc_hi;
                8'h06: begin rd_reg <= samp_cnt[31:0]; sh_samp_hi <= {16'd0, samp_cnt[47:32]}; end
                8'h07: rd_reg <= sh_samp_hi;
                8'h08: begin rd_reg <= tcyc[31:0];     sh_tcyc_hi <= tcyc[63:32];      end
                8'h09: rd_reg <= sh_tcyc_hi;
                8'h0A: rd_reg <= r_nsamp[31:0];
                8'h0B: rd_reg <= {16'd0, r_nsamp[47:32]};
                8'h0C: rd_reg <= {24'd0, pace};
                8'h0D: rd_reg <= starve;
                8'h0E: rd_reg <= lovf_bin;
                8'h0F: rd_reg <= n_rec;
                8'h10: rd_reg <= n_drop;
                8'h11: rd_reg <= n_desc;
                8'h12: rd_reg <= n_route;
                8'h13: rd_reg <= n_swp;
                8'h14: rd_reg <= n_res;
                8'h15: rd_reg <= n_win;
                8'h16: rd_reg <= {16'd0, pad_left};
                8'h17: rd_reg <= {{(31-REP_AW){1'b0}}, rep_rused};
                8'h18: rd_reg <= {20'd0, r_waddr};
                8'h19: rd_reg <= r_wdata[31:0];
                8'h1A: rd_reg <= r_wdata[63:32];
                8'h1B: rd_reg <= {24'd0, r_wdata[71:64]};
                8'h1C: rd_reg <= r_wcnt;
                8'h1D: rd_reg <= {10'd0, r_exp_idx, 3'd0, r_exp_ctx, 2'd0, r_exp_inst};
                8'h1E: rd_reg <= {{(32-`SCR_W){exp_val[`SCR_W-1]}}, exp_val};
                8'h1F: rd_reg <= {24'd0, co_cs2};
                8'h20: rd_reg <= win_total;
                8'h21: rd_reg <= win_gapped;
                8'h22: rd_reg <= n_bind;
                8'h23: rd_reg <= n_hop;
                8'h24: rd_reg <= n_overflow;
                8'h25: rd_reg <= {{(31-`NTRK_LOG){1'b0}}, ring_n};
                8'h26: rd_reg <= dbuf_ovf64[31:0];
                8'h27: rd_reg <= r_scratch;
                8'h28: rd_reg <= dbuf_ovf64[63:32];
`ifdef P3_TPL
                8'h30: rd_reg <= {10'd0, r_tbank, 3'd0, r_taddr};
                8'h31: rd_reg <= r_td[31:0];
                8'h32: rd_reg <= r_td[63:32];
                8'h33: rd_reg <= {24'd0, r_td[71:64]};
                8'h34: rd_reg <= r_twcnt;
                8'h35: rd_reg <= {4'd0, r_tlen1, 4'd0, r_tlen0};
                8'h36: rd_reg <= {4'd0, r_tlen3, 4'd0, r_tlen2};
                8'h37: rd_reg <= {11'd0, r_tbnd};
                8'h38: rd_reg <= {7'd0, tw_err, 3'd0, arr_rst_req, 3'd0, (ap_st != 3'd0), n_apply};
                8'h39: rd_reg <= {10'd0, r_rbbank, 3'd0, r_rbaddr};
                8'h3A: rd_reg <= rb_q[31:0];
                8'h3B: rd_reg <= rb_q[63:32];
                8'h3C: rd_reg <= {rb_done, rb_bad, 28'd0, rb_q[65:64]};
                8'h3D: rd_reg <= {8'h54, TW8, TPB16};
                8'h3E: rd_reg <= n_tpl;
`endif
                default: rd_reg <= 32'd0;
                endcase
            end
            if (rv_pend) begin
                s_axi_rvalid <= 1'b1;
                s_axi_rdata  <= (rd_grp == 2'd1) ? rd_row : (rd_grp == 2'd2) ? rd_nw : rd_reg;
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0;
                rbusy        <= 1'b0;
            end
        end
    end
    assign s_axi_rresp = 2'b00;
endmodule

`default_nettype wire
