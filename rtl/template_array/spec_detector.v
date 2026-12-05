// spec_detector.v -- Spectral detector: noise floor, channel occupancy, runs, 32 tracks and link descriptors.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module spec_detector (
    input  wire                    clk,
    input  wire                    rstn,

    input  wire                    ch_valid,
    input  wire [`M_CH_LOG-1:0]    ch_idx,
    input  wire signed [`IQ_W-1:0] ch_i,
    input  wire signed [`IQ_W-1:0] ch_q,
    input  wire                    frame_done,
    input  wire [31:0]             frame_ts,
    input  wire                    gap_in_frame,

    output reg                     pix_valid,
    output reg  [`M_CH_LOG-1:0]    pix_idx,
    output reg  [7:0]              pix_raw,
    output reg  signed [7:0]       pix_snr,
    output reg                     pix_row_last,
    output reg                     spec_frame,
    output reg  [31:0]             spec_ts,
    output reg                     spec_gap,

    output reg                     desc_valid,
    output reg  [`DESC_W-1:0]      desc,
    output reg                     trk_overflow
);

    wire signed [2*`IQ_W-1:0] mi = ch_i * ch_i;
    wire signed [2*`IQ_W-1:0] mq = ch_q * ch_q;
    wire [2*`IQ_W:0]          mag2 = {1'b0, mi} + {1'b0, mq};

    function [7:0] log8;
        input [32:0] v;
        integer p;
        reg [4:0] msb;
        reg [2:0] fr;
        reg [32:0] s;
        begin
            msb = 5'd0;
            for (p = 0; p < 33; p = p + 1)
                if (v[p]) msb = p[4:0];
            s  = v << (31 - msb);
            fr = (v == 0) ? 3'd0 : s[30:28];
            log8 = (v == 0) ? 8'd0 : {msb, fr};
        end
    endfunction

    wire [7:0] lg = log8({1'b0, mag2[2*`IQ_W-1:0]});

    reg  [1:0] p1_v;
    reg  [`M_CH_LOG-1:0] p1_idx;
    reg  [7:0] p1_lg;
    always @(posedge clk) begin
        if (!rstn) begin p1_v <= 2'd0; p1_idx <= 0; p1_lg <= 8'd0; end
        else begin
            p1_v   <= {p1_v[0], ch_valid};
            p1_idx <= ch_idx;
            p1_lg  <= lg;
        end
    end

    reg [10:0] acc  [0:`M_CH-1];
    reg [2:0]  sub;
    wire       row_last_sub = (sub == `SPEC_DECIM-1);

    reg [11:0] nf   [0:`M_CH-1];
    reg        occ  [0:`M_CH-1];

    reg [31:0] row_ts;
    reg        row_gap;
    reg        row_go;

    reg  [10:0] acc_q;
    reg  [11:0] nf_q;
    reg         occ_q;
    always @(posedge clk) begin
        acc_q <= acc[ch_idx];
        nf_q  <= nf[ch_idx];
        occ_q <= occ[ch_idx];
    end
    wire [10:0] acc_nx = acc_q + {3'b000, p1_lg};
    wire [7:0]  pixv   = acc_nx[10:3];
    wire [7:0]  nfi    = nf_q[11:4];
    wire        occ_c  = occ_q;
    wire        occ_nx = occ_c ? (pixv > (nfi + `THR_LO))
                               : (pixv > (nfi + `THR_HI));
    wire signed [9:0] snr10 = $signed({2'b00, pixv}) - $signed({2'b00, nfi});
    wire signed [7:0] snr8  = (snr10 >  127) ?  8'sd127 :
                              (snr10 < -128) ? -8'sd128 : snr10[7:0];

    wire signed [16:0] nf_e = $signed({5'b0, pixv, 4'b0}) - $signed({5'b0, nf_q});
    wire signed [16:0] nf_s = $signed({5'b0, nf_q}) + (nf_e >>> `NF_ALPHA);
    wire [11:0]        nf_nx = (nf_s < 17'sd0)    ? 12'd0   :
                               (nf_s > 17'sd4095) ? 12'hFFF : nf_s[11:0];

    wire signed [16:0] nf_se = $signed({5'b0, nf_q}) + (nf_e >>> `NF_ESC_ALPHA);
    wire [11:0]        nf_nx_esc = (nf_se < 17'sd0)    ? 12'd0   :
                                   (nf_se > 17'sd4095) ? 12'hFFF : nf_se[11:0];
    reg  [7:0]         occ_cnt;
    reg                nf_esc;
    wire [7:0]         occ_cnt_nx = ((p1_idx == 0) ? 8'd0 : occ_cnt) + {7'd0, occ_nx};

    reg [`M_CH_LOG-1:0] run_lo [0:`B_MAX-1];
    reg [`M_CH_LOG-1:0] run_hi [0:`B_MAX-1];
    reg [7:0]           run_pw [0:`B_MAX-1];
    reg [6:0]           nrun;
    reg                 in_run;
    reg [`M_CH_LOG-1:0] cur_lo, cur_hi;
    reg [7:0]           cur_pw;
    reg [2:0]           gapc;

    reg [7:0]           rb_p [0:`M_CH-1];
    reg                 rb_o [0:`M_CH-1];

    integer k;
    always @(posedge clk) begin
        if (!rstn) begin
            sub <= 3'd0; nrun <= 7'd0; in_run <= 1'b0; gapc <= 3'd0;
            row_go <= 1'b0; row_ts <= 32'd0; row_gap <= 1'b0;
            occ_cnt <= 8'd0; nf_esc <= 1'b0;
            cur_lo <= 0; cur_hi <= 0; cur_pw <= 8'd0;
            for (k = 0; k < `M_CH; k = k + 1) begin
                acc[k] <= 11'd0; nf[k] <= 12'h400; occ[k] <= 1'b0;
            end
        end else begin
            row_go <= 1'b0;
            if (p1_v[0]) begin
                if (row_last_sub) begin
                    acc[p1_idx] <= 11'd0;
                    occ[p1_idx] <= occ_nx;
                    if (nf_esc)       nf[p1_idx] <= nf_nx_esc;
                    else if (!occ_nx) nf[p1_idx] <= nf_nx;
                    occ_cnt <= occ_cnt_nx;
                    if (p1_idx == `M_CH-1) nf_esc <= (occ_cnt_nx > `NF_ESC_OCC);

                    if (p1_idx == 0) begin
                        nrun   <= 7'd0;
                        in_run <= 1'b0;
                        gapc   <= 3'd0;
                    end
                    if (occ_nx) begin
                        if (!in_run || (p1_idx == 0)) begin
                            in_run <= 1'b1;
                            cur_lo <= p1_idx;
                            cur_pw <= pixv;
                        end else if (pixv > cur_pw) begin
                            cur_pw <= pixv;
                        end
                        cur_hi <= p1_idx;
                        gapc   <= 3'd0;
                    end else if (in_run && (p1_idx != 0)) begin
                        if (gapc >= `MERGE_GAP) begin
                            in_run <= 1'b0;
                            if (nrun < `B_MAX) begin
                                run_lo[nrun] <= cur_lo;
                                run_hi[nrun] <= cur_hi;
                                run_pw[nrun] <= cur_pw;
                                nrun <= nrun + 7'd1;
                            end
                        end else begin
                            gapc <= gapc + 3'd1;
                        end
                    end
                    if (p1_idx == `M_CH-1) begin

                        if (occ_nx || in_run) begin
                            if (nrun < `B_MAX) begin
                                run_lo[nrun] <= in_run ? cur_lo : p1_idx;
                                run_hi[nrun] <= occ_nx ? p1_idx : cur_hi;
                                run_pw[nrun] <= (occ_nx && (pixv > cur_pw)) ? pixv : cur_pw;
                                nrun <= nrun + 7'd1;
                            end
                        end
                        row_go  <= 1'b1;
                        row_ts  <= frame_ts;
                        row_gap <= gap_in_frame;
                    end
                end else begin
                    acc[p1_idx] <= acc_nx;
                end
            end

            if (p1_v[0] && (p1_idx == `M_CH-1))
                sub <= row_last_sub ? 3'd0 : (sub + 3'd1);
        end
    end

    always @(posedge clk)
        if (p1_v[0] && row_last_sub) begin rb_p[p1_idx] <= pixv; rb_o[p1_idx] <= occ_nx; end

    localparam SP_IDLE = 3'd0, SP_LOAD = 3'd1, SP_SCAN = 3'd2, SP_EMIT = 3'd3, SP_EMIT2 = 3'd4;
    reg [`M_CH_LOG-1:0] s2_lo [0:`B_MAX-1];
    reg [`M_CH_LOG-1:0] s2_hi [0:`B_MAX-1];
    reg [7:0]           s2_pw [0:`B_MAX-1];
    reg [6:0]           n2;
    reg                 sp_rdy;
    reg [2:0]           sp_st;
    reg [6:0]           sk;
    reg [`M_CH_LOG-1:0] sp_lo, sp_hi, sp_a, sp_b, sp_ch, sp_m;
    reg [7:0]           sp_pw, sp_pmax, sp_min, sp_lpw, sp_after;
    reg                 sp_hm;
    wire [`M_CH_LOG-1:0] k_lo   = run_lo[sk[5:0]];
    wire [`M_CH_LOG-1:0] k_hi   = run_hi[sk[5:0]];
    wire [7:0]           k_pw   = run_pw[sk[5:0]];
    wire [7:0]           k_span = {1'b0, k_hi} - {1'b0, k_lo} + 8'd1;
    wire [7:0]           k_t1   = k_span / 8'd3;
    wire [8:0]           k_t2   = ({1'b0, k_span} << 1) / 9'd3;
    wire                 k_wide = (`SPLIT_W != 0) && (k_span >= `SPLIT_W);
    wire [7:0]           rp     = rb_p[sp_ch];
    wire                 ro     = rb_o[sp_ch];
    wire [7:0]           sp_mn  = (sp_lpw < sp_after) ? sp_lpw : sp_after;
    wire                 sp_ok2 = ({1'b0, sp_mn} >= ({1'b0, sp_min} + `SPLIT_WD));

    always @(posedge clk) begin
        if (!rstn) begin
            sp_st <= SP_IDLE; sk <= 7'd0; n2 <= 7'd0; sp_rdy <= 1'b0;
            sp_lo <= 0; sp_hi <= 0; sp_a <= 0; sp_b <= 0; sp_ch <= 0; sp_m <= 0;
            sp_pw <= 8'd0; sp_pmax <= 8'd0; sp_min <= 8'd0; sp_lpw <= 8'd0; sp_after <= 8'd0;
            sp_hm <= 1'b0;
        end else begin
            case (sp_st)
            SP_IDLE:  if (row_go) begin
                          sp_st <= SP_LOAD; sk <= 7'd0; n2 <= 7'd0; sp_rdy <= 1'b0;
                      end
            SP_LOAD:  if (sk >= nrun) begin
                          sp_st <= SP_IDLE; sp_rdy <= 1'b1;
                      end else if (!k_wide) begin
                          if (n2 < `B_MAX) begin
                              s2_lo[n2[5:0]] <= k_lo; s2_hi[n2[5:0]] <= k_hi; s2_pw[n2[5:0]] <= k_pw;
                              n2 <= n2 + 7'd1;
                          end
                          sk <= sk + 7'd1;
                      end else begin
                          sp_lo <= k_lo; sp_hi <= k_hi; sp_pw <= k_pw;
                          sp_a  <= k_lo + k_t1[6:0];
                          sp_b  <= k_lo + k_t2[6:0];
                          sp_ch <= k_lo; sp_pmax <= 8'd0; sp_hm <= 1'b0; sp_after <= 8'd0;
                          sp_st <= SP_SCAN;
                      end
            SP_SCAN:  begin

                          if ((sp_ch >= sp_a) && (sp_ch <= sp_b) && (!sp_hm || (rp < sp_min))) begin
                              sp_min <= rp; sp_m <= sp_ch; sp_lpw <= sp_pmax; sp_after <= 8'd0;
                              sp_hm  <= 1'b1;
                          end else if (sp_hm && ro && (rp > sp_after)) begin
                              sp_after <= rp;
                          end
                          if (ro && (rp > sp_pmax)) sp_pmax <= rp;
                          if (sp_ch == sp_hi) sp_st <= SP_EMIT;
                          sp_ch <= sp_ch + 1'b1;
                      end
            SP_EMIT:  if (sp_ok2) begin
                          if (n2 < `B_MAX) begin
                              s2_lo[n2[5:0]] <= sp_lo; s2_hi[n2[5:0]] <= sp_m - 1'b1; s2_pw[n2[5:0]] <= sp_lpw;
                              n2 <= n2 + 7'd1;
                          end
                          sp_st <= SP_EMIT2;
                      end else begin
                          if (n2 < `B_MAX) begin
                              s2_lo[n2[5:0]] <= sp_lo; s2_hi[n2[5:0]] <= sp_hi; s2_pw[n2[5:0]] <= sp_pw;
                              n2 <= n2 + 7'd1;
                          end
                          sk <= sk + 7'd1; sp_st <= SP_LOAD;
                      end
            SP_EMIT2: begin
                          if (n2 < `B_MAX) begin
                              s2_lo[n2[5:0]] <= sp_m + 1'b1; s2_hi[n2[5:0]] <= sp_hi; s2_pw[n2[5:0]] <= sp_after;
                              n2 <= n2 + 7'd1;
                          end
                          sk <= sk + 7'd1; sp_st <= SP_LOAD;
                      end
            default:  sp_st <= SP_IDLE;
            endcase
        end
    end

    always @(posedge clk) begin
        if (!rstn) begin
            pix_valid <= 1'b0; pix_idx <= 0; pix_raw <= 8'd0; pix_snr <= 8'sd0;
            pix_row_last <= 1'b0; spec_frame <= 1'b0; spec_ts <= 32'd0;
            spec_gap <= 1'b0;
        end else begin
            pix_valid    <= p1_v[0] && row_last_sub;
            pix_idx      <= p1_idx;
            pix_raw      <= pixv;
            pix_snr      <= snr8;
            pix_row_last <= p1_v[0] && row_last_sub && (p1_idx == `M_CH-1);
            spec_frame   <= p1_v[0] && row_last_sub && (p1_idx == 0);
            spec_ts      <= frame_ts;
            spec_gap     <= gap_in_frame;
        end
    end

    localparam S_IDLE = 2'd0, S_AGE = 2'd1, S_ASSOC = 2'd2, S_WSPL = 2'd3;

    reg [1:0]            st;
    reg [`NTRK_LOG:0]    ai;
    reg [6:0]            ri;
    reg                  tv   [0:`NTRK-1];
    reg [`M_CH_LOG-1:0]  tlo  [0:`NTRK-1];
    reg [`M_CH_LOG-1:0]  thi  [0:`NTRK-1];
    reg [2:0]            tms  [0:`NTRK-1];
    reg                  tsn  [0:`NTRK-1];
    reg [31:0]           lat_ts;
    reg                  lat_gap;

    wire [`M_CH_LOG-1:0] rlo = (`SPLIT_W != 0) ? s2_lo[ri[5:0]] : run_lo[ri[5:0]];
    wire [`M_CH_LOG-1:0] rhi = (`SPLIT_W != 0) ? s2_hi[ri[5:0]] : run_hi[ri[5:0]];
    wire [7:0]           rpw = (`SPLIT_W != 0) ? s2_pw[ri[5:0]] : run_pw[ri[5:0]];
    wire [6:0]           nrt = (`SPLIT_W != 0) ? n2 : nrun;
    wire                 spl_ready = (`SPLIT_W == 0) || sp_rdy;

    wire [`NTRK-1:0] hitv;
    wire [`NTRK-1:0] freev;
    genvar t;
    generate
        for (t = 0; t < `NTRK; t = t + 1) begin : MATCH
            assign hitv[t]  = tv[t] && (rlo <= thi[t]) && (rhi >= tlo[t]);
            assign freev[t] = ~tv[t];
        end
    endgenerate

    function [`NTRK_LOG-1:0] penc;
        input [`NTRK-1:0] v;
        integer i;
        begin
            penc = {`NTRK_LOG{1'b0}};
            for (i = `NTRK-1; i >= 0; i = i - 1)
                if (v[i]) penc = i[`NTRK_LOG-1:0];
        end
    endfunction

    wire [`NTRK_LOG-1:0] hit_id  = penc(hitv);
    wire [`NTRK_LOG-1:0] free_id = penc(freev);
    wire                 has_hit = |hitv;
    wire                 has_fre = |freev;
    wire                 moved   = (tlo[hit_id] != rlo) || (thi[hit_id] != rhi);

    integer m;
    always @(posedge clk) begin
        if (!rstn) begin
            st <= S_IDLE; ai <= 0; ri <= 0;
            desc_valid <= 1'b0; desc <= {`DESC_W{1'b0}};
            trk_overflow <= 1'b0; lat_ts <= 32'd0; lat_gap <= 1'b0;
            for (m = 0; m < `NTRK; m = m + 1) begin
                tv[m] <= 1'b0; tlo[m] <= 0; thi[m] <= 0;
                tms[m] <= 3'd0; tsn[m] <= 1'b0;
            end
        end else begin
            desc_valid <= 1'b0;
            case (st)
            S_IDLE: if (row_go) begin
                        st      <= S_AGE;
                        ai      <= 0;
                        ri      <= 0;
                        lat_ts  <= row_ts;
                        lat_gap <= row_gap;
                    end
            S_AGE:  begin
                        if (tv[ai[`NTRK_LOG-1:0]]) begin
                            if (tsn[ai[`NTRK_LOG-1:0]]) begin
                                tms[ai[`NTRK_LOG-1:0]] <= 3'd0;
                            end else if (tms[ai[`NTRK_LOG-1:0]] >= `MISS_MAX) begin
                                tv[ai[`NTRK_LOG-1:0]] <= 1'b0;
                                desc_valid <= 1'b1;
                                desc <= {1'b0, 1'b1, 1'b0,
                                         ai[`NTRK_LOG-1:0],
                                         tlo[ai[`NTRK_LOG-1:0]],
                                         thi[ai[`NTRK_LOG-1:0]],
                                         8'd0, 2'b00, lat_ts};
                            end else begin
                                tms[ai[`NTRK_LOG-1:0]] <= tms[ai[`NTRK_LOG-1:0]] + 3'd1;
                            end
                        end
                        tsn[ai[`NTRK_LOG-1:0]] <= 1'b0;
                        if (ai == `NTRK-1) begin st <= spl_ready ? S_ASSOC : S_WSPL; ai <= 0; end
                        else                     ai <= ai + 1'b1;
                    end
            S_WSPL: if (spl_ready) st <= S_ASSOC;
            S_ASSOC: begin
                        if (ri >= nrt) begin
                            st <= S_IDLE;
                        end else begin
                            if (has_hit) begin
                                tlo[hit_id] <= rlo;
                                thi[hit_id] <= rhi;
                                tsn[hit_id] <= 1'b1;
                                desc_valid  <= 1'b1;
                                desc <= {1'b0, 1'b0, moved,
                                         hit_id, rlo, rhi, rpw, 2'b00, lat_ts};
                            end else if (has_fre) begin
                                tv [free_id] <= 1'b1;
                                tlo[free_id] <= rlo;
                                thi[free_id] <= rhi;
                                tms[free_id] <= 3'd0;
                                tsn[free_id] <= 1'b1;
                                desc_valid   <= 1'b1;
                                desc <= {1'b1, 1'b0, 1'b0,
                                         free_id, rlo, rhi, rpw, 2'b00, lat_ts};
                            end else begin
                                trk_overflow <= 1'b1;
                            end
                            ri <= ri + 7'd1;
                        end
                    end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
