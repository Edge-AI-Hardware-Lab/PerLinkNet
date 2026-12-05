// pfb_channelizer.v -- 128-channel polyphase filter bank, 8 taps per branch, 18-bit coefficients.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module pfb_channelizer #(
    parameter CFILE  = "pfb_coefw.hex",
    parameter TWFILE = "fft_tw.hex",

    parameter integer ROT = 0
)(
    input  wire                     clk,
    input  wire                     rstn,

    input  wire                     in_valid,
    input  wire signed [`IQ_W-1:0]  in_i,
    input  wire signed [`IQ_W-1:0]  in_q,

    output reg                      ch_valid,
    output reg  [`M_CH_LOG-1:0]     ch_idx,
    output reg  signed [`IQ_W-1:0]  ch_i,
    output reg  signed [`IQ_W-1:0]  ch_q,
    output reg                      frame_start,
    output reg                      frame_done,
    output reg  [31:0]              frame_ts
);
    localparam integer TW = `PFB_CW;
    localparam integer FW = 18;

    reg [`PFB_TAPS*TW-1:0] hrom [0:`M_CH-1];
    initial $readmemh(CFILE, hrom);

    reg [`M_CH_LOG-1:0] jcnt;
    reg                 cbank;
    reg [31:0]          fr_cnt;
    reg                 frame_tick;

    reg [2*`IQ_W-1:0]   cur0 [0:`M_CH-1];
    reg [2*`IQ_W-1:0]   cur1 [0:`M_CH-1];

    wire [`M_CH_LOG-1:0] bwr = jcnt;

    always @(posedge clk) begin
        if (!rstn) begin
            jcnt       <= {`M_CH_LOG{1'b0}};
            cbank      <= 1'b0;
            fr_cnt     <= 32'd0;
            frame_tick <= 1'b0;
        end else begin
            frame_tick <= 1'b0;
            if (in_valid) begin
                if (!cbank) cur0[bwr] <= {in_q, in_i};
                else        cur1[bwr] <= {in_q, in_i};
                jcnt <= jcnt + 1'b1;
                if (jcnt == `M_CH-1) begin
                    cbank      <= ~cbank;
                    fr_cnt     <= fr_cnt + 32'd1;
                    frame_tick <= 1'b1;
                end
            end
        end
    end

    reg [(`PFB_TAPS-1)*2*`IQ_W-1:0] xbuf [0:`M_CH-1];

    reg                   fpass;
    reg [`M_CH_LOG-1:0]   bcnt;
    reg                   rbank;
    reg [31:0]            fpass_ts;

    reg                   s1_v;
    reg [`M_CH_LOG-1:0]   s1_b;
    reg [(`PFB_TAPS-1)*2*`IQ_W-1:0] s1_x;
    reg [2*`IQ_W-1:0]     s1_c;
    reg [`PFB_TAPS*TW-1:0] s1_h;

    always @(posedge clk) begin
        if (!rstn) begin
            fpass <= 1'b0; bcnt <= {`M_CH_LOG{1'b0}}; rbank <= 1'b0;
            s1_v  <= 1'b0; fpass_ts <= 32'd0;
        end else begin
            s1_v <= 1'b0;
            if (frame_tick) begin
                fpass    <= 1'b1;
                bcnt     <= {`M_CH_LOG{1'b0}};
                rbank    <= ~cbank;
                fpass_ts <= fr_cnt;
            end
            if (fpass) begin
                s1_v <= 1'b1;
                s1_b <= bcnt;
                s1_x <= xbuf[bcnt];
                s1_c <= rbank ? cur1[bcnt] : cur0[bcnt];
                s1_h <= hrom[bcnt];
                if (bcnt == `M_CH-1) fpass <= 1'b0;
                bcnt <= bcnt + 1'b1;
            end

            if (s1_v) xbuf[s1_b] <= {s1_x[(`PFB_TAPS-2)*2*`IQ_W-1:0], s1_c};
        end
    end

    wire signed [TW-1:0]    hh  [0:`PFB_TAPS-1];
    wire signed [`IQ_W-1:0] xxi [0:`PFB_TAPS-1];
    wire signed [`IQ_W-1:0] xxq [0:`PFB_TAPS-1];
    wire signed [`IQ_W+TW-1:0] pi_ [0:`PFB_TAPS-1];
    wire signed [`IQ_W+TW-1:0] pq_ [0:`PFB_TAPS-1];

    reg f1_v, f2_v, f3_v, f4_v;
    always @(posedge clk) begin
        if (!rstn) begin
            f1_v <= 1'b0; f2_v <= 1'b0; f3_v <= 1'b0; f4_v <= 1'b0;
        end else begin
            f1_v <= s1_v; f2_v <= f1_v; f3_v <= f2_v; f4_v <= f3_v;
        end
    end

    genvar t;
    generate
        for (t = 0; t < `PFB_TAPS; t = t + 1) begin : TAP
            assign hh[t]  = s1_h[TW*t +: TW];
            assign xxi[t] = (t == 0) ? s1_c[`IQ_W-1:0]
                                     : s1_x[2*`IQ_W*(t-1) +: `IQ_W];
            assign xxq[t] = (t == 0) ? s1_c[2*`IQ_W-1:`IQ_W]
                                     : s1_x[2*`IQ_W*(t-1)+`IQ_W +: `IQ_W];
            reg signed [TW-1:0]         a_h;
            reg signed [`IQ_W-1:0]      a_i, a_q;
            reg signed [`IQ_W+TW-1:0]   m_i, m_q;
            always @(posedge clk) begin
                if (s1_v) begin a_h <= hh[t]; a_i <= xxi[t]; a_q <= xxq[t]; end
                if (f1_v) begin m_i <= a_i * a_h;  m_q <= a_q * a_h;       end
            end
            assign pi_[t] = m_i;
            assign pq_[t] = m_q;
        end
    endgenerate

    localparam integer SW = `IQ_W + TW + 3;
    function signed [SW-1:0] gx;
        input signed [`IQ_W+TW-1:0] p;
        begin gx = {{3{p[`IQ_W+TW-1]}}, p}; end
    endfunction

    reg signed [SW-1:0] f3_i0, f3_i1, f3_i2, f3_i3, f3_q0, f3_q1, f3_q2, f3_q3;
    reg signed [SW-1:0] f4_i0, f4_i1, f4_q0, f4_q1;
    always @(posedge clk) begin
        if (f2_v) begin
            f3_i0 <= gx(pi_[0]) + gx(pi_[1]);  f3_i1 <= gx(pi_[2]) + gx(pi_[3]);
            f3_i2 <= gx(pi_[4]) + gx(pi_[5]);  f3_i3 <= gx(pi_[6]) + gx(pi_[7]);
            f3_q0 <= gx(pq_[0]) + gx(pq_[1]);  f3_q1 <= gx(pq_[2]) + gx(pq_[3]);
            f3_q2 <= gx(pq_[4]) + gx(pq_[5]);  f3_q3 <= gx(pq_[6]) + gx(pq_[7]);
        end
        if (f3_v) begin
            f4_i0 <= f3_i0 + f3_i1;  f4_i1 <= f3_i2 + f3_i3;
            f4_q0 <= f3_q0 + f3_q1;  f4_q1 <= f3_q2 + f3_q3;
        end
    end
    wire signed [SW-1:0] sum_i = f4_i0 + f4_i1;
    wire signed [SW-1:0] sum_q = f4_q0 + f4_q1;

    wire signed [SW-18:0] fi_ = sum_i >>> 17;
    wire signed [SW-18:0] fq_ = sum_q >>> 17;

    function signed [FW-1:0] sat18;
        input signed [SW-18:0] v;
        begin
            if      (v >  ((1 << (FW-1)) - 1)) sat18 =  ((1 << (FW-1)) - 1);
            else if (v < -(1 << (FW-1)))       sat18 = -(1 << (FW-1));
            else                               sat18 = v[FW-1:0];
        end
    endfunction

    reg                 fft_v;
    reg signed [FW-1:0] fft_r, fft_ii;
    always @(posedge clk) begin
        if (!rstn) begin
            fft_v <= 1'b0; fft_r <= {FW{1'b0}}; fft_ii <= {FW{1'b0}};
        end else begin
            fft_v  <= f4_v;
            if (f4_v) begin
                fft_r  <= sat18(fi_);
                fft_ii <= sat18(fq_);
            end
        end
    end

    wire                bank_done;
    reg  [`M_CH_LOG-1:0] rd_idx;
    localparam [`M_CH_LOG-1:0] ROTV = ROT;
    wire [`M_CH_LOG-1:0] rd_bin = rd_idx + ROTV;
    wire signed [FW-1:0] rd_r, rd_i;

    fft128_sdf #(.W(FW), .TWFILE(TWFILE)) u_fft (
        .clk(clk), .rstn(rstn),
        .in_valid(fft_v), .in_r(fft_r), .in_i(fft_ii),
        .bank_done(bank_done),
        .rd_idx(rd_bin), .rd_r(rd_r), .rd_i(rd_i));

    reg        rd_run;
    reg [31:0] rd_ts, pend_ts;
    reg        rd_v_d;
    reg [`M_CH_LOG-1:0] rd_idx_d;

    reg signed [FW-1:0] rd_r_d, rd_i_d;

    always @(posedge clk) begin
        if (!rstn) pend_ts <= 32'd0;
        else if (s1_v && (s1_b == 0)) pend_ts <= fpass_ts;
    end

    localparam integer FILT_XLAT = 4;
    localparam integer FFT_XLAT  = 21;
    localparam integer XLAT      = FILT_XLAT + FFT_XLAT;
    generate
        if (XLAT != `PFB_XLAT) begin : PFB_XLAT_MISMATCH

            pfb_xlat_define_does_not_match_the_rtl u_stop ();
        end
    endgenerate

    reg [31:0] pts_dly [0:XLAT-1];
    integer kd;
    initial for (kd = 0; kd < XLAT; kd = kd + 1) pts_dly[kd] = 32'd0;
    always @(posedge clk) begin
        pts_dly[0] <= pend_ts;
        for (kd = 1; kd < XLAT; kd = kd + 1) pts_dly[kd] <= pts_dly[kd-1];
    end
    wire [31:0] pend_ts_x = pts_dly[XLAT-1];

    always @(posedge clk) begin
        if (!rstn) begin
            rd_run <= 1'b0; rd_idx <= {`M_CH_LOG{1'b0}}; rd_ts <= 32'd0;
            rd_v_d <= 1'b0; rd_idx_d <= {`M_CH_LOG{1'b0}};
            rd_r_d <= {FW{1'b0}}; rd_i_d <= {FW{1'b0}};
            ch_valid <= 1'b0; frame_start <= 1'b0; frame_done <= 1'b0;
            ch_idx <= {`M_CH_LOG{1'b0}}; ch_i <= {`IQ_W{1'b0}}; ch_q <= {`IQ_W{1'b0}};
            frame_ts <= 32'd0;
        end else begin
            frame_done <= 1'b0;
            if (bank_done && !rd_run) begin
                rd_run <= 1'b1;
                rd_idx <= {`M_CH_LOG{1'b0}};
                rd_ts  <= pend_ts_x;
            end
            rd_v_d   <= rd_run;
            rd_idx_d <= rd_idx;
            if (rd_run) begin
                rd_idx <= rd_idx + 1'b1;
                if (rd_idx == `M_CH-1) rd_run <= 1'b0;
            end

            ch_valid    <= rd_v_d;
            ch_idx      <= rd_idx_d;
            rd_r_d      <= rd_r;
            rd_i_d      <= rd_i;
            ch_i        <= rd_r_d[FW-1:FW-`IQ_W];
            ch_q        <= rd_i_d[FW-1:FW-`IQ_W];
            frame_start <= rd_v_d && (rd_idx_d == 0);
            frame_ts    <= rd_ts;
            if (rd_v_d && (rd_idx_d == `M_CH-1)) frame_done <= 1'b1;
        end
    end
endmodule

`default_nettype wire
