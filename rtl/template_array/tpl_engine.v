// tpl_engine.v -- Template engine: 256-point FFT, base-2 log spectrum, and nearest-template search over the bank of the link.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none

module tpl_engine #(
    parameter TWFILE_RE = "tpl_tw_re.hex",
    parameter TWFILE_IM = "tpl_tw_im.hex",
    parameter LOGFILE   = "tpl_log2_lut.hex"
)(
    input  wire              clk,
    input  wire              rstn,
    input  wire              go,
    input  wire              pp,
    input  wire [6:0]        cmid,
    input  wire [6:0]        b1, b2, b3,

    output reg  [13:0]       rd_addr,
    input  wire [7:0]        rd_data,

    input  wire [3:0]        s_v,
    input  wire [255:0]      s_d,
    input  wire [7:0]        s_lab,
    input  wire [4:0]        s_j,
    input  wire              s_last,
    input  wire              s_end,

    output reg               res_v,
    output reg  [1:0]        res_lab,
    output reg signed [27:0] res_score,
    output reg               feat_done,
    output wire [1:0]        bsel_o
);
    localparam [13:0] AB_IQ0 = 14'h0400, AB_IQ1 = 14'h0A00;

    reg signed [17:0] tw_re [0:127];
    reg signed [17:0] tw_im [0:127];
    reg        [5:0]  lg_lut [0:63];
    initial begin
        $readmemh(TWFILE_RE, tw_re);
        $readmemh(TWFILE_IM, tw_im);
        $readmemh(LOGFILE, lg_lut);
    end

    (* ram_style = "distributed" *) reg [35:0] fr0 [0:127];
    (* ram_style = "distributed" *) reg [35:0] fr1 [0:127];
    reg        wea, web;
    reg  [7:0] adra, adrb;
    reg [35:0] dia, dib;
    wire       pa = ^adra, pb = ^adrb;
    wire       we0 = (wea && !pa) || (web && !pb);
    wire       we1 = (wea &&  pa) || (web &&  pb);
    wire [6:0] wa0 = (wea && !pa) ? adra[7:1] : adrb[7:1];
    wire [6:0] wa1 = (wea &&  pa) ? adra[7:1] : adrb[7:1];
    wire [35:0] wd0 = (wea && !pa) ? dia : dib;
    wire [35:0] wd1 = (wea &&  pa) ? dia : dib;
    wire [6:0] ra0 = !pa ? adra[7:1] : adrb[7:1];
    wire [6:0] ra1 =  pa ? adra[7:1] : adrb[7:1];
    reg  [35:0] q0, q1;
    reg         pa_q, pb_q;
    always @(posedge clk) begin
        if (we0) fr0[wa0] <= wd0;
        if (we1) fr1[wa1] <= wd1;
        q0 <= fr0[ra0];
        q1 <= fr1[ra1];
        pa_q <= pa; pb_q <= pb;
    end
    wire [35:0] doa = pa_q ? q1 : q0;
    wire [35:0] dob = pb_q ? q1 : q0;

    (* ram_style = "distributed" *) reg [10:0] lram [0:255];
    (* ram_style = "distributed" *) reg [95:0] qram [0:31];

    function [7:0] brev8; input [7:0] v; integer i;
        begin for (i = 0; i < 8; i = i + 1) brev8[i] = v[7 - i]; end endfunction

    localparam S_IDLE = 4'd0, S_LD = 4'd1, S_FR = 4'd2, S_FM = 4'd3, S_FA = 4'd4,
               S_FW = 4'd5, S_PW = 4'd6, S_QA = 4'd7, S_DONE = 4'd8;
    reg  [3:0]  st;
    reg  [13:0] base;
    reg  [8:0]  n;
    reg  [1:0]  ph;
    reg  signed [7:0] iv;
    reg  [3:0]  stg;
    reg  [6:0]  k;
    reg  [7:0]  ba, bb;
    reg  [6:0]  bw;
    reg  signed [17:0] w_r, w_i;
    reg  signed [36:0] pr1, pr2, pi1, pi2;
    reg  signed [17:0] ar, ai;
    reg  [18:0] lsum;
    reg  [10:0] mu;
    reg  [1:0]  bank;

    wire [3:0]  h_log = stg - 4'd1;
    wire [7:0]  kk    = {1'b0, k};
    wire [7:0]  a_ix  = ((kk >> h_log) << stg) | (kk & ((8'd1 << h_log) - 8'd1));
    wire [6:0]  w_ix  = (k & ((7'd1 << h_log) - 7'd1)) << (4'd8 - stg);

    wire signed [36:0] trs = pr1 - pr2 + 37'sd32768;
    wire signed [36:0] tis = pi1 + pi2 + 37'sd32768;
    wire signed [17:0] t_r = trs >>> 16;
    wire signed [17:0] t_i = tis >>> 16;

    reg         pw_v0, pw_v1, pw_v2, pw_v3, pw_v4;
    reg  [7:0]  pw_k0, pw_k1, pw_k2, pw_k3, pw_k4;
    reg  [33:0] pw_p1, pw_p2;
    reg  [5:0]  pw_e2;
    reg  [5:0]  pw_m3;
    reg  [5:0]  pw_e3;
    reg         pw_z2, pw_z3;
    wire signed [17:0] xr_d = doa[35:18];
    wire signed [17:0] xi_d = doa[17:0];
    function [5:0] lead1; input [33:0] v; integer i;
        begin lead1 = 6'd0; for (i = 0; i < 34; i = i + 1) if (v[i]) lead1 = i[5:0]; end endfunction
    wire [33:0] m_sh = (pw_e2 >= 6'd6) ? (pw_p2 >> (pw_e2 - 6'd6)) : (pw_p2 << (6'd6 - pw_e2));

    reg  [95:0] qacc;
    reg         q_v1;
    reg  [7:0]  q_k1;
    reg  [10:0] l_rd;

    integer z;
    always @(posedge clk) begin
        if (!rstn) begin
            st <= S_IDLE; wea <= 1'b0; web <= 1'b0; feat_done <= 1'b0;
            pw_v0 <= 1'b0; pw_v1 <= 1'b0; pw_v2 <= 1'b0; pw_v3 <= 1'b0; q_v1 <= 1'b0;
        end else begin
            wea <= 1'b0; web <= 1'b0; feat_done <= 1'b0;
            case (st)
            S_IDLE: if (go) begin
                        base <= pp ? AB_IQ1 : AB_IQ0;
                        bank <= {1'b0, (cmid > b1)} + {1'b0, (cmid > b2)} + {1'b0, (cmid > b3)};
                        n <= 9'd0; ph <= 2'd0; st <= S_LD;
                    end

            S_LD:   begin
                        case (ph)
                        2'd0: begin rd_addr <= base + {4'b0, brev8(n[7:0]), 1'b0}; ph <= 2'd1; end
                        2'd1: begin rd_addr <= base + {4'b0, brev8(n[7:0]), 1'b1}; ph <= 2'd2; end
                        2'd2: begin iv <= rd_data; ph <= 2'd3; end
                        2'd3: begin
                                  wea  <= 1'b1; adra <= n[7:0];
                                  dia  <= {{10{iv[7]}}, iv, {10{rd_data[7]}}, rd_data};
                                  if (n == 9'd255) begin stg <= 4'd1; k <= 7'd0; st <= S_FR; end
                                  n <= n + 9'd1; ph <= 2'd0;
                              end
                        endcase
                    end

            S_FR:   begin
                        adra <= a_ix; adrb <= a_ix + (8'd1 << h_log);
                        ba <= a_ix;  bb <= a_ix + (8'd1 << h_log);
                        bw <= w_ix;  st <= S_FM;
                    end
            S_FM:   begin
                        w_r <= tw_re[bw]; w_i <= tw_im[bw]; st <= S_FA;
                    end
            S_FA:   begin
                        pr1 <= $signed(dob[35:18]) * w_r;  pr2 <= $signed(dob[17:0]) * w_i;
                        pi1 <= $signed(dob[35:18]) * w_i;  pi2 <= $signed(dob[17:0]) * w_r;
                        ar  <= doa[35:18];                 ai  <= doa[17:0];
                        st  <= S_FW;
                    end
            S_FW:   begin
                        wea <= 1'b1; adra <= ba; dia <= {ar + t_r, ai + t_i};
                        web <= 1'b1; adrb <= bb; dib <= {ar - t_r, ai - t_i};
                        if (k == 7'd127) begin
                            k <= 7'd0;
                            if (stg == 4'd8) begin n <= 9'd0; lsum <= 19'd0; st <= S_PW; end
                            else begin stg <= stg + 4'd1; st <= S_FR; end
                        end else begin k <= k + 7'd1; st <= S_FR; end
                    end

            S_PW:   begin
                        if (n < 9'd256) begin adra <= n[7:0]; n <= n + 9'd1; end
                        if (!pw_v0 && !pw_v1 && !pw_v2 && !pw_v3 && !pw_v4 && n == 9'd256) begin
                            mu <= lsum[18:8]; n <= 9'd0; st <= S_QA;
                        end
                    end

            S_QA:   begin
                        if (n == 9'd258) begin st <= S_DONE; end
                        else n <= n + 9'd1;
                    end
            S_DONE: begin feat_done <= 1'b1; st <= S_IDLE; end
            default: st <= S_IDLE;
            endcase

            pw_v0 <= (st == S_PW) && (n < 9'd256);  pw_k0 <= n[7:0];
            pw_v1 <= pw_v0; pw_k1 <= pw_k0;
            pw_p1 <= xr_d * xr_d + xi_d * xi_d;
            pw_v2 <= pw_v1; pw_k2 <= pw_k1;
            pw_p2 <= pw_p1; pw_e2 <= lead1(pw_p1); pw_z2 <= (pw_p1 == 34'd0);
            pw_v3 <= pw_v2; pw_k3 <= pw_k2;
            pw_e3 <= pw_e2; pw_z3 <= pw_z2; pw_m3 <= m_sh[5:0];
            pw_v4 <= pw_v3; pw_k4 <= pw_k3;
            if (pw_v4) begin
                lram[pw_k4] <= pw_z3 ? 11'd0 : ({pw_e3, 5'd0} + {5'd0, lg_lut[pw_m3]});
                lsum        <= lsum + (pw_z3 ? 19'd0 : ({8'd0, pw_e3, 5'd0} + {13'd0, lg_lut[pw_m3]}));
            end

            q_v1 <= (st == S_QA) && (n < 9'd256);
            q_k1 <= n[7:0];
            l_rd <= lram[n[7:0]];
            if (q_v1) begin
                qacc[12 * q_k1[2:0] +: 12] <= {1'b0, l_rd} - {1'b0, mu};
                if (q_k1[2:0] == 3'd7)
                    qram[q_k1[7:3]] <= {({1'b0, l_rd} - {1'b0, mu}), qacc[83:0]};
            end
        end
    end

    reg  [1:0]  bsel;
    always @(posedge clk) if (st == S_DONE) bsel <= bank;
    assign bsel_o = bsel;

    reg         d0_v, d0_last;
    reg  [63:0] d0_d;
    reg  [1:0]  d0_lab;
    reg  [4:0]  d0_j;
    reg  [95:0] d0_q;
    always @(posedge clk) begin
        if (!rstn) d0_v <= 1'b0;
        else begin
            d0_v    <= s_v[bsel];
            d0_last <= s_last;
            d0_d    <= s_d[64 * bsel +: 64];
            d0_lab  <= s_lab[2 * bsel +: 2];
            d0_j    <= s_j;
            d0_q    <= qram[s_j];
        end
    end

    (* use_dsp = "yes" *) reg signed [19:0] p1 [0:7];
    reg d1_v, d1_last, d1_first; reg [1:0] d1_lab;
    reg signed [21:0] s2a, s2b, s2c, s2d;
    reg d2_v, d2_last, d2_first; reg [1:0] d2_lab;
    reg signed [22:0] s3;
    reg d3_v, d3_last, d3_first; reg [1:0] d3_lab;
    reg signed [27:0] acc;
    reg signed [27:0] tot; reg tot_v; reg [1:0] tot_lab;
    reg signed [27:0] best; reg [1:0] blab; reg have;
    reg e1, e2, e3, e4, e5, e6;
    genvar g;
    generate for (g = 0; g < 8; g = g + 1) begin : L8
        always @(posedge clk)
            p1[g] <= $signed(d0_q[12 * g +: 12]) * $signed(d0_d[8 * g +: 8]);
    end endgenerate
    wire signed [27:0] acc_nx = d3_first ? {{5{s3[22]}}, s3} : (acc + {{5{s3[22]}}, s3});
    always @(posedge clk) begin
        if (!rstn) begin
            d1_v <= 1'b0; d2_v <= 1'b0; d3_v <= 1'b0; tot_v <= 1'b0; have <= 1'b0;
            res_v <= 1'b0; e1 <= 1'b0; e2 <= 1'b0; e3 <= 1'b0; e4 <= 1'b0; e5 <= 1'b0; e6 <= 1'b0;
        end else begin
            d1_v <= d0_v; d1_last <= d0_last; d1_first <= (d0_j == 5'd0); d1_lab <= d0_lab;
            s2a <= p1[0] + p1[1]; s2b <= p1[2] + p1[3]; s2c <= p1[4] + p1[5]; s2d <= p1[6] + p1[7];
            d2_v <= d1_v; d2_last <= d1_last; d2_first <= d1_first; d2_lab <= d1_lab;
            s3 <= (s2a + s2b) + (s2c + s2d);
            d3_v <= d2_v; d3_last <= d2_last; d3_first <= d2_first; d3_lab <= d2_lab;
            if (d3_v) acc <= acc_nx;
            tot_v <= d3_v && d3_last; tot <= acc_nx; tot_lab <= d3_lab;
            if (st == S_DONE) have <= 1'b0;
            if (tot_v && (!have || (tot > best))) begin best <= tot; blab <= tot_lab; have <= 1'b1; end

            e1 <= s_end; e2 <= e1; e3 <= e2; e4 <= e3; e5 <= e4; e6 <= e5;
            res_v <= e6;
            if (e6) begin res_lab <= blab; res_score <= best; end
        end
    end
endmodule

`default_nettype wire
