// score_accum.v -- Score accumulation and identity table.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module score_accum #(
    parameter integer NCTX = 1,
    parameter integer CTXW = 5,
    parameter SFILE = "p3_sigmoid.hex"
)(
    input  wire                    clk,
    input  wire                    rstn,

    input  wire [CTXW-1:0]         ctx,
    input  wire                    clr,
    input  wire                    logit_en,
    input  wire                    logit_head,
    input  wire [5:0]              logit_idx,
    input  wire signed [`LOGIT_W-1:0] logit_val,
    input  wire                    win_apply,
    input  wire                    win_ok,

    output reg  [3:0]              best_m,
    output reg  [4:0]              best_a,
    output reg  [7:0]              conf,
    output reg                     conv,
    output reg                     result_valid,

    input  wire [CTXW-1:0]         exp_ctx,
    input  wire [5:0]              exp_idx,
    output wire signed [`SCR_W-1:0] exp_val,
    output reg  [15:0]             n_win
);
    localparam integer AW    = (NCTX <= 1) ? 6 : (6 + CTXW);
    localparam integer DEPTH = NCTX * `C_TOTAL;

    localparam P_IDLE = 3'd0, P_CLR = 3'd1, P_SCAN = 3'd2,
               P_NORM = 3'd3, P_FIN = 3'd4;

    localparam signed [`SCR_W-1:0] SMAX =  (1 << (`SCR_W-1)) - 1;
    localparam signed [`SCR_W-1:0] SMIN = -(1 << (`SCR_W-1));

    function [AW-1:0] amap;
        input [CTXW-1:0] c;
        input [5:0]      k;
        begin
            amap = (NCTX <= 1) ? {{(AW-6){1'b0}}, k}
                               : ((c * `C_TOTAL) + k);
        end
    endfunction

    reg [2:0]  ps;
    reg [5:0]  pi;
    reg [CTXW-1:0] pctx;
    reg        clr_pend;
    reg signed [`SCR_W-1:0] mx_m, m2_m, mx_a, m2_a;
    reg [3:0]  bi_m;
    reg [4:0]  bi_a;
    reg [2:0]  stable;

    reg [2:0]  psd;
    reg [5:0]  pid;
    reg        lg2;
    reg [AW-1:0] wa2;
    reg signed [`LOGIT_W-1:0] lv2;
    reg        exp2;
    reg signed [`SCR_W-1:0] exp_r;

    wire signed [`SCR_W-1:0] q;

    wire [5:0]     widx    = logit_head ? (6'd16 + logit_idx) : logit_idx;
    wire [AW-1:0]  waddr   = amap(ctx, widx);
    wire [AW-1:0]  paddr   = amap(pctx, pi);
    wire [AW-1:0]  paddr_d = amap(pctx, pid);
    wire [AW-1:0]  exp_a   = amap(exp_ctx, exp_idx);

    wire           walk_rd  = (ps == P_SCAN) || (ps == P_NORM);
    wire           lg_issue = logit_en && win_ok &&
                              ((ps == P_IDLE) || (ps == P_FIN));
    wire           exp_iss  = !walk_rd && !lg_issue;
    wire [AW-1:0]  mem_ra   = walk_rd  ? paddr :
                              lg_issue ? waddr : exp_a;

    wire           is_md = (pid < 6'd16);

    wire signed [`SCR_W:0]   sumw = {q[`SCR_W-1], q}
                                  + {{(`SCR_W+1-`LOGIT_W){lv2[`LOGIT_W-1]}}, lv2};
    wire signed [`SCR_W-1:0] sums = (sumw > SMAX) ? SMAX :
                                    (sumw < SMIN) ? SMIN : sumw[`SCR_W-1:0];

    wire signed [`SCR_W:0]   nrmw = {q[`SCR_W-1], q}
                                  - (is_md ? {mx_m[`SCR_W-1], mx_m}
                                           : {mx_a[`SCR_W-1], mx_a});

    wire signed [`SCR_W-1:0] nrm  = (nrmw < SMIN) ? SMIN : nrmw[`SCR_W-1:0];

    wire           clr_wr  = (ps  == P_CLR);
    wire           norm_wr = (psd == P_NORM);
    wire           acc_wr  = lg2 && !clr_wr;

    wire           mem_we  = clr_wr | norm_wr | acc_wr;
    wire [AW-1:0]  mem_wa  = clr_wr  ? paddr :
                             norm_wr ? paddr_d : wa2;
    wire signed [`SCR_W-1:0] mem_wd = clr_wr  ? {`SCR_W{1'b0}} :
                                      norm_wr ? nrm : sums;

    generate
        if (NCTX <= 1) begin : G_LUTRAM
            (* ram_style = "distributed" *)
            reg signed [`SCR_W-1:0] acc [0:DEPTH-1];
            reg signed [`SCR_W-1:0] q_r;
            always @(posedge clk) if (mem_we) acc[mem_wa] <= mem_wd;
            always @(posedge clk) q_r <= acc[mem_ra];
            assign q = q_r;
        end else begin : G_BRAM
            (* ram_style = "block" *)
            reg signed [`SCR_W-1:0] acc [0:DEPTH-1];
            reg signed [`SCR_W-1:0] q_r;
            always @(posedge clk) if (mem_we) acc[mem_wa] <= mem_wd;
            always @(posedge clk) q_r <= acc[mem_ra];
            assign q = q_r;
        end
    endgenerate

    assign exp_val = exp_r;

    reg [7:0] siglut [0:63];
    initial $readmemh(SFILE, siglut);

    wire signed [`SCR_W:0]   mrgw_m = {mx_m[`SCR_W-1], mx_m} - {m2_m[`SCR_W-1], m2_m};
    wire signed [`SCR_W:0]   mrgw_a = {mx_a[`SCR_W-1], mx_a} - {m2_a[`SCR_W-1], m2_a};
    wire signed [`SCR_W:0]   mrgw   = (mrgw_m < mrgw_a) ? mrgw_m : mrgw_a;
    wire [`SCR_W:0]          mrgu   = mrgw[`SCR_W] ? {(`SCR_W+1){1'b0}} : mrgw;
    wire [5:0]               sidx   = (|mrgu[`SCR_W:10]) ? 6'd63 : mrgu[9:4];
    wire [7:0]               cnow  = siglut[sidx];

    always @(posedge clk) begin
        if (!rstn) begin
            ps <= P_IDLE; pi <= 6'd0; pctx <= 0; clr_pend <= 1'b1;
            mx_m <= SMIN; m2_m <= SMIN; mx_a <= SMIN; m2_a <= SMIN;
            bi_m <= 4'd0; bi_a <= 5'd0;
            best_m <= 4'd0; best_a <= 5'd0; conf <= 8'd0;
            conv <= 1'b0; stable <= 3'd0; result_valid <= 1'b0; n_win <= 16'd0;
            psd <= P_IDLE; pid <= 6'd0;
            lg2 <= 1'b0; wa2 <= {AW{1'b0}}; lv2 <= {`LOGIT_W{1'b0}};
            exp2 <= 1'b0; exp_r <= {`SCR_W{1'b0}};
        end else begin
            result_valid <= 1'b0;
            if (clr) clr_pend <= 1'b1;

            psd  <= ps;
            pid  <= pi;
            lg2  <= lg_issue;
            wa2  <= waddr;
            lv2  <= logit_val;
            exp2 <= exp_iss;
            if (exp2) exp_r <= q;

            if (psd == P_SCAN) begin
                if (is_md) begin
                    if (q > mx_m) begin
                        m2_m <= mx_m; mx_m <= q; bi_m <= pid[3:0];
                    end else if (q > m2_m) begin
                        m2_m <= q;
                    end
                end else begin
                    if (q > mx_a) begin
                        m2_a <= mx_a; mx_a <= q; bi_a <= pid[4:0] - 5'd16;
                    end else if (q > m2_a) begin
                        m2_a <= q;
                    end
                end
            end

            case (ps)
            P_IDLE: begin
                        if (clr_pend) begin
                            ps <= P_CLR; pi <= 6'd0; pctx <= ctx;
                            clr_pend <= 1'b0;
                            stable <= 3'd0; conv <= 1'b0;
                        end else if (win_apply && win_ok) begin
                            ps   <= P_SCAN;
                            pi   <= 6'd0;
                            pctx <= ctx;
                            mx_m <= SMIN; m2_m <= SMIN;
                            mx_a <= SMIN; m2_a <= SMIN;
                            n_win <= n_win + 16'd1;
                        end
                    end
            P_CLR:  begin
                        if (pi == `C_TOTAL-1) ps <= P_IDLE;
                        else                  pi <= pi + 6'd1;
                    end
            P_SCAN: begin
                        if (pi == `C_TOTAL-1) begin ps <= P_NORM; pi <= 6'd0; end
                        else                        pi <= pi + 6'd1;
                    end
            P_NORM: begin
                        if (pi == `C_TOTAL-1) ps <= P_FIN;
                        else                  pi <= pi + 6'd1;
                    end
            P_FIN:  begin
                        best_m       <= bi_m;
                        best_a       <= bi_a;
                        conf         <= cnow;
                        result_valid <= 1'b1;
                        if (cnow >= `CONV_HI) begin
                            if (stable != 3'd7) stable <= stable + 3'd1;
                        end else if (cnow < `CONV_LO) begin
                            stable <= 3'd0;
                        end
                        conv <= (cnow >= `CONV_HI) && ((stable + 3'd1) >= `K_STABLE);
                        ps <= P_IDLE;
                    end
            default: ps <= P_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
