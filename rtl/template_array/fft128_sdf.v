// fft128_sdf.v -- 128-point radix-2 single-path delay feedback FFT.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none

module sdf_stage #(
    parameter integer S  = 0,
    parameter integer L  = 64,
    parameter integer W  = 18,
    parameter         TWFILE = "fft_tw.hex"
)(
    input  wire                clk,
    input  wire                rstn,
    input  wire                vin,
    input  wire signed [W-1:0] xin_r,
    input  wire signed [W-1:0] xin_i,
    output reg                 vout,
    output reg  signed [W-1:0] yout_r,
    output reg  signed [W-1:0] yout_i
);
    localparam integer PW = (L <= 1) ? 1 : $clog2(L);

    (* rom_style = "distributed" *) reg [31:0] tw [0:63];
    initial $readmemh(TWFILE, tw);

    reg  [6:0]        n;
    reg  [PW-1:0]     wp;
    wire [PW-1:0]     rp = (L <= 1) ? {PW{1'b0}} : wp;

    reg signed [W-1:0] fifo_r [0:L-1];
    reg signed [W-1:0] fifo_i [0:L-1];
    reg                fifo_t [0:L-1];
    integer jj;
    initial begin
        for (jj = 0; jj < L; jj = jj + 1) begin
            fifo_r[jj] = {W{1'b0}};
            fifo_i[jj] = {W{1'b0}};
            fifo_t[jj] = 1'b0;
        end
    end

    wire               c  = n[6-S];

    wire [5:0]         tw_a = (L <= 1) ? 6'd0 : ((n & (L-1)) << S);

    wire signed [W-1:0] f_r = fifo_r[rp];
    wire signed [W-1:0] f_i = fifo_i[rp];
    wire                f_t = fifo_t[rp];

    wire signed [W:0] sum_r = {f_r[W-1], f_r} + {xin_r[W-1], xin_r};
    wire signed [W:0] sum_i = {f_i[W-1], f_i} + {xin_i[W-1], xin_i};
    wire signed [W:0] dif_r = {f_r[W-1], f_r} - {xin_r[W-1], xin_r};
    wire signed [W:0] dif_i = {f_i[W-1], f_i} - {xin_i[W-1], xin_i};

    wire signed [W-1:0] s_r = sum_r >>> 1;
    wire signed [W-1:0] s_i = sum_i >>> 1;
    wire signed [W-1:0] d_r = dif_r >>> 1;
    wire signed [W-1:0] d_i = dif_i >>> 1;

    always @(posedge clk) begin
        if (!rstn) begin
            n      <= 7'd0;
            wp     <= {PW{1'b0}};
        end else if (vin) begin
            n  <= n + 7'd1;
            wp <= (L <= 1) ? {PW{1'b0}} : (wp + {{(PW-1){1'b0}}, 1'b1});
            fifo_t[rp] <= c;
            if (!c) begin
                fifo_r[rp] <= xin_r;
                fifo_i[rp] <= xin_i;
            end else begin
                fifo_r[rp] <= d_r;
                fifo_i[rp] <= d_i;
            end
        end
    end

    reg                q0_v, q0_byp;
    reg signed [W-1:0] q0_fr, q0_fi, q0_br, q0_bi;
    reg signed [15:0]  q0_tc, q0_ts;
    always @(posedge clk) begin
        if (!rstn) q0_v <= 1'b0;
        else       q0_v <= vin;
        if (vin) begin
            q0_byp <= c | ~f_t;
            q0_fr  <= f_r;              q0_fi <= f_i;
            q0_br  <= c ? s_r : f_r;    q0_bi <= c ? s_i : f_i;
            q0_tc  <= tw[tw_a][31:16];
            q0_ts  <= tw[tw_a][15:0];
        end
    end

    reg                    q1_v, q1_byp;
    reg signed [W-1:0]     q1_br, q1_bi;
    reg signed [W+16-1:0]  m0, m1, m2, m3;
    always @(posedge clk) begin
        if (!rstn) q1_v <= 1'b0;
        else       q1_v <= q0_v;
        if (q0_v) begin
            m0 <= q0_fr * q0_tc;
            m1 <= q0_fi * q0_ts;
            m2 <= q0_fr * q0_ts;
            m3 <= q0_fi * q0_tc;
            q1_byp <= q0_byp;  q1_br <= q0_br;  q1_bi <= q0_bi;
        end
    end

    reg                    q2_v, q2_byp;
    reg signed [W-1:0]     q2_br, q2_bi;
    reg signed [W+16:0]    pr, pi;
    always @(posedge clk) begin
        if (!rstn) q2_v <= 1'b0;
        else       q2_v <= q1_v;
        if (q1_v) begin
            pr <= {m0[W+15], m0} - {m1[W+15], m1};
            pi <= {m2[W+15], m2} + {m3[W+15], m3};
            q2_byp <= q1_byp;  q2_br <= q1_br;  q2_bi <= q1_bi;
        end
    end

    wire signed [W+1:0]    qr = pr >>> 15;
    wire signed [W+1:0]    qi = pi >>> 15;
    wire signed [W-1:0]    t_r = (qr >  ((1<<(W-1))-1)) ?  ((1<<(W-1))-1) :
                                 (qr < -(1<<(W-1)))     ? -(1<<(W-1))     : qr[W-1:0];
    wire signed [W-1:0]    t_i = (qi >  ((1<<(W-1))-1)) ?  ((1<<(W-1))-1) :
                                 (qi < -(1<<(W-1)))     ? -(1<<(W-1))     : qi[W-1:0];

    always @(posedge clk) begin
        if (!rstn) begin
            vout   <= 1'b0;
            yout_r <= {W{1'b0}};
            yout_i <= {W{1'b0}};
        end else begin
            vout <= q2_v;
            if (q2_v) begin
                yout_r <= q2_byp ? q2_br : t_r;
                yout_i <= q2_byp ? q2_bi : t_i;
            end
        end
    end
endmodule

module fft128_sdf #(
    parameter integer W = 18,
    parameter         TWFILE = "fft_tw.hex"
)(
    input  wire                clk,
    input  wire                rstn,
    input  wire                in_valid,
    input  wire signed [W-1:0] in_r,
    input  wire signed [W-1:0] in_i,

    output reg                 bank_done,
    input  wire        [6:0]   rd_idx,
    output wire signed [W-1:0] rd_r,
    output wire signed [W-1:0] rd_i
);
    wire               sv  [0:7];
    wire signed [W-1:0] sr [0:7];
    wire signed [W-1:0] si [0:7];

    assign sv[0] = in_valid;
    assign sr[0] = in_r;
    assign si[0] = in_i;

    genvar g;
    generate
        for (g = 0; g < 7; g = g + 1) begin : STG
            sdf_stage #(.S(g), .L(1 << (6-g)), .W(W), .TWFILE(TWFILE)) u (
                .clk(clk), .rstn(rstn),
                .vin(sv[g]),  .xin_r(sr[g]),  .xin_i(si[g]),
                .vout(sv[g+1]), .yout_r(sr[g+1]), .yout_i(si[g+1]));
        end
    endgenerate

    reg  [6:0] ocnt;
    reg        wbank;
    wire [6:0] brev = {ocnt[0],ocnt[1],ocnt[2],ocnt[3],ocnt[4],ocnt[5],ocnt[6]};

    reg signed [W-1:0] bank_r [0:255];
    reg signed [W-1:0] bank_i [0:255];

    always @(posedge clk) begin
        if (!rstn) begin

            ocnt      <= 7'd1;
            wbank     <= 1'b0;
            bank_done <= 1'b0;
        end else begin
            bank_done <= 1'b0;
            if (sv[7]) begin
                bank_r[{wbank, brev}] <= sr[7];
                bank_i[{wbank, brev}] <= si[7];
                ocnt <= ocnt + 7'd1;
                if (ocnt == 7'd127) begin
                    wbank     <= ~wbank;
                    bank_done <= 1'b1;
                end
            end
        end
    end

    assign rd_r = bank_r[{~wbank, rd_idx}];
    assign rd_i = bank_i[{~wbank, rd_idx}];
endmodule

`default_nettype wire
