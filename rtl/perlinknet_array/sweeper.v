// sweeper.v -- Sweeper instance that classifies links beyond the number of instances in round-robin order.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module sweeper (
    input  wire                    clk,
    input  wire                    rstn,

    input  wire                    win_pre,
    input  wire                    win_start,
    input  wire                    win_bnd,

    input  wire                    swp_push,
    input  wire [`NTRK_LOG-1:0]    swp_push_trk,
    input  wire [`M_CH_LOG-1:0]    swp_push_lo,
    input  wire [`M_CH_LOG-1:0]    swp_push_hi,
    input  wire [7:0]              swp_push_pwr,
    input  wire                    swp_close,
    output reg                     swp_req,
    output reg  [`NTRK_LOG-1:0]    swp_req_trk,

    output wire [`M_CH_LOG-1:0]    swp_req_lo,
    output wire [`M_CH_LOG-1:0]    swp_req_hi,
    output wire [7:0]              swp_req_pwr,
    input  wire                    swp_req_ack,

    output reg                     s_valid,
    output wire                    s_valid_nx,
    output reg  [`M_CH_LOG-1:0]    s_lo,
    output reg  [`M_CH_LOG-1:0]    s_hi,
    output reg  [`NTRK_LOG-1:0]    s_trk,
    output reg  [7:0]              s_pwr,
    output reg                     s_dbuf_wr,
    output reg  [`DESC_W-1:0]      s_dbuf_data,

    input  wire                    s_result_valid,
    input  wire [7:0]              s_conf,
    input  wire [`NTRK_LOG-1:0]    s_result_trk,

    output reg  [`NTRK_LOG:0]      ring_n,
    output wire [`NTRK-1:0]        ring_vec
);
    reg                  rv  [0:`NTRK-1];
    reg [`M_CH_LOG-1:0]  rlo [0:`NTRK-1];
    reg [`M_CH_LOG-1:0]  rhi [0:`NTRK-1];
    reg [7:0]            rpw [0:`NTRK-1];

    reg                  rfresh [0:`NTRK-1];
    reg [`NTRK_LOG-1:0]  rr;

    reg                  n_valid;
    reg [`M_CH_LOG-1:0]  n_lo, n_hi;
    reg [7:0]            n_pwr;

    assign s_valid_nx = n_valid;

    genvar g;
    generate
        for (g = 0; g < `NTRK; g = g + 1) begin : RV
            assign ring_vec[g] = rv[g];
        end
    endgenerate

    wire [2*`NTRK-1:0] rot = {ring_vec, ring_vec} >> (rr + 1);
    function [`NTRK_LOG-1:0] penc2;
        input [2*`NTRK-1:0] v;
        integer i;
        begin
            penc2 = {`NTRK_LOG{1'b0}};
            for (i = `NTRK-1; i >= 0; i = i - 1)
                if (v[i]) penc2 = i[`NTRK_LOG-1:0];
        end
    endfunction
    wire [`NTRK_LOG-1:0] step  = penc2(rot);
    wire [`NTRK_LOG-1:0] nxt   = rr + 1'b1 + step;
    wire                 any   = |ring_vec;

    assign swp_req_lo  = rlo[swp_req_trk];
    assign swp_req_hi  = rhi[swp_req_trk];
    assign swp_req_pwr = rpw[swp_req_trk];

    wire inc_push  = swp_push    && !rv[swp_push_trk];
    wire dec_close = swp_close   &&  rv[swp_push_trk];
    wire dec_ack   = swp_req_ack &&  rv[swp_req_trk];

    integer j;
    always @(posedge clk) begin
        if (!rstn) begin
            rr <= 0; ring_n <= 0;
            s_valid <= 1'b0; s_lo <= 0; s_hi <= 0; s_trk <= 0; s_pwr <= 8'd0;
            n_valid <= 1'b0; n_lo <= 0; n_hi <= 0; n_pwr <= 8'd0;
            s_dbuf_wr <= 1'b0; s_dbuf_data <= {`DESC_W{1'b0}};
            swp_req <= 1'b0; swp_req_trk <= 0;
            for (j = 0; j < `NTRK; j = j + 1) begin
                rv[j] <= 1'b0; rlo[j] <= 0; rhi[j] <= 0;
                rpw[j] <= 8'd0; rfresh[j] <= 1'b0;
            end
        end else begin
            s_dbuf_wr <= 1'b0;

            if (swp_push) begin
                rlo[swp_push_trk] <= swp_push_lo;
                rhi[swp_push_trk] <= swp_push_hi;
                rpw[swp_push_trk] <= swp_push_pwr;
                if (!rv[swp_push_trk]) begin
                    rv[swp_push_trk]     <= 1'b1;
                    rfresh[swp_push_trk] <= 1'b1;
                end
            end
            if (swp_close) begin
                if (rv[swp_push_trk]) rv[swp_push_trk] <= 1'b0;

                if (swp_req && (swp_req_trk == swp_push_trk)) swp_req <= 1'b0;
            end
            if (swp_req_ack) begin
                if (rv[swp_req_trk]) rv[swp_req_trk] <= 1'b0;
                swp_req <= 1'b0;
            end

            if (swp_req && !rv[swp_req_trk]) swp_req <= 1'b0;
            ring_n <= ring_n + {{`NTRK_LOG{1'b0}}, inc_push}
                             - {{`NTRK_LOG{1'b0}}, dec_close}
                             - {{`NTRK_LOG{1'b0}}, dec_ack};

            if (win_pre) begin
                if (any) begin
                    rr      <= nxt;
                    s_trk   <= nxt;
                    n_valid <= 1'b1;
                    n_lo    <= rlo[nxt];
                    n_hi    <= rhi[nxt];
                    n_pwr   <= rpw[nxt];

                    s_dbuf_wr   <= 1'b1;
                    s_dbuf_data <= {rfresh[nxt], 1'b0, 1'b0, nxt,
                                    rlo[nxt], rhi[nxt], rpw[nxt], 2'b00, 32'd0};
                    rfresh[nxt] <= 1'b0;
                end else begin
                    n_valid <= 1'b0;
                end
            end

            if (win_bnd) begin
                s_valid <= n_valid;
                s_lo    <= n_lo;
                s_hi    <= n_hi;
                s_pwr   <= n_pwr;
            end

            if (s_result_valid && (s_conf < `CONV_LO) && !swp_req && rv[s_result_trk]) begin
                swp_req     <= 1'b1;
                swp_req_trk <= s_result_trk;
            end
        end
    end
endmodule

`default_nettype wire
