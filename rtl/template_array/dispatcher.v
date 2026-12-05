// dispatcher.v -- Dispatcher: binds each detector track to the lowest free instance and writes its routing entry in a fixed number of cycles.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module dispatcher #(
    parameter integer N = `N_INST
)(
    input  wire                    clk,
    input  wire                    rstn,

    input  wire                    desc_valid,
    input  wire [`DESC_W-1:0]      desc,

    input  wire                    ch_valid,
    input  wire [`M_CH_LOG-1:0]    ch_idx,
    input  wire signed [`IQ_W-1:0] ch_i,
    input  wire signed [`IQ_W-1:0] ch_q,

    output reg                     r_ch_valid,
    output reg  [`M_CH_LOG-1:0]    r_ch_idx,
    output reg  signed [`IQ_W-1:0] r_ch_i,
    output reg  signed [`IQ_W-1:0] r_ch_q,
    output reg  [N-1:0]            acc_vec,

    output reg  [N-1:0]            inst_valid,
    output reg  [N*`M_CH_LOG-1:0]  inst_lo,
    output reg  [N*`M_CH_LOG-1:0]  inst_hi,
    output reg  [N*`NTRK_LOG-1:0]  inst_trk,
    output reg  [N*8-1:0]          inst_pwr,

    output reg  [N-1:0]            dbuf_wr,
    output reg  [`DESC_W-1:0]      dbuf_data,

    input  wire                    win_start,
    input  wire [N-1:0]            inst_conv,
    output reg                     swp_push,
    output reg  [`NTRK_LOG-1:0]    swp_push_trk,
    output reg  [`M_CH_LOG-1:0]    swp_push_lo,
    output reg  [`M_CH_LOG-1:0]    swp_push_hi,
    output reg  [7:0]              swp_push_pwr,
    output reg                     swp_close,
    input  wire                    swp_req,
    input  wire [`NTRK_LOG-1:0]    swp_req_trk,
    input  wire [`M_CH_LOG-1:0]    swp_req_lo,
    input  wire [`M_CH_LOG-1:0]    swp_req_hi,
    input  wire [7:0]              swp_req_pwr,
    output wire                    swp_req_ack,

    output reg  [N-1:0]            free_vec,
    output reg  [31:0]             n_bind,
    output reg  [31:0]             n_hop,
    output reg  [31:0]             n_overflow
);
    localparam [`N_INST_LOG-1:0] SWEEP_IDX = N;

    reg                     b_bound [0:`NTRK-1];
    reg [`N_INST_LOG-1:0]   b_inst  [0:`NTRK-1];
    reg                     b_swept [0:`NTRK-1];

    reg                 s0_v;
    reg [`DESC_W-1:0]   s0_d;
    always @(posedge clk) begin
        if (!rstn) begin s0_v <= 1'b0; s0_d <= {`DESC_W{1'b0}}; end
        else begin       s0_v <= desc_valid; s0_d <= desc;      end
    end

    wire [`NTRK_LOG-1:0] s0_trk = s0_d[`D_TRK_H:`D_TRK_L];
    wire [`M_CH_LOG-1:0] s0_lo  = s0_d[`D_LO_H:`D_LO_L];
    wire [`M_CH_LOG-1:0] s0_hi  = s0_d[`D_HI_H:`D_HI_L];
    wire [7:0]           s0_pwr = s0_d[`D_PWR_H:`D_PWR_L];
    wire                 s0_new = s0_d[`D_NEW];
    wire                 s0_cls = s0_d[`D_CLOSE];

    function [`N_INST_LOG-1:0] penc_n;
        input [N-1:0] v;
        integer i;
        begin
            penc_n = {`N_INST_LOG{1'b0}};
            for (i = N-1; i >= 0; i = i - 1)
                if (v[i]) penc_n = i[`N_INST_LOG-1:0];
        end
    endfunction

    wire [`N_INST_LOG-1:0] alloc_id = penc_n(free_vec);
    wire                   has_free = |free_vec;
    wire                   is_bound = b_bound[s0_trk];
    wire [`N_INST_LOG-1:0] cur_inst = b_inst [s0_trk];
    wire                   is_swept = b_swept[s0_trk];

    reg                    cv_run;
    reg [`N_INST_LOG-1:0]  cv_i;

    wire swp_take = !s0_v && swp_req && has_free && b_swept[swp_req_trk];
    assign swp_req_ack = swp_take;

    integer q;
    always @(posedge clk) begin
        if (!rstn) begin
            inst_valid <= {N{1'b0}};
            inst_lo    <= {N*`M_CH_LOG{1'b0}};
            inst_hi    <= {N*`M_CH_LOG{1'b0}};
            inst_trk   <= {N*`NTRK_LOG{1'b0}};
            inst_pwr   <= {N*8{1'b0}};
            free_vec   <= {N{1'b1}};
            dbuf_wr    <= {N{1'b0}};
            dbuf_data  <= {`DESC_W{1'b0}};
            swp_push   <= 1'b0; swp_push_trk <= 0;
            swp_push_lo<= 0;    swp_push_hi  <= 0;  swp_push_pwr <= 8'd0;
            swp_close  <= 1'b0;
            n_bind     <= 32'd0; n_hop <= 32'd0; n_overflow <= 32'd0;
            cv_run     <= 1'b0;  cv_i  <= 0;
            for (q = 0; q < `NTRK; q = q + 1) begin
                b_bound[q] <= 1'b0; b_inst[q] <= 0; b_swept[q] <= 1'b0;
            end
        end else begin
            dbuf_wr     <= {N{1'b0}};
            swp_push    <= 1'b0;
            swp_close   <= 1'b0;

            if (s0_v) begin
                dbuf_data <= s0_d;
                if (s0_cls) begin

                    if (is_bound) begin
                        if (is_swept) begin
                            swp_close    <= 1'b1;
                            swp_push_trk <= s0_trk;
                        end else begin
                            inst_valid[cur_inst] <= 1'b0;
                            free_vec[cur_inst]   <= 1'b1;
                            dbuf_wr[cur_inst]    <= 1'b1;
                        end
                        b_bound[s0_trk] <= 1'b0;
                        b_swept[s0_trk] <= 1'b0;
                    end
                end else if (is_bound && !is_swept) begin

                    inst_lo [cur_inst*`M_CH_LOG +: `M_CH_LOG] <= s0_lo;
                    inst_hi [cur_inst*`M_CH_LOG +: `M_CH_LOG] <= s0_hi;
                    inst_pwr[cur_inst*8         +: 8        ] <= s0_pwr;
                    dbuf_wr[cur_inst] <= 1'b1;
                    if (s0_d[`D_HOP]) n_hop <= n_hop + 32'd1;
                end else if (is_bound && is_swept) begin

                    swp_push     <= 1'b1;
                    swp_push_trk <= s0_trk;
                    swp_push_lo  <= s0_lo;
                    swp_push_hi  <= s0_hi;
                    swp_push_pwr <= s0_pwr;
                end else if (has_free) begin

                    inst_valid[alloc_id] <= 1'b1;
                    inst_lo [alloc_id*`M_CH_LOG +: `M_CH_LOG] <= s0_lo;
                    inst_hi [alloc_id*`M_CH_LOG +: `M_CH_LOG] <= s0_hi;
                    inst_trk[alloc_id*`NTRK_LOG +: `NTRK_LOG] <= s0_trk;
                    inst_pwr[alloc_id*8         +: 8        ] <= s0_pwr;
                    free_vec[alloc_id] <= 1'b0;
                    b_bound[s0_trk]    <= 1'b1;
                    b_inst [s0_trk]    <= alloc_id;
                    b_swept[s0_trk]    <= 1'b0;
                    dbuf_wr[alloc_id]  <= 1'b1;
                    n_bind <= n_bind + 32'd1;
                end else begin

                    b_bound[s0_trk] <= 1'b1;
                    b_swept[s0_trk] <= 1'b1;
                    b_inst [s0_trk] <= SWEEP_IDX;
                    swp_push        <= 1'b1;
                    swp_push_trk    <= s0_trk;
                    swp_push_lo     <= s0_lo;
                    swp_push_hi     <= s0_hi;
                    swp_push_pwr    <= s0_pwr;
                    n_overflow      <= n_overflow + 32'd1;
                end
            end else begin

                if (swp_take) begin

                    inst_valid[alloc_id] <= 1'b1;
                    inst_lo [alloc_id*`M_CH_LOG +: `M_CH_LOG] <= swp_req_lo;
                    inst_hi [alloc_id*`M_CH_LOG +: `M_CH_LOG] <= swp_req_hi;
                    inst_trk[alloc_id*`NTRK_LOG +: `NTRK_LOG] <= swp_req_trk;
                    inst_pwr[alloc_id*8         +: 8        ] <= swp_req_pwr;
                    free_vec[alloc_id]   <= 1'b0;
                    b_bound[swp_req_trk] <= 1'b1;
                    b_inst [swp_req_trk] <= alloc_id;
                    b_swept[swp_req_trk] <= 1'b0;
                    dbuf_data <= {1'b1, 1'b0, 1'b0, swp_req_trk,
                                  swp_req_lo, swp_req_hi, swp_req_pwr,
                                  2'b00, 32'd0};
                    dbuf_wr[alloc_id]    <= 1'b1;
                end else if (cv_run) begin

                    if (inst_valid[cv_i] && inst_conv[cv_i]) begin
                        inst_valid[cv_i] <= 1'b0;
                        free_vec[cv_i]   <= 1'b1;
                        swp_push         <= 1'b1;
                        swp_push_trk     <= inst_trk[cv_i*`NTRK_LOG +: `NTRK_LOG];
                        swp_push_lo      <= inst_lo [cv_i*`M_CH_LOG +: `M_CH_LOG];
                        swp_push_hi      <= inst_hi [cv_i*`M_CH_LOG +: `M_CH_LOG];
                        swp_push_pwr     <= inst_pwr[cv_i*8         +: 8        ];
                        b_swept[inst_trk[cv_i*`NTRK_LOG +: `NTRK_LOG]] <= 1'b1;
                        b_inst [inst_trk[cv_i*`NTRK_LOG +: `NTRK_LOG]] <= SWEEP_IDX;
                    end
                    if (cv_i == N-1) cv_run <= 1'b0;
                    cv_i <= cv_i + 1'b1;
                end
            end

            if (win_start) begin cv_run <= 1'b1; cv_i <= 0; end
        end
    end

    wire [N-1:0] acc_c;
    genvar i;
    generate
        for (i = 0; i < N; i = i + 1) begin : ACC
            assign acc_c[i] = inst_valid[i] &&
                              (ch_idx >= inst_lo[i*`M_CH_LOG +: `M_CH_LOG]) &&
                              (ch_idx <= inst_hi[i*`M_CH_LOG +: `M_CH_LOG]);
        end
    endgenerate

    always @(posedge clk) begin
        if (!rstn) begin
            r_ch_valid <= 1'b0; r_ch_idx <= 0;
            r_ch_i <= 0; r_ch_q <= 0; acc_vec <= {N{1'b0}};
        end else begin
            r_ch_valid <= ch_valid;
            r_ch_idx   <= ch_idx;
            r_ch_i     <= ch_i;
            r_ch_q     <= ch_q;
            acc_vec    <= acc_c & {N{ch_valid}};
        end
    end
endmodule

`default_nettype wire
