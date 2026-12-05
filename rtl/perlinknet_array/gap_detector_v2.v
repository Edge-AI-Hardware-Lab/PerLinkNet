// gap_detector_v2.v -- Gap gate: flags windows with lost samples or a source discontinuity.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module gap_detector (
    input  wire                    clk,
    input  wire                    rstn,

    input  wire                    in_valid,
    input  wire signed [`IQ_W-1:0] in_i,
    input  wire signed [`IQ_W-1:0] in_q,
    input  wire                    ts_discont,

    input  wire                    frame_start,
    input  wire                    win_start,

    output reg                     gap_now,
    output reg                     gap_in_frame,
    output reg                     gap_in_win,
    output reg  [31:0]             win_total,
    output reg  [31:0]             win_gapped
);
    localparam integer GCW = $clog2(`GAP_MAX + `GAP_RUN_MIN + 1);

    reg [7:0]     zrun;
    reg [GCW-1:0] gcnt;
    wire      is_zero = (in_i == {`IQ_W{1'b0}}) && (in_q == {`IQ_W{1'b0}});
    wire      hit     = (zrun >= `GAP_RUN_MIN) || ts_discont;

    wire          zv    = in_valid && is_zero;
    wire [GCW-1:0] ginc = (zv && (zrun == `GAP_RUN_MIN - 1)) ? `GAP_RUN_MIN :
                          (zv && (zrun >= `GAP_RUN_MIN))     ? 1 : 0;
    wire [GCW:0]   gsum = {1'b0, gcnt} + {1'b0, ginc};

    always @(posedge clk) begin
        if (!rstn) begin
            zrun         <= 8'd0;
            gcnt         <= {GCW{1'b0}};
            gap_now      <= 1'b0;
            gap_in_frame <= 1'b0;
            gap_in_win   <= 1'b0;
            win_total    <= 32'd0;
            win_gapped   <= 32'd0;
        end else begin
            if (in_valid) begin
                if (is_zero) begin
                    if (zrun != 8'hFF) zrun <= zrun + 8'd1;
                end else begin
                    zrun <= 8'd0;
                end
            end
            gap_now <= hit;

            if (win_start) begin

                win_total  <= win_total + 32'd1;
                if (gap_in_win) win_gapped <= win_gapped + 32'd1;
                gap_in_win <= ts_discont || (ginc > `GAP_MAX);
                gcnt       <= ginc;
            end else begin
                if (ts_discont || (gsum > `GAP_MAX)) gap_in_win <= 1'b1;
                if (gcnt <= `GAP_MAX) gcnt <= gsum[GCW-1:0];
            end

            if (frame_start)  gap_in_frame <= ts_discont;
            else if (hit)     gap_in_frame <= 1'b1;
        end
    end
endmodule

`default_nettype wire
