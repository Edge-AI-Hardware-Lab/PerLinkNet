// frontend_top.v -- Receiver front end: polyphase channelizer, FFT, spectral detector and gap gate.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module frontend_top #(
    parameter CFILE  = "pfb_coefw.hex",
    parameter TWFILE = "fft_tw.hex"
)(
    input  wire                    clk,
    input  wire                    rstn,

    input  wire                    in_valid,
    input  wire signed [`IQ_W-1:0] in_i,
    input  wire signed [`IQ_W-1:0] in_q,
    input  wire                    ts_discont,

    output wire                    ch_valid,
    output wire [`M_CH_LOG-1:0]    ch_idx,
    output wire signed [`IQ_W-1:0] ch_i,
    output wire signed [`IQ_W-1:0] ch_q,

    output wire                    pix_valid,
    output wire [`M_CH_LOG-1:0]    pix_idx,
    output wire [7:0]              pix_raw,
    output wire signed [7:0]       pix_snr,
    output wire                    spec_frame,
    output wire                    pix_row_last,
    output wire [31:0]             spec_ts,

    output wire                    gap_in_win,
    output wire                    gap_in_frame,
    output reg                     win_start,
    output reg                     win_pre,
    output reg  [`SPEC_HIST_LOG-1:0] win_row,
    output wire [31:0]             win_total,
    output wire [31:0]             win_gapped,

    output wire                    desc_valid,
    output wire [`DESC_W-1:0]      desc,
    output wire                    trk_overflow
);
    wire frame_done;
    wire [31:0] frame_ts;
    wire frame_start_c;

    pfb_channelizer #(.CFILE(CFILE), .TWFILE(TWFILE), .ROT(`CH_ROT)) u_pfb (
        .clk(clk), .rstn(rstn),
        .in_valid(in_valid), .in_i(in_i), .in_q(in_q),
        .ch_valid(ch_valid), .ch_idx(ch_idx), .ch_i(ch_i), .ch_q(ch_q),
        .frame_start(frame_start_c), .frame_done(frame_done),
        .frame_ts(frame_ts));

    reg  [`PFB_XLAT-1:0]  gd_v, gd_t;
    reg  [2*`IQ_W-1:0]    gd_iq [0:`PFB_XLAT-1];
    integer kg;
    initial for (kg = 0; kg < `PFB_XLAT; kg = kg + 1) gd_iq[kg] = {2*`IQ_W{1'b0}};
    always @(posedge clk) begin
        if (!rstn) begin
            gd_v <= {`PFB_XLAT{1'b0}};
            gd_t <= {`PFB_XLAT{1'b0}};
        end else begin
            gd_v <= {gd_v[`PFB_XLAT-2:0], in_valid};
            gd_t <= {gd_t[`PFB_XLAT-2:0], ts_discont};
        end
        gd_iq[0] <= {in_q, in_i};
        for (kg = 1; kg < `PFB_XLAT; kg = kg + 1) gd_iq[kg] <= gd_iq[kg-1];
    end
    wire                    g_valid = gd_v[`PFB_XLAT-1];
    wire                    g_tsd   = gd_t[`PFB_XLAT-1];
    wire signed [`IQ_W-1:0] g_i     = gd_iq[`PFB_XLAT-1][`IQ_W-1:0];
    wire signed [`IQ_W-1:0] g_q     = gd_iq[`PFB_XLAT-1][2*`IQ_W-1:`IQ_W];

    gap_detector u_gap (
        .clk(clk), .rstn(rstn),
        .in_valid(g_valid), .in_i(g_i), .in_q(g_q),
        .ts_discont(g_tsd),
        .frame_start(spec_frame), .win_start(win_start),
        .gap_now(), .gap_in_frame(gap_in_frame), .gap_in_win(gap_in_win),
        .win_total(win_total), .win_gapped(win_gapped));

    spec_detector u_det (
        .clk(clk), .rstn(rstn),
        .ch_valid(ch_valid), .ch_idx(ch_idx), .ch_i(ch_i), .ch_q(ch_q),
        .frame_done(frame_done), .frame_ts(frame_ts),
        .gap_in_frame(gap_in_frame),
        .pix_valid(pix_valid), .pix_idx(pix_idx), .pix_raw(pix_raw),
        .pix_snr(pix_snr), .pix_row_last(pix_row_last),
        .spec_frame(spec_frame), .spec_ts(spec_ts), .spec_gap(),
        .desc_valid(desc_valid), .desc(desc), .trk_overflow(trk_overflow));

    always @(posedge clk) begin
        if (!rstn) begin
            win_row   <= {`SPEC_HIST_LOG{1'b0}};
            win_start <= 1'b0;
            win_pre   <= 1'b0;
        end else begin
            win_start <= 1'b0;

            win_pre   <= spec_frame && (win_row == `TILE_T-2);
            if (spec_frame) begin
                if (win_row == `TILE_T-1) begin
                    win_row   <= {`SPEC_HIST_LOG{1'b0}};
                    win_start <= 1'b1;
                end else begin
                    win_row <= win_row + 1'b1;
                end
            end
        end
    end
endmodule

`default_nettype wire
