// desc_fifo.v -- Descriptor FIFO in front of each classifier instance.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module desc_fifo #(
    parameter integer DEPTH = `D_BUF,
    parameter integer AW    = `D_BUF_LOG
)(
    input  wire                 clk,
    input  wire                 rstn,
    input  wire                 flush,
    input  wire                 wr,
    input  wire [`DESC_W-1:0]   din,
    input  wire                 rd,
    output wire                 empty,
    output wire [`DESC_W-1:0]   dout,
    output reg                  ovf
);
    reg [`DESC_W-1:0] mem [0:DEPTH-1];
    reg [AW:0] wp, rp;

    wire full = ((wp[AW] != rp[AW]) && (wp[AW-1:0] == rp[AW-1:0]));
    assign empty = (wp == rp);
    assign dout  = mem[rp[AW-1:0]];

    always @(posedge clk) begin
        if (!rstn) begin
            wp <= 0; rp <= 0; ovf <= 1'b0;
        end else if (flush) begin
            wp <= 0; rp <= 0;
        end else begin
            if (wr) begin
                if (!full) begin
                    mem[wp[AW-1:0]] <= din;
                    wp <= wp + 1'b1;
                end else begin
                    ovf <= 1'b1;
                end
            end
            if (rd && !empty) rp <= rp + 1'b1;
        end
    end
endmodule

`default_nettype wire
