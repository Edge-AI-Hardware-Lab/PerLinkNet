// p3_sfifo.v -- Synchronous FIFO used by the board wrapper.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`timescale 1ns / 1ps
`default_nettype none

module p3_sfifo #(
    parameter integer DW = 64,
    parameter integer AW = 6
)(
    input  wire          clk,
    input  wire          rst,
    input  wire          push,
    input  wire [DW-1:0] din,
    input  wire          pop,
    output wire [DW-1:0] dout,
    output wire          empty,
    output wire          full,
    output reg           ovf
);
    (* ram_style = "distributed" *) reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [AW:0] wp, rp;
    assign empty = (wp == rp);
    assign full  = (wp[AW] != rp[AW]) && (wp[AW-1:0] == rp[AW-1:0]);
    assign dout  = mem[rp[AW-1:0]];
    wire do_push = push & ~full;
    wire do_pop  = pop & ~empty;

    always @(posedge clk) begin
        if (do_push) wp <= wp + 1'b1;
        if (do_pop)  rp <= rp + 1'b1;
        ovf <= push & full;
        if (rst) begin
            wp <= {(AW+1){1'd0}}; rp <= {(AW+1){1'd0}}; ovf <= 1'd0;
        end
    end
    always @(posedge clk) if (do_push) mem[wp[AW-1:0]] <= din;
endmodule

`default_nettype wire
