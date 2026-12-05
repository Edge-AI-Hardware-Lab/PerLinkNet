// p3_afifo.v -- Asynchronous FIFO used by the board wrapper.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`timescale 1ns / 1ps
`default_nettype none

module p3_afifo #(
    parameter integer DW = 64,
    parameter integer AW = 9
)(
    input  wire          wr_clk,
    input  wire          wr_rst,
    input  wire          wr_en,
    input  wire [DW-1:0] wr_data,
    output wire          wr_full,
    output reg           wr_ovf,
    output reg  [AW:0]   wr_used,

    input  wire          rd_clk,
    input  wire          rd_rst,
    input  wire          rd_en,
    output reg  [DW-1:0] rd_data,
    output wire          rd_empty,
    output reg  [AW:0]   rd_used
);
    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [AW:0]   wb, wg, rb, rg;

    (* ASYNC_REG = "TRUE" *) reg [AW:0] rg_gs1, rg_gs2;
    wire [AW:0] wb_n = wb + 1'b1;
    assign wr_full = (wg == {~rg_gs2[AW:AW-1], rg_gs2[AW-2:0]});
    wire        wr_do = wr_en & ~wr_full;

    always @(posedge wr_clk) begin
        if (wr_do) begin
            wb <= wb_n;
            wg <= wb_n ^ (wb_n >> 1);
        end
        rg_gs1 <= rg;
        rg_gs2 <= rg_gs1;
        wr_ovf <= wr_en & wr_full;
        if (wr_rst) begin
            wb <= {(AW+1){1'd0}}; wg <= {(AW+1){1'd0}}; wr_ovf <= 1'd0;
            rg_gs1 <= {(AW+1){1'd0}}; rg_gs2 <= {(AW+1){1'd0}};
        end
    end
    always @(posedge wr_clk) if (wr_do & ~wr_rst) mem[wb[AW-1:0]] <= wr_data;

    (* ASYNC_REG = "TRUE" *) reg [AW:0] wg_gs1, wg_gs2;
    wire [AW:0] rb_n = rb + 1'b1;
    assign rd_empty = (rg == wg_gs2);
    wire        rd_do = rd_en & ~rd_empty;

    always @(posedge rd_clk) begin
        if (rd_rst) begin
            rb <= {(AW+1){1'b0}}; rg <= {(AW+1){1'b0}};
            wg_gs1 <= {(AW+1){1'b0}}; wg_gs2 <= {(AW+1){1'b0}};
        end else begin
            wg_gs1 <= wg;
            wg_gs2 <= wg_gs1;
            if (rd_do) begin
                rb <= rb_n;
                rg <= rb_n ^ (rb_n >> 1);
            end
        end
    end
    always @(posedge rd_clk) if (rd_do) rd_data <= mem[rb[AW-1:0]];

    function [AW:0] g2b;
        input [AW:0] g;
        integer k;
        begin
            g2b[AW] = g[AW];
            for (k = AW-1; k >= 0; k = k-1) g2b[k] = g2b[k+1] ^ g[k];
        end
    endfunction

    reg [AW:0] rbin_w, wbin_r;
    always @(posedge wr_clk) begin
        if (wr_rst) begin rbin_w <= {(AW+1){1'b0}}; wr_used <= {(AW+1){1'b0}}; end
        else begin
            rbin_w  <= g2b(rg_gs2);
            wr_used <= wb - rbin_w;
        end
    end
    always @(posedge rd_clk) begin
        if (rd_rst) begin wbin_r <= {(AW+1){1'b0}}; rd_used <= {(AW+1){1'b0}}; end
        else begin
            wbin_r  <= g2b(wg_gs2);
            rd_used <= wbin_r - rb;
        end
    end
endmodule

`default_nettype wire
