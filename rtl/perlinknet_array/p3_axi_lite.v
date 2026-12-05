// p3_axi_lite.v -- AXI-Lite control and status registers of the array.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none
`include "p3_defs.vh"

module p3_axi_lite #(
    parameter integer N = `N_INST
)(
    input  wire        s_axi_aclk,
    input  wire        s_axi_aresetn,
    input  wire [11:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output reg  [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [11:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output reg  [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    output wire        ctrl_enable,
    output wire        ctrl_pipe_rst,

    input  wire        sch_busy,
    input  wire        trk_overflow,
    input  wire [N:0]  dbuf_ovf,
    input  wire [31:0] win_total,
    input  wire [31:0] win_gapped,
    input  wire [31:0] n_bind,
    input  wire [31:0] n_hop,
    input  wire [31:0] n_overflow,
    input  wire [`NTRK_LOG:0] ring_n,
    input  wire [(N+1)*32-1:0] id_row,
    input  wire [(N+1)*16-1:0] id_nwin
);
    reg [31:0] reg_ctrl;
    assign ctrl_enable   = reg_ctrl[0];
    assign ctrl_pipe_rst = reg_ctrl[1];

    reg [11:0] awaddr_l;
    reg        aw_en;
    wire       wr_en = s_axi_awready & s_axi_wready & s_axi_awvalid & s_axi_wvalid;

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awready <= 1'b0;
            s_axi_wready  <= 1'b0;
            awaddr_l      <= 12'd0;
            aw_en         <= 1'b1;
        end else if (~s_axi_awready && s_axi_awvalid && s_axi_wvalid && aw_en) begin
            s_axi_awready <= 1'b1;
            s_axi_wready  <= 1'b1;
            awaddr_l      <= s_axi_awaddr;
            aw_en         <= 1'b0;
        end else begin
            s_axi_awready <= 1'b0;
            s_axi_wready  <= 1'b0;
            if (s_axi_bready && s_axi_bvalid) aw_en <= 1'b1;
        end
    end

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_bvalid <= 1'b0;
            s_axi_bresp  <= 2'b00;
        end else if (wr_en && !s_axi_bvalid) begin
            s_axi_bvalid <= 1'b1;
            s_axi_bresp  <= 2'b00;
        end else if (s_axi_bready && s_axi_bvalid) begin
            s_axi_bvalid <= 1'b0;
        end
    end

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) reg_ctrl <= 32'd0;
        else if (wr_en) begin
            case (awaddr_l[11:2])
                10'h000: reg_ctrl <= s_axi_wdata;
                default: ;
            endcase
        end
    end

    reg [11:0] araddr_l;
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_arready <= 1'b0;
            araddr_l      <= 12'd0;
        end else if (~s_axi_arready && s_axi_arvalid) begin
            s_axi_arready <= 1'b1;
            araddr_l      <= s_axi_araddr;
        end else begin
            s_axi_arready <= 1'b0;
        end
    end

    wire [4:0] ridx = araddr_l[6:2];
    wire       is_id = (araddr_l[11:8] == 4'h1);
    wire       is_nw = (araddr_l[11:8] == 4'h2);

    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_rvalid <= 1'b0;
            s_axi_rresp  <= 2'b00;
            s_axi_rdata  <= 32'd0;
        end else if (s_axi_arready && s_axi_arvalid && !s_axi_rvalid) begin
            s_axi_rvalid <= 1'b1;
            s_axi_rresp  <= 2'b00;
            if (is_id)      s_axi_rdata <= (ridx <= N) ? id_row[ridx*32 +: 32] : 32'd0;
            else if (is_nw) s_axi_rdata <= (ridx <= N)
                                            ? {16'd0, id_nwin[ridx*16 +: 16]} : 32'd0;
            else case (araddr_l[11:2])

                10'h000: s_axi_rdata <= reg_ctrl;
                10'h001: s_axi_rdata <= {29'd0, |dbuf_ovf, trk_overflow, sch_busy};
                10'h002: s_axi_rdata <= {26'd0, N[5:0]};
                10'h003: s_axi_rdata <= win_total;
                10'h004: s_axi_rdata <= win_gapped;
                10'h005: s_axi_rdata <= n_bind;
                10'h006: s_axi_rdata <= n_hop;
                10'h007: s_axi_rdata <= n_overflow;
                10'h008: s_axi_rdata <= {26'd0, ring_n};
                10'h009: s_axi_rdata <= 32'h5033_5F31;
                default: s_axi_rdata <= 32'hDEAD_BEEF;
            endcase
        end else if (s_axi_rvalid && s_axi_rready) begin
            s_axi_rvalid <= 1'b0;
        end
    end
endmodule

`default_nettype wire
