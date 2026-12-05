// tpl_bcast.v -- Template table store (four banks in UltraRAM) that streams the templates to every instance.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`default_nettype none

module tpl_bcast #(
    parameter integer TPB    = 2560,
    parameter integer T_FEAT = 6144,
    parameter integer T_EMIT = 96,
    parameter         TFILE0 = "",
    parameter         TFILE1 = "",
    parameter         TFILE2 = "",
    parameter         TFILE3 = ""
)(
    input  wire              clk,
    input  wire              rstn,
    input  wire              win_start,

    input  wire              t_ld_en,
    input  wire [1:0]        t_ld_bank,
    input  wire [16:0]       t_ld_addr,
    input  wire [71:0]       t_ld_data,
    input  wire              t_ld_len,
    input  wire              t_ld_bnd,

    input  wire [16:0]       rb_addr,

    output reg               sch_busy,
    output reg               sch_go,
    output reg               sch_done,
    output reg               sch_pp,

    output reg  [3:0]        s_v,
    output reg  [255:0]      s_d,
    output reg  [7:0]        s_lab,
    output reg  [4:0]        s_j,
    output reg               s_last,
    output reg               s_end,
    output reg  [6:0]        b1, b2, b3
);
    localparam integer DEPTH = TPB * 32;
    (* ram_style = "ultra" *) reg [71:0] m0 [0:DEPTH-1];
    (* ram_style = "ultra" *) reg [71:0] m1 [0:DEPTH-1];
    (* ram_style = "ultra" *) reg [71:0] m2 [0:DEPTH-1];
    (* ram_style = "ultra" *) reg [71:0] m3 [0:DEPTH-1];
`ifndef SYNTHESIS
    initial begin
        if (TFILE0 != "") $readmemh(TFILE0, m0);
        if (TFILE1 != "") $readmemh(TFILE1, m1);
        if (TFILE2 != "") $readmemh(TFILE2, m2);
        if (TFILE3 != "") $readmemh(TFILE3, m3);
    end
`endif
    reg [11:0] len [0:3];
    always @(posedge clk) begin
        if (t_ld_en) begin
            case (t_ld_bank)
            2'd0: m0[t_ld_addr] <= t_ld_data;
            2'd1: m1[t_ld_addr] <= t_ld_data;
            2'd2: m2[t_ld_addr] <= t_ld_data;
            2'd3: m3[t_ld_addr] <= t_ld_data;
            endcase
        end
    end
    always @(posedge clk) begin
        if (!rstn) begin
            len[0] <= 12'd0; len[1] <= 12'd0; len[2] <= 12'd0; len[3] <= 12'd0;
            b1 <= 7'd127; b2 <= 7'd127; b3 <= 7'd127;
        end else begin
            if (t_ld_len) len[t_ld_bank] <= t_ld_data[11:0];
            if (t_ld_bnd) begin b1 <= t_ld_data[6:0]; b2 <= t_ld_data[13:7]; b3 <= t_ld_data[20:14]; end
        end
    end

    reg [17:0] cnt;
    reg        run;
    reg [16:0] ra;
    reg        rd_v;
    reg [16:0] ra_q;
    reg [71:0] q0, q1, q2, q3;
    localparam integer T_STR = T_FEAT;
    localparam integer T_END = T_FEAT + DEPTH;
    localparam integer T_DONE = T_END + 2 + T_EMIT;

    always @(posedge clk) begin
        if (!rstn) begin
            run <= 1'b0; cnt <= 18'd0; sch_go <= 1'b0; sch_done <= 1'b0; sch_busy <= 1'b0;
            sch_pp <= 1'b0; rd_v <= 1'b0; ra <= 17'd0;
        end else begin
            sch_go <= 1'b0; sch_done <= 1'b0;
            if (!run && win_start) begin
                run <= 1'b1; cnt <= 18'd0; sch_go <= 1'b1; sch_busy <= 1'b1; sch_pp <= ~sch_pp;
            end else if (run) begin
                cnt <= cnt + 18'd1;
                if (cnt == T_DONE) begin run <= 1'b0; sch_done <= 1'b1; sch_busy <= 1'b0; end
            end
            rd_v <= run && (cnt >= T_STR) && (cnt < T_END);
            ra   <= (run && (cnt >= T_STR) && (cnt < T_END)) ? (cnt - T_STR) : (run ? 17'd0 : rb_addr);
        end
    end

    reg rd_v2; reg [16:0] ra2;
    always @(posedge clk) begin
        q0 <= m0[ra]; q1 <= m1[ra]; q2 <= m2[ra]; q3 <= m3[ra];
        rd_v2 <= rd_v; ra2 <= ra;
    end
    always @(posedge clk) begin
        if (!rstn) begin
            s_v <= 4'd0; s_end <= 1'b0; s_last <= 1'b0;
        end else begin
            s_v[0] <= rd_v2 && (ra2[16:5] < len[0]);
            s_v[1] <= rd_v2 && (ra2[16:5] < len[1]);
            s_v[2] <= rd_v2 && (ra2[16:5] < len[2]);
            s_v[3] <= rd_v2 && (ra2[16:5] < len[3]);
            s_d    <= {q3[63:0], q2[63:0], q1[63:0], q0[63:0]};
            s_lab  <= {q3[65:64], q2[65:64], q1[65:64], q0[65:64]};
            s_j    <= ra2[4:0];
            s_last <= rd_v2 && (ra2[4:0] == 5'd31);
            s_end  <= rd_v2 && (ra2 == DEPTH - 1);
        end
    end
endmodule

`default_nettype wire
