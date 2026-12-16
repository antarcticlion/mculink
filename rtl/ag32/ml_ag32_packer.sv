// mculink AG32 TX packer
// バイト列を WIDTH ビットのシンボル列へ詰める。
// バイトは MSB 先。シンボルの bit WIDTH-1 が最初のクロック（lane WIDTH-1）。
// WIDTH は 1, 2, 4, 8, 16 のいずれか。
module ml_ag32_packer #(
    parameter integer WIDTH = 1
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clear_i,
    input  wire              flush_i,
    input  wire              in_valid,
    output wire              in_ready,
    input  wire [7:0]        in_data,
    output wire              out_valid,
    input  wire              out_ready,
    output wire [WIDTH-1:0]  out_data,
    output wire              empty_o
);
    // 有効ビットは buf の上位（bit15 側）から詰める。
    reg [15:0] buf;
    reg [4:0]  nbits;

    assign out_valid = (nbits >= WIDTH);
    assign out_data  = buf[15 -: WIDTH];
    assign empty_o   = (nbits == 5'd0);

    // 消費と入力が同じサイクルに重ならないようにしている。
    assign in_ready = !(out_valid && out_ready) &&
                      ((nbits == 5'd0) ||
                       ((WIDTH == 16) && (nbits == 5'd8)));

    always @(posedge clk) begin
        if (!rst_n || clear_i) begin
            buf   <= 16'h0000;
            nbits <= 5'd0;
        end else if (out_valid && out_ready) begin
            buf   <= buf << WIDTH;
            nbits <= nbits - WIDTH;
        end else if (in_valid && in_ready) begin
            if (nbits == 5'd0) begin
                buf[15:8] <= in_data;
                nbits <= 5'd8;
            end else begin
                // WIDTH == 16 で 1 バイト待っているところへ 2 バイト目。
                buf[7:0] <= in_data;
                nbits <= 5'd16;
            end
        end else if (flush_i && (WIDTH == 16) && (nbits == 5'd8) &&
                     !out_valid) begin
            // X16 の端数バイトを 0 詰めで 1 シンボルにする。
            buf[7:0] <= 8'h00;
            nbits <= 5'd16;
        end
    end
endmodule
