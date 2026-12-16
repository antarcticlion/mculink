// mculink AG32 RX core
// 外部クロック（SCK）を clk で 2 段同期してエッジを拾い、WIDTH 本のデータ線を
// 1 シンボルずつ取り込んでバイト列にする。受信専用スレーブ。
// 4 バイトの小さい出力 FIFO を持ち、out_valid/out_ready で流す。
module ml_spi_rx_core #(
    parameter integer WIDTH = 1
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clear,
    input  wire              enable,
    input  wire              cpol_i,
    input  wire              cpha_i,
    input  wire              sck_in,
    input  wire [WIDTH-1:0]  data_in,
    output wire              out_valid,
    input  wire              out_ready,
    output wire [7:0]        out_data,
    output reg               overflow
);
    // 2 段同期
    reg sck_m, sck_s, sck_prev;
    reg [WIDTH-1:0] data_m, data_s;

    always @(posedge clk) begin
        if (!rst_n) begin
            sck_m    <= 1'b0;
            sck_s    <= 1'b0;
            sck_prev <= 1'b0;
            data_m   <= {WIDTH{1'b0}};
            data_s   <= {WIDTH{1'b0}};
        end else begin
            sck_m    <= sck_in;
            sck_s    <= sck_m;
            sck_prev <= sck_s;
            data_m   <= data_in;
            data_s   <= data_m;
        end
    end

    wire sck_rise = sck_s && !sck_prev;
    wire sck_fall = !sck_s && sck_prev;
    // CPOL==CPHA のときサンプルは立上り、違うときは立下り。
    wire sample_rise = (cpol_i == cpha_i);
    wire sample_en = enable && (sample_rise ? sck_rise : sck_fall);

    // 小さい出力 FIFO（4 バイト）
    wire       mini_full;
    wire       mini_empty;
    wire [7:0] mini_rd_data;
    wire       mini_wr_en;
    wire [7:0] mini_wr_data;
    wire       mini_rd_en = !mini_empty && out_ready;
    wire [2:0] mini_level;

    ml_ag32_fifo #(.DATA_W(8), .AW(2)) u_rx_mini (
        .clk(clk),
        .rst_n(rst_n),
        .clear(clear),
        .wr_en(mini_wr_en),
        .wr_data(mini_wr_data),
        .full(mini_full),
        .rd_en(mini_rd_en),
        .rd_data(mini_rd_data),
        .empty(mini_empty),
        .level(mini_level)
    );

    assign out_valid = !mini_empty;
    assign out_data  = mini_rd_data;

    generate
        if (WIDTH == 16) begin : g_w16
            reg [15:0] wbuf;
            reg [1:0]  wcount;

            assign mini_wr_en   = (wcount != 2'd0) && !mini_full;
            assign mini_wr_data = (wcount == 2'd2) ? wbuf[15:8] : wbuf[7:0];

            always @(posedge clk) begin
                if (!rst_n || clear) begin
                    wbuf     <= 16'h0000;
                    wcount   <= 2'd0;
                    overflow <= 1'b0;
                end else begin
                    if ((wcount != 2'd0) && !mini_full) begin
                        wcount <= wcount - 2'd1;
                    end else if ((wcount != 2'd0) && mini_full) begin
                        overflow <= 1'b1;
                    end
                    if (sample_en) begin
                        if (wcount == 2'd0) begin
                            wbuf   <= data_s;
                            wcount <= 2'd2;
                        end else begin
                            overflow <= 1'b1;
                        end
                    end
                end
            end
        end else begin : g_w8
            reg [15:0] sh;
            reg [4:0]  nbits;

            wire [15:0] sh_next = (sh << WIDTH) | {{(16-WIDTH){1'b0}}, data_s};
            wire [4:0]  nb_next = nbits + WIDTH;
            wire        byte_done = sample_en && (nb_next >= 5'd8);

            assign mini_wr_en   = byte_done && !mini_full;
            assign mini_wr_data = sh_next[7:0];

            always @(posedge clk) begin
                if (!rst_n || clear) begin
                    sh       <= 16'h0000;
                    nbits    <= 5'd0;
                    overflow <= 1'b0;
                end else if (sample_en) begin
                    if (nb_next >= 5'd8) begin
                        sh    <= 16'h0000;
                        nbits <= 5'd0;
                        if (mini_full) begin
                            overflow <= 1'b1;
                        end
                    end else begin
                        sh    <= sh_next;
                        nbits <= nb_next;
                    end
                end
            end
        end
    endgenerate
endmodule
