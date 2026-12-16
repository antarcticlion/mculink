// mculink AG32 RX PHY
// シンプルな 16bit ワードアドレスのレジスタバス + RX core + RX FIFO。
//
// レジスタ（ワードアドレス）:
//   0 CTRL     : [0] enable, [1] cpol, [2] cpha
//   1 RXTHRESH : [FIFO_AW:0] rx_ready_o を出すレベル上限（リセットは深さの半分）
//   2 RXDATA   : [7:0] 先頭バイトを読んで FIFO から外す（read side effect）
//   3 STATUS   : [0] fifo_empty, [1] fifo_full, [2] overflow, [3] rx_out_valid
//   4 RXLEVEL  : FIFO のバイト数
//   5 CMD      : [0] clear FIFO/core/overflow（write only）
module ml_ag32_rx_phy #(
    parameter integer WIDTH = 1,
    parameter integer FIFO_AW = 4
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              reg_cs,
    input  wire              reg_we,
    input  wire [3:0]        reg_addr,
    input  wire [31:0]       reg_wdata,
    output reg  [31:0]       reg_rdata,
    input  wire              sck_in,
    input  wire [WIDTH-1:0]  data_in,
    output wire              rx_ready_o
);
    localparam [FIFO_AW:0] THRESH_DEFAULT = (1 << (FIFO_AW - 1));

    reg [2:0]       reg_ctrl;
    reg [FIFO_AW:0] reg_rx_thresh;

    wire cmd_clear = reg_cs && reg_we && (reg_addr == 4'd5) && reg_wdata[0];

    // ---- RX core ----
    wire       core_out_valid;
    wire       core_out_ready;
    wire [7:0] core_out_data;
    wire       core_overflow;

    // ---- RX FIFO ----
    wire       fifo_full;
    wire       fifo_empty;
    wire [7:0] fifo_rdata;
    wire [FIFO_AW:0] fifo_level;
    wire fifo_wr_en = core_out_valid && !fifo_full;
    wire fifo_rd_en = reg_cs && !reg_we && (reg_addr == 4'd2) &&
                      !fifo_empty;
    assign core_out_ready = !fifo_full;

    ml_ag32_fifo #(.DATA_W(8), .AW(FIFO_AW)) u_rx_fifo (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cmd_clear),
        .wr_en(fifo_wr_en),
        .wr_data(core_out_data),
        .full(fifo_full),
        .rd_en(fifo_rd_en),
        .rd_data(fifo_rdata),
        .empty(fifo_empty),
        .level(fifo_level)
    );

    ml_spi_rx_core #(.WIDTH(WIDTH)) u_rx_core (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cmd_clear),
        .enable(reg_ctrl[0]),
        .cpol_i(reg_ctrl[1]),
        .cpha_i(reg_ctrl[2]),
        .sck_in(sck_in),
        .data_in(data_in),
        .out_valid(core_out_valid),
        .out_ready(core_out_ready),
        .out_data(core_out_data),
        .overflow(core_overflow)
    );

    reg top_overflow;
    always @(posedge clk) begin
        if (!rst_n || cmd_clear) begin
            top_overflow <= 1'b0;
        end else if (core_out_valid && fifo_full) begin
            top_overflow <= 1'b1;
        end
    end

    wire overflow_all = core_overflow || top_overflow;

    assign rx_ready_o = reg_ctrl[0] && (fifo_level <= reg_rx_thresh);

    always @(posedge clk) begin
        if (!rst_n) begin
            reg_ctrl      <= 3'b000;
            reg_rx_thresh <= THRESH_DEFAULT;
        end else if (reg_cs && reg_we) begin
            case (reg_addr)
                4'd0: reg_ctrl      <= reg_wdata[2:0];
                4'd1: reg_rx_thresh <= reg_wdata[FIFO_AW:0];
                default: ;
            endcase
        end
    end

    always @* begin
        reg_rdata = 32'h0000_0000;
        case (reg_addr)
            4'd0: reg_rdata = {29'b0, reg_ctrl};
            4'd1: reg_rdata = {{(31-FIFO_AW){1'b0}}, reg_rx_thresh};
            4'd2: reg_rdata = {24'b0, fifo_rdata};
            4'd3: reg_rdata = {28'b0, core_out_valid, overflow_all,
                               fifo_full, fifo_empty};
            4'd4: reg_rdata = {{(31-FIFO_AW){1'b0}}, fifo_level};
            default: reg_rdata = 32'h0000_0000;
        endcase
    end
endmodule
