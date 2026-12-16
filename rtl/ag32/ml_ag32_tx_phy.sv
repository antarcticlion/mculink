// mculink AG32 TX PHY
// シンプルな 16bit ワードアドレスのレジスタバス + TX FIFO + packer + TX core。
//
// レジスタ（ワードアドレス）:
//   0 CTRL    : [0] enable, [1] flow_en, [2] cpol
//   1 CLKDIV  : [15:0] half_div（SCK の半周期に相当するクロック数）
//   2 TXDATA  : [7:0] を TX FIFO へ積む（write only）
//   3 STATUS  : [0] fifo_empty, [1] fifo_full, [2] busy, [3] flush_pending
//   4 TXLEVEL : FIFO のバイト数
//   5 CMD     : [0] clear FIFO/packer（write only）, [1] flush（X16 の端数 0 詰め）
module ml_ag32_tx_phy #(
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
    input  wire              tx_ready_i,
    output wire              sck,
    output wire [WIDTH-1:0]  data_out
);
    reg [2:0]  reg_ctrl;
    reg [15:0] reg_clkdiv;

    wire cmd_clear = reg_cs && reg_we && (reg_addr == 4'd5) && reg_wdata[0];
    wire cmd_flush = reg_cs && reg_we && (reg_addr == 4'd5) && reg_wdata[1];

    // ---- TX FIFO ----
    wire       fifo_full;
    wire       fifo_empty;
    wire [7:0] fifo_rdata;
    wire [FIFO_AW:0] fifo_level;
    wire fifo_wr_en = reg_cs && reg_we && (reg_addr == 4'd2) && !fifo_full;
    wire fifo_rd_en;

    ml_ag32_fifo #(.DATA_W(8), .AW(FIFO_AW)) u_tx_fifo (
        .clk(clk),
        .rst_n(rst_n),
        .clear(cmd_clear),
        .wr_en(fifo_wr_en),
        .wr_data(reg_wdata[7:0]),
        .full(fifo_full),
        .rd_en(fifo_rd_en),
        .rd_data(fifo_rdata),
        .empty(fifo_empty),
        .level(fifo_level)
    );

    // ---- packer ----
    wire             pack_in_ready;
    wire             pack_out_valid;
    wire [WIDTH-1:0] pack_out_data;
    wire             pack_out_ready;
    wire             pack_empty;
    reg              flush_pending;

    assign fifo_rd_en = !fifo_empty && pack_in_ready;

    wire packer_flush = flush_pending && fifo_empty && !pack_out_valid &&
                        !pack_empty;

    always @(posedge clk) begin
        if (!rst_n || cmd_clear) begin
            flush_pending <= 1'b0;
        end else if (cmd_flush) begin
            flush_pending <= 1'b1;
        end else if (flush_pending && fifo_empty && pack_empty) begin
            flush_pending <= 1'b0;
        end
    end

    ml_ag32_packer #(.WIDTH(WIDTH)) u_packer (
        .clk(clk),
        .rst_n(rst_n),
        .clear_i(cmd_clear),
        .flush_i(packer_flush),
        .in_valid(!fifo_empty),
        .in_ready(pack_in_ready),
        .in_data(fifo_rdata),
        .out_valid(pack_out_valid),
        .out_ready(pack_out_ready),
        .out_data(pack_out_data),
        .empty_o(pack_empty)
    );

    // ---- TX core ----
    wire tx_busy;
    ml_spi_tx_core #(.WIDTH(WIDTH)) u_tx_core (
        .clk(clk),
        .rst_n(rst_n),
        .enable(reg_ctrl[0]),
        .half_div(reg_clkdiv),
        .flow_en(reg_ctrl[1]),
        .tx_ready_i(tx_ready_i),
        .cpol_i(reg_ctrl[2]),
        .sym_valid(pack_out_valid),
        .sym_ready(pack_out_ready),
        .sym_data(pack_out_data),
        .sck(sck),
        .data_out(data_out),
        .busy(tx_busy)
    );

    wire tx_busy_all = tx_busy || !fifo_empty || pack_out_valid || !pack_empty ||
                       flush_pending;

    always @(posedge clk) begin
        if (!rst_n) begin
            reg_ctrl   <= 3'b000;
            reg_clkdiv <= 16'd7;
        end else if (reg_cs && reg_we) begin
            case (reg_addr)
                4'd0: reg_ctrl   <= reg_wdata[2:0];
                4'd1: reg_clkdiv <= reg_wdata[15:0];
                default: ;
            endcase
        end
    end

    always @* begin
        reg_rdata = 32'h0000_0000;
        case (reg_addr)
            4'd0: reg_rdata = {29'b0, reg_ctrl};
            4'd1: reg_rdata = {16'b0, reg_clkdiv};
            4'd3: reg_rdata = {28'b0, flush_pending, tx_busy_all,
                               fifo_full, fifo_empty};
            4'd4: reg_rdata = {{(31-FIFO_AW){1'b0}}, fifo_level};
            default: reg_rdata = 32'h0000_0000;
        endcase
    end
endmodule
