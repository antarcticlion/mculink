// mculink AG32 TX core
// WIDTH 本のデータ線と SCK を出す送信専用マスター。
// 全 SPI モード（CPOL/CPHA）で、データは SCK がアイドルの間に更新し、
// アクティブエッジの前にセットアップ時間を作る。
module ml_spi_tx_core #(
    parameter integer WIDTH = 1
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              enable,
    input  wire [15:0]       half_div,
    input  wire              flow_en,
    input  wire              tx_ready_i,
    input  wire              cpol_i,
    input  wire              sym_valid,
    output wire              sym_ready,
    input  wire [WIDTH-1:0]  sym_data,
    output reg               sck,
    output reg  [WIDTH-1:0]  data_out,
    output wire              busy
);
    localparam [1:0] ST_IDLE = 2'd0;
    localparam [1:0] ST_SETUP = 2'd1;
    localparam [1:0] ST_ACTIVE = 2'd2;
    localparam [1:0] ST_GAP = 2'd3;

    reg [1:0]  state;
    reg [15:0] cnt;

    wire idle_level = cpol_i;
    wire load_ok = enable && sym_valid && !(flow_en && !tx_ready_i);

    assign sym_ready = (state == ST_IDLE) && enable &&
                       !(flow_en && !tx_ready_i);
    assign busy = (state != ST_IDLE);

    always @(posedge clk) begin
        if (!rst_n) begin
            state    <= ST_IDLE;
            cnt      <= 16'd0;
            sck      <= 1'b0;
            data_out <= {WIDTH{1'b0}};
        end else begin
            case (state)
                ST_IDLE: begin
                    sck <= idle_level;
                    if (load_ok) begin
                        data_out <= sym_data;
                        cnt <= half_div;
                        state <= ST_SETUP;
                    end
                end
                ST_SETUP: begin
                    if (cnt == 16'd0) begin
                        sck <= ~idle_level;
                        cnt <= half_div;
                        state <= ST_ACTIVE;
                    end else begin
                        cnt <= cnt - 16'd1;
                    end
                end
                ST_ACTIVE: begin
                    if (cnt == 16'd0) begin
                        sck <= idle_level;
                        state <= ST_GAP;
                    end else begin
                        cnt <= cnt - 16'd1;
                    end
                end
                default: begin // ST_GAP
                    state <= ST_IDLE;
                end
            endcase
        end
    end
endmodule
