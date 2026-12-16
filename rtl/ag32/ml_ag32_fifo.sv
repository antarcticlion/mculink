// mculink AG32 FIFO
// 単一クロックの同期 FIFO。読み出しは非同期（mem[rptr]）。
// AG32 の LUT4 スライスだけではディープな FIFO の読み出し mux が重いので、
// 既定は浅め（AW=4, 16 バイト）にし、深くしたいときは M9K の FIFO IP に差し替える。
module ml_ag32_fifo #(
    parameter integer DATA_W = 8,
    parameter integer AW = 4
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clear,
    input  wire              wr_en,
    input  wire [DATA_W-1:0] wr_data,
    output wire              full,
    input  wire              rd_en,
    output wire [DATA_W-1:0] rd_data,
    output wire              empty,
    output wire [AW:0]       level
);
    reg [DATA_W-1:0] mem [0:(1 << AW) - 1];
    reg [AW-1:0] wptr;
    reg [AW-1:0] rptr;
    reg [AW:0]   count;

    wire do_write = wr_en && !full;
    wire do_read  = rd_en && !empty;

    assign full   = count[AW];
    assign empty  = (count == {(AW+1){1'b0}});
    assign level  = count;
    assign rd_data = mem[rptr];

    always @(posedge clk) begin
        if (!rst_n || clear) begin
            wptr  <= {AW{1'b0}};
            rptr  <= {AW{1'b0}};
            count <= {(AW+1){1'b0}};
        end else begin
            if (do_write) begin
                mem[wptr] <= wr_data;
                wptr <= wptr + {{(AW-1){1'b0}}, 1'b1};
            end
            if (do_read) begin
                rptr <= rptr + {{(AW-1){1'b0}}, 1'b1};
            end
            case ({do_write, do_read})
                2'b10: count <= count + {{AW{1'b0}}, 1'b1};
                2'b01: count <= count - {{AW{1'b0}}, 1'b1};
                default: count <= count;
            endcase
        end
    end
endmodule
