module dual_port_bram #(
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 8
) (
    input clk,

    input bram_en_a,
    input [DATA_WIDTH / 8 - 1 : 0] bram_we_a,
    input [ADDR_WIDTH - 1 : 0] bram_addr_a,
    input [DATA_WIDTH - 1 : 0] bram_wrdata_a,

    input bram_en_b,
    input [ADDR_WIDTH - 1 : 0] bram_addr_b,
    output reg [DATA_WIDTH - 1 : 0] bram_rddata_b
);
    
    reg [DATA_WIDTH - 1 : 0] mem [0 : (1 << ADDR_WIDTH) - 1];

    integer i;

    always @(posedge clk) begin
        if (bram_en_a) begin
            for (i = 0; i < DATA_WIDTH / 8; i = i + 1) begin
                if (bram_we_a[i]) begin
                    mem[bram_addr_a][8*i +: 8] <= bram_wrdata_a[8*i +: 8];
                end
            end
        end
    end

    always @(posedge clk) begin
        if (bram_en_b) begin
            bram_rddata_b <= mem [bram_addr_b];
        end
    end
endmodule