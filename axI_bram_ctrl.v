module axi_bram_ctrl #( 
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 32,
    parameter MEM_BYTES = 4096,
    parameter BASE_ADDR = 32'h4000_0000,
    parameter MEM_ADDR_BITS = $clog2(MEM_BYTES / (DATA_WIDTH / 8))
) (
    //GLOBAL SIGNALS
    input ACLK,
    input ARESETn,

    //WRITE ADDRESS CHANNEL SIGNALS
    input [ADDR_WIDTH - 1 : 0] S_AXI_AWADDR,
    input S_AXI_AWVALID,
    output reg S_AXI_AWREADY,

    //WRITE DATA CHANNEL SIGNALS
    input [DATA_WIDTH - 1 : 0] S_AXI_WDATA,
    input [DATA_WIDTH / 8 - 1 : 0] S_AXI_WSTRB,
    input S_AXI_WVALID,
    output reg S_AXI_WREADY,

    //WRITE RESPONSE CHANNEL SIGNALS
    output reg [1:0] S_AXI_BRESP,
    output reg S_AXI_BVALID,
    input S_AXI_BREADY,

    //READ ADDRESS CHANNEL SIGNALS
    input [ADDR_WIDTH - 1 : 0] S_AXI_ARADDR,
    input S_AXI_ARVALID,
    output S_AXI_ARREADY,

    //READ DATA CHANNEL SIGNALS
    output reg [DATA_WIDTH - 1 : 0] S_AXI_RDATA,
    output reg [1:0] S_AXI_RRESP,
    output reg S_AXI_RVALID,
    input S_AXI_RREADY,

    //BRAM PORT-A SIGNALS
    output reg bram_en_a,
    output reg [DATA_WIDTH / 8 - 1 : 0] bram_we_a,
    output reg [MEM_ADDR_BITS - 1 : 0] bram_addr_a,
    output reg [DATA_WIDTH - 1 : 0] bram_wrdata_a,

    //BRAM PORT-B SIGNALS
    output reg bram_en_b,
    output reg [MEM_ADDR_BITS - 1 : 0] bram_addr_b,
    input [DATA_WIDTH - 1 : 0] bram_rddata_b
);

localparam integer STRB_WIDTH = DATA_WIDTH / 8;
localparam integer MEM_WORDS = MEM_BYTES / STRB_WIDTH;

localparam integer MAX_SIZE = $clog2(DATA_WIDTH / 8);

//FSM STATES
localparam [1:0] 
    WR_IDLE  = 2'b00,
    WR_DATA  = 2'b01,
    WR_WRITE = 2'b10,
    WR_RESP  = 2'b11;

localparam [1:0]
    RD_IDLE = 2'b00,
    RD_DATA = 2'b01;

reg [1:0] wr_state;
reg [1:0] rd_state;

//INTERNAL REGISTERS
reg [ADDR_WIDTH - 1 : 0] awaddr_reg;
reg [ADDR_WIDTH - 1 : 0] araddr_reg;
reg [DATA_WIDTH - 1 : 0] wdata_reg;
reg [DATA_WIDTH / 8 - 1 : 0] wstrb_reg;

//INTERNAL SIGNALS TO INDICATE HANDSHAKE STATUS
reg aw_received;
reg w_received;

//WRITE STATES
always @(posedge ACLK) begin
    if (!ARESETn) begin
        wr_state      <= WR_IDLE;

        aw_received   <= 1'b0;
        w_received    <= 1'b0;
        
        S_AXI_AWREADY <= 1'b0;
        S_AXI_WREADY  <= 1'b0;
        
        S_AXI_BVALID  <= 1'b0;
        S_AXI_BRESP   <= 2'b00;

        bram_en_a     <= 1'b0;
        bram_we_a     <= '0;
        bram_addr_a   <= '0;
        bram_wrdata_a <= '0;
    end

    else begin
        bram_en_a <= 1'b0;
        bram_we_a <= '0;

        case (wr_state)
            WR_IDLE : begin
                S_AXI_AWREADY <= 1'b1;
                S_AXI_WREADY  <= 1'b1;

                S_AXI_BVALID <= 1'b0;

                if (S_AXI_AWVALID && S_AXI_AWREADY) begin
                    awaddr_reg  <= S_AXI_AWADDR [ADDR_WIDTH + 1 : 2];
                    aw_received <= 1'b1;
                end

                if (S_AXI_WVALID && S_AXI_WREADY) begin
                    wdata_reg  <= S_AXI_WDATA;
                    wstrb_reg  <= S_AXI_WSTRB;
                    w_received <= 1'b1;
                end

                if ((S_AXI_AWVALID && S_AXI_AWREADY) && (S_AXI_WVALID && S_AXI_WREADY)) begin
                    wr_state <= WR_WRITE;
                end

                else if (S_AXI_AWVALID && S_AXI_AWREADY) begin
                    wr_state <= WR_DATA;
                end

                else if (S_AXI_WVALID && S_AXI_WREADY) begin
                    wr_state <= WR_DATA;
                end
            end 

            WR_DATA : begin
                S_AXI_AWREADY <= !aw_received;
                S_AXI_WREADY  <= !w_received;

                if (!aw_received && S_AXI_AWVALID && S_AXI_AWREADY) begin
                    awaddr_reg  <= S_AXI_AWADDR [ADDR_WIDTH + 1 : 2];
                    aw_received <= 1'b1;
                end

                if (!w_received && S_AXI_WVALID && S_AXI_WREADY) begin
                    wdata_reg  <= S_AXI_WDATA;
                    wstrb_reg  <= S_AXI_WSTRB;
                    w_received <= 1'b1;
                end

                if (aw_received && w_received) begin
                    wr_state <= WR_WRITE;
                end
            end

            WR_WRITE : begin
                bram_en_a     <= 1'b1;
                bram_we_a     <= wstrb_reg;
                bram_addr_a   <= awaddr_reg;
                bram_wrdata_a <= wdata_reg;

                S_AXI_BRESP  <= 2'b00;
                S_AXI_BVALID <= 1'b1;

                S_AXI_AWREADY <= 1'b0;
                S_AXI_WREADY  <= 1'b0;

                wr_state <= WR_RESP;
            end

            WR_RESP : begin
                S_AXI_AWREADY <= 1'b0;
                S_AXI_WREADY  <= 1'b0;

                if (S_AXI_BVALID && S_AXI_BREADY) begin
                    S_AXI_BVALID <= 1'b0;

                    aw_received <= 1'b0;
                    w_received  <= 1'b0;

                    wr_state <= WR_IDLE;
                end
            end

            default : begin
                wr_state <= WR_IDLE;
            end
            
        endcase
    end
end
       
endmodule