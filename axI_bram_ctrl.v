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

    input [7:0] S_AXI_AWLEN,
    input [2:0] S_AXI_AWSIZE,
    input [1:0] S_AXI_AWBURST,

    //WRITE DATA CHANNEL SIGNALS
    input [DATA_WIDTH - 1 : 0] S_AXI_WDATA,
    input [DATA_WIDTH / 8 - 1 : 0] S_AXI_WSTRB,
    input S_AXI_WLAST,
    input S_AXI_WVALID,
    output reg S_AXI_WREADY,

    //WRITE RESPONSE CHANNEL SIGNALS
    output reg [1:0] S_AXI_BRESP,
    output reg S_AXI_BVALID,
    input S_AXI_BREADY,

    //READ ADDRESS CHANNEL SIGNALS
    input [ADDR_WIDTH - 1 : 0] S_AXI_ARADDR,
    input S_AXI_ARVALID,
    output reg S_AXI_ARREADY,

    input [7:0] S_AXI_ARLEN,
    input [2:0] S_AXI_ARSIZE,
    input [1:0] S_AXI_ARBURST,

    //READ DATA CHANNEL SIGNALS
    output reg [DATA_WIDTH - 1 : 0] S_AXI_RDATA,
    output reg [1:0] S_AXI_RRESP,
    output reg S_AXI_RLAST,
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
localparam integer BYTE_ADDR_WIDTH = $clog2(DATA_WIDTH / 8);

//FSM STATES
localparam [1:0] 
    WR_IDLE  = 2'b00,
    WR_DATA  = 2'b01,
    WR_WRITE = 2'b10,
    WR_RESP  = 2'b11;

localparam [1:0]
    RD_IDLE = 2'b00,
    RD_READ = 2'b01,
    RD_DATA = 2'b10;

reg [1:0] wr_state;
reg [1:0] rd_state;

//ADDRESS INTERNAL REGISTERS
reg [ADDR_WIDTH - 1 : 0] wr_current_addr;

reg [DATA_WIDTH - 1 : 0] wdata_reg;
reg [DATA_WIDTH / 8 - 1 : 0] wstrb_reg;

//INTERNAL SIGNALS TO INDICATE HANDSHAKE STATUS
reg aw_received;
reg w_received;

//INTERNAL REGISTERS FOR WRITE BURST OPERATION
reg [7:0] awlen_reg;
reg [2:0] awsize_reg;
reg [1:0] awburst_reg;

reg [7:0] wr_beat_count;
reg [7:0] wr_bytes_per_beat;

reg [ADDR_WIDTH - 1 : 0] wr_wrap_mask;
reg [ADDR_WIDTH - 1 : 0] wr_wrap_base;

reg wlast_reg;

assign wr_bytes_per_beat = 8'd1 << awsize_reg;

//INTERNAL REGISTERS FOR READ BURST OPERATION
reg [ADDR_WIDTH - 1 : 0] r_current_addr;

reg [7:0] arlen_reg;
reg [2:0] arsize_reg;
reg [1:0] arburst_reg;

reg [7:0] r_beat_count;
reg [7:0] r_bytes_per_beat;

reg [ADDR_WIDTH - 1 : 0] r_wrap_mask;
reg [ADDR_WIDTH - 1 : 0] r_wrap_base;

reg rlast_reg;

assign r_bytes_per_beat = 8'd1 << arsize_reg;

//INTERNAL REGISTERS FOR ERRROR HANDLING (DECERR)
reg wr_decerr;
reg rd_decerr;

wire wr_addr_decerr;
wire rd_addr_decerr;

assign wr_addr_decerr = (S_AXI_AWADDR < BASE_ADDR) || ((S_AXI_AWADDR + ((S_AXI_AWLEN + 1) << S_AXI_AWSIZE) - 1) >= (BASE_ADDR + MEM_BYTES));
assign rd_addr_decerr = (S_AXI_ARADDR < BASE_ADDR) || ((S_AXI_ARADDR + ((S_AXI_ARLEN + 1) << S_AXI_ARSIZE) - 1) >= (BASE_ADDR + MEM_BYTES));

reg [ADDR_WIDTH - 1 : 0] wr_addr;
reg [ADDR_WIDTH - 1 : 0] rd_addr;

assign wr_addr = wr_current_addr [11:2];
assign rd_addr = r_current_addr [11:2];

reg wr_wlast_err_latched;

//INTERNAL REGISTERS FOR ERROR HANDLING (SLVERR)
reg wr_size_err_latched;
reg rd_size_err_latched;

reg wr_align_err_latched;
reg rd_align_err_latched;

wire wr_size_err;
wire rd_size_err;

assign wr_size_err = (S_AXI_AWSIZE > MAX_SIZE);
assign rd_size_err = (S_AXI_ARSIZE > MAX_SIZE);

wire wr_align_err;
wire rd_align_err;

assign wr_align_err = (S_AXI_AWSIZE == 0) ? 1'b0 : |((S_AXI_AWADDR - BASE_ADDR)[S_AXI_AWSIZE - 1]);
assign rd_align_err = (S_AXI_ARSIZE == 0) ? 1'B0 : |((S_AXI_ARADDR - BASE_ADDR)[S_AXI_ARSIZE - 1]);

reg wr_burst_err_latched;
reg rd_burst_err_latched;

wire wr_burst_err;
wire rd_burst_err;

assign wr_burst_err = (S_AXI_AWBURST == 2'b11);
assign rd_burst_err = (S_AXI_AWBURST == 2'b11);
//PRIORITY FOR ERRORS
wire wr_resp_decerr = wr_decerr;
wire wr_resp_slverr = ~wr_decerr & wr_size_err_latched;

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

        awsize_reg    <= '0;
    end

    else begin
        case (wr_state)
            WR_IDLE : begin
                S_AXI_AWREADY <= 1'b1;
                S_AXI_WREADY  <= 1'b1;

                S_AXI_BVALID <= 1'b0;

                if (S_AXI_AWVALID && S_AXI_AWREADY) begin
                    aw_received <= 1'b1;

                    
                    wr_current_addr  <= S_AXI_AWADDR;
                    awlen_reg   <= S_AXI_AWLEN;
                    awsize_reg  <= S_AXI_AWSIZE;
                    awburst_reg <= S_AXI_AWBURST;
                    wr_beat_count <= 8'd0;

                    //WRAP CALCULATIONS
                    wr_wrap_mask <= ((S_AXI_AWLEN + 1) << S_AXI_AWSIZE) - 1;
                    wr_wrap_base <= S_AXI_AWADDR & ~(((S_AXI_AWLEN + 1) << S_AXI_AWSIZE) - 1);

                    //ERROR CODE
                    wr_decerr            <= wr_addr_decerr;
                    wr_size_err_latched  <= wr_size_err;
                    wr_align_err_latched <= wr_align_err;
                    wr_burst_err_latched <= wr_burst_err;
                end

                if (S_AXI_WVALID && S_AXI_WREADY) begin
                    wdata_reg  <= S_AXI_WDATA;
                    wstrb_reg  <= S_AXI_WSTRB;
                    wlast_reg  <= S_AXI_WLAST;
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
                    wr_current_addr <= S_AXI_AWADDR;

                    aw_received <= 1'b1;

                    awlen_reg    <= S_AXI_AWLEN;
                    awsize_reg   <= S_AXI_AWSIZE;
                    awburst_reg  <= S_AXI_AWBURST;

                    wr_beat_count <= 8'd0;

                    wr_burst_size_bytes <= (S_AXI_AWLEN + 1) << S_AXI_AWSIZE;
                    wr_wrap_mask        <= ((S_AXI_AWLEN + 1) << S_AXI_AWSIZE) - 1;
                    wr_wrap_base        <= S_AXI_AWADDR & ~(((S_AXI_AWLEN + 1) << S_AXI_AWSIZE) - 1);

                    //ERROR CODE
                    wr_decerr            <= wr_addr_decerr;
                    wr_size_err_latched  <= wr_size_err;
                    wr_align_err_latched <= wr_align_err;
                    wr_burst_err_latched <= wr_burst_err;
                end

                if (!w_received && S_AXI_WVALID && S_AXI_WREADY) begin
                    wdata_reg   <= S_AXI_WDATA;
                    wstrb_reg   <= S_AXI_WSTRB;
                    wlast_reg   <= S_AXI_WLAST;
                    
                    w_received <= 1'b1;
                end

                if (aw_received && w_received) begin
                    wr_state <= WR_WRITE;
                end
            end

            WR_WRITE : begin
                bram_en_a     <= 1'b1;
                bram_we_a     <= wstrb_reg;
                bram_addr_a   <= wr_current_addr [MEM_ADDR_BITS + 1 : 2];
                bram_wrdata_a <= wdata_reg;

                S_AXI_AWREADY <= 1'b0;
                S_AXI_WREADY  <= 1'b0;

                             
                if (wr_beat_count == awlen_reg) begin
                    if (!wlast_reg) wr_wlast_err_latched <= 1'b1;
                    
                    S_AXI_BVALID <= 1'b1;
                    S_AXI_BRESP  <= 2'b00;
                   
                    wr_state     <= WR_RESP;
                end

                else begin
                    if (wlast_reg) wr_wlast_err_latched <= 1'b1
                    case (awburst_reg)
                         2'b00 : begin
                            wr_current_addr <= wr_current_addr;
                        end 

                        2'b01 : begin
                            wr_current_addr <= wr_current_addr + wr_bytes_per_beat;
                        end

                        2'b10 : begin
                            wr_current_addr <= wr_wrap_base | ((wr_current_addr + wr_bytes_per_beat) & wr_wrap_mask);
                        end
                        
                        default : begin
                            wr_current_addr <= wr_current_addr;
                         end
                    endcase

                    wr_beat_count <= wr_beat_count + 1'b1;
                    w_received    <= 1'b0;

                    wr_state      <= WR_DATA;
                end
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

                if (wr_decerr) 
                    S_AXI_BRESP <= 2'b11;
                else if (wr_size_err_latched || wr_align_err_latched || wr_burst_err_latched || wr_wlast_err_latched) 
                    S_AXI_BRESP <= 2'b10;
                else 
                    S_AXI_BRESP <= 2'b00;
            end

            default : begin
                wr_state <= WR_IDLE;
            end
            
        endcase
    end
end

//READ STATES
always @(posedge ACLK) begin
    if (!ARESETn) begin
        rd_state <= RD_IDLE;
        
        S_AXI_ARREADY <= 1'b0;
        S_AXI_RVALID  <= 1'b0;
        S_AXI_RRESP   <= 2'b00;
        S_AXI_RDATA   <= '0;

        S_AXI_RLAST   <= 1'b0;

        r_beat_count  <= 8'd0;
        arburst_reg   <= 8'd0;
        arlen_reg     <= 8'd0;
        arsize_reg    <= 8'd0;

        r_current_addr <= '0;
        r_wrap_base   <= '0;
        r_wrap_mask   <= '0;

        bram_en_b   <= 1'b0;
        bram_addr_b <= '0;
    end

    else begin
        bram_en_b <= 1'b0;

        case(rd_state)
            RD_IDLE : begin
                S_AXI_ARREADY <= 1'b1;
                S_AXI_RVALID  <= 1'b0;
                S_AXI_RLAST   <= 1'b0;

                if (S_AXI_ARVALID && S_AXI_ARREADY) begin
                    r_current_addr <= S_AXI_ARADDR - BASE_ADDR;
                    
                    arlen_reg    <= S_AXI_ARLEN;
                    arburst_reg  <= S_AXI_ARBURST;
                    arsize_reg   <= S_AXI_ARSIZE;
                    r_beat_count <= 8'd0;

                    r_wrap_mask <= ((S_AXI_ARLEN + 1) << S_AXI_ARSIZE) - 1;
                    r_wrap_base <= (S_AXI_ARADDR - BASE_ADDR) & ~(((S_AXI_ARLEN + 1) << S_AXI_ARSIZE) - 1);

                    //ERROR HANDLING
                    rd_decerr            <= rd_addr_decerr;
                    rd_size_err_latched  <= rd_size_err;
                    rd_align_err_latched <= rd_align_err;
                    rd_burst_err_latched <= rd_burst_err;

                    rd_state <= RD_READ;
                end
            end

            RD_READ : begin
                bram_addr_b <= r_current_addr [MEM_ADDR_BITS + 1 : 2];
                bram_en_b   <= 1'b1;

                rd_state <= RD_DATA;
            end

            RD_DATA : begin
                S_AXI_ARREADY <= 1'b0;

                S_AXI_RDATA  <= bram_rddata_b;
                S_AXI_RRESP  <= 2'b00;
                S_AXI_RVALID <= 1'b1;

                if (r_beat_count == arlen_reg) 
                    S_AXI_RLAST <= 1'b1;
                else 
                    S_AXI_RLAST <= 1'b0;

                if (rd_decerr)
                    S_AXI_RRESP <= 2'b11;
                else if (rd_size_err_latched || rd_align_err_latched || rd_burst_err_latched)
                    S_AXI_RRESP <= 2'b10;
                else
                    S_AXI_RRESP <= 2'b00;

                if (S_AXI_RVALID && S_AXI_RREADY) begin
                    if (r_beat_count == arlen_reg) begin
                        S_AXI_RVALID <= 1'b0;

                        rd_state     <= RD_IDLE;
                    end

                    else begin
                        r_beat_count <= r_beat_count + 1;

                        case (arburst_reg)
                            2'b00 : begin
                                r_current_addr <= r_current_addr;
                            end 
                            
                            2'b01 : begin
                                r_current_addr <= r_current_addr + r_bytes_per_beat;
                            end

                            2'b10 : begin
                                r_current_addr <= r_wrap_base | ((r_current_addr + r_bytes_per_beat) & r_wrap_mask);
                            end

                            default: begin
                                r_current_addr <= r_current_addr;
                            end
                        endcase

                        rd_state <= RD_READ;

                    end
                end
            end

            default : begin
                rd_state <= RD_IDLE;
            end
        endcase
    end
end
       
endmodule