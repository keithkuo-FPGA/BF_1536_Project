module spi_slave_v2 #(
           parameter integer CPOL         = 0,
           parameter integer CPHA         = 0,
           parameter integer DATA_LANES   = 1, // 1 = SPI, 4 = QSPI (input capture)
           parameter integer HEADER_BYTES = 2  // bytes consumed before write data
       )(
           input  wire        rst_n,
           input  wire        sclk_i,
           input  wire        cs_n_i,
           input  wire        mosi_i,
           input  wire [3:0]  dq_i,
           output wire        miso_o,

           output reg  [7:0]  data,
           output reg         got_packet,
           output reg         pat_rx_128_done,

           input  wire        cfg_clk,
           input  wire        cfg_tx_we,
           input  wire [7:0]  cfg_tx_addr,
           input  wire [7:0]  cfg_tx_wdata,
           input  wire        cfg_rx_re,
           input  wire [7:0]  cfg_rx_addr,
           output reg  [7:0]  cfg_rx_rdata
       );

// Memory
reg [7:0] mem_rx [0:255];  // Pattern receive buffer
reg [7:0] mem_tx [0:255];  // Status/control

// RX state
reg [7:0] rx_shift_reg;
reg [7:0] rx_bit_counter;
reg [7:0] rx_byte_counter;
reg       rx_cmd_addr_valid;
reg       pkt_is_write;
reg [7:0] cmd;
reg [7:0] addr;

// TX state
reg [7:0] tx_shift_reg;
reg [2:0] tx_bit_counter;
reg [7:0] tx_byte_counter;
reg       miso_drive;
reg [7:0] tx_next_byte;

// Pattern tracking
reg [7:0] pat_byte_index;

integer init_idx;

localparam integer LANES = (DATA_LANES == 4) ? 4 : 1;
localparam [7:0] LANES_PER_BEAT = (LANES == 4) ? 8'd4 : 8'd1;
localparam [7:0] BYTE_DONE_AT   = 8'd8 - LANES_PER_BEAT;
localparam integer SHIFT_SLICE_MSB = 7 - LANES;
localparam integer HAS_CMD_HEADER  = (HEADER_BYTES > 0);
localparam integer HAS_ADDR_HEADER = (HEADER_BYTES > 1);
localparam integer STORE_ALWAYS    = (HEADER_BYTES == 0);
localparam [7:0] HEADER_BYTES_U8   = HEADER_BYTES[7:0];

wire [LANES-1:0] beat_in;
generate
    if (LANES == 4)
    begin : gen_qspi_lane
        assign beat_in = dq_i;
    end
    else
    begin : gen_spi_lane
        assign beat_in = mosi_i;
    end
endgenerate

wire [7:0] next_rx_byte = {rx_shift_reg[SHIFT_SLICE_MSB:0], beat_in};
wire [7:0] addr_base    = HAS_ADDR_HEADER ? addr : 8'd0;
wire       do_store     = STORE_ALWAYS ? 1'b1 : pkt_is_write;
wire [7:0] data_index   = (rx_byte_counter >= HEADER_BYTES_U8) ?
                          (rx_byte_counter - HEADER_BYTES_U8) : 8'd0;

assign miso_o = miso_drive;

// Initialize
initial
begin
    for (init_idx = 0; init_idx < 256; init_idx = init_idx + 1)
    begin
        mem_rx[init_idx] = 8'h00;
        mem_tx[init_idx] = 8'h00;
    end
    mem_tx[8'hFF] = 8'h00;  // Error register
end

// Config interface
always @(posedge cfg_clk or negedge rst_n)
begin
    if (!rst_n)
    begin
        cfg_rx_rdata <= 8'h00;
    end
    else
    begin
        if (cfg_tx_we)
        begin
            mem_tx[cfg_tx_addr] <= cfg_tx_wdata;
        end
        if (cfg_rx_re)
        begin
            cfg_rx_rdata <= mem_rx[cfg_rx_addr];
        end
    end
end

// SPI RX
always @(posedge sclk_i or posedge cs_n_i or negedge rst_n)
begin
    if (!rst_n)
    begin
        rx_shift_reg      <= 8'd0;
        rx_bit_counter    <= 8'd0;
        rx_byte_counter   <= 8'd0;
        rx_cmd_addr_valid <= 1'b0;
        cmd               <= 8'd0;
        addr              <= 8'd0;
        data              <= 8'd0;
        got_packet        <= 1'b0;
        pkt_is_write      <= STORE_ALWAYS ? 1'b1 : 1'b0;
        pat_byte_index    <= 8'd0;
        pat_rx_128_done   <= 1'b0;
    end
    else if (cs_n_i)
    begin
        rx_shift_reg      <= 8'd0;
        rx_bit_counter    <= 8'd0;
        rx_byte_counter   <= 8'd0;
        rx_cmd_addr_valid <= 1'b0;
        pat_byte_index    <= 8'd0;
        pkt_is_write      <= STORE_ALWAYS ? 1'b1 : 1'b0;
    end
    else
    begin
        rx_shift_reg   <= {rx_shift_reg[SHIFT_SLICE_MSB:0], beat_in};
        rx_bit_counter <= rx_bit_counter + LANES_PER_BEAT;

        if (rx_bit_counter >= BYTE_DONE_AT)
        begin
            rx_bit_counter  <= 8'd0;
            rx_byte_counter <= rx_byte_counter + 8'd1;

            if (HAS_CMD_HEADER && rx_byte_counter == 8'd0)
            begin
                cmd          <= next_rx_byte;
                pkt_is_write <= ~next_rx_byte[3];
            end
            else if (HAS_ADDR_HEADER && rx_byte_counter == 8'd1)
            begin
                addr <= next_rx_byte;
                if (!pkt_is_write)
                    rx_cmd_addr_valid <= 1'b1;
            end
            else
            begin
                data       <= next_rx_byte;
                got_packet <= 1'b1;

                if (do_store)
                begin
                    mem_rx[addr_base + data_index] <= next_rx_byte;
                    pat_byte_index <= addr_base + data_index + 8'd1;

                    // 檢測 128 bytes 完成
                    if (pat_byte_index >= 8'd127)
                    begin
                        pat_rx_128_done <= 1'b1;
                    end
                end
            end
        end
    end
end

// SPI TX
always @(negedge sclk_i or posedge cs_n_i or negedge rst_n)
begin
    if (!rst_n)
    begin
        tx_shift_reg    <= 8'd0;
        tx_bit_counter  <= 3'd0;
        tx_byte_counter <= 8'd0;
        miso_drive      <= 1'b0;
        tx_next_byte    <= 8'd0;
    end
    else if (cs_n_i)
    begin
        tx_shift_reg    <= 8'd0;
        tx_bit_counter  <= 3'd0;
        tx_byte_counter <= 8'd0;
        miso_drive      <= 1'b0;
    end
    else if (rx_cmd_addr_valid)
    begin
        if (tx_bit_counter == 3'd7)
        begin
            tx_next_byte <= pkt_is_write ? 8'h00 : mem_tx[addr + tx_byte_counter + 8'd1];
        end

        if (tx_bit_counter == 3'd0)
        begin
            tx_shift_reg   <= tx_next_byte;
            miso_drive     <= tx_next_byte[7];
            tx_bit_counter <= 3'd1;
        end
        else if (tx_bit_counter < 3'd7)
        begin
            tx_shift_reg   <= {tx_shift_reg[6:0], 1'b0};
            miso_drive     <= tx_shift_reg[6];
            tx_bit_counter <= tx_bit_counter + 3'd1;
        end
        else
        begin
            miso_drive      <= tx_shift_reg[6];
            tx_bit_counter  <= 3'd0;
            tx_byte_counter <= tx_byte_counter + 8'd1;
        end
    end
    else
    begin
        miso_drive <= 1'b0;
    end
end

endmodule
