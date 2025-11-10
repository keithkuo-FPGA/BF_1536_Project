`timescale 1 ps / 1 ps

`define SIM

module system_top #
       (
           parameter integer SPI_MAX_BITS = 1024
       )(
           input    wire               sys_rst_n,
           input    wire               sclk,
           input    wire               cs_n,
           input    wire               mosi,
           output   wire               miso,
           output   wire               eep_sclk,
           output   wire               eep_cs_n,
           inout    wire               eep_dq0, // Note: These are not driven by the new master
           inout    wire               eep_dq1, // Note: These are not driven by the new master
           inout    wire               eep_dq2, // Note: These are not driven by the new master
           inout    wire               eep_dq3, // Note: These are not driven by the new master
           output   wire [1:0]         gpio_LED
       );

localparam FRAME_SEL_WIDTH = 1;

localparam ST_IDLE         = 3'd0;
localparam ST_LOAD_BRAM    = 3'd1;
localparam ST_START_SPI    = 3'd2; // Replaced BRAM_SETTLE and SPI_COLLECT
localparam ST_SPI_WAIT     = 3'd5;
localparam ST_ERROR        = 3'd6;

localparam ERR_NONE            = 8'h00;
localparam ERR_SPI_MASTER_TO   = 8'h02; // Removed unused error codes
localparam ERR_BRAM_MISMATCH   = 8'h03; // Note: This error cannot be detected this way anymore

localparam [15:0] TIMEOUT_SPI_MASTER  = 16'd50000;

wire Osc_Clk;
wire x2osc_clk;

wire [7:0] spi_data;
wire       spi_got;
reg        cfg_tx_we;
reg  [7:0] cfg_tx_addr;
reg  [7:0] cfg_tx_wdata;
reg        cfg_rx_re;
reg  [7:0] cfg_rx_addr;
wire [7:0] cfg_rx_rdata;

reg        bram_we_a;
reg  [7:0] bram_addr_a;
reg  [31:0] bram_wdata_a;
wire       bram_rd_en_b;     // Now driven by new master
wire [7:0] bram_rd_addr_b;   // Now driven by new master
wire [31:0] bram_rd_data_b;

// --- Removed spi_reader signals ---
// --- Removed spi_mst_tx_buffer ---

reg        spi_mst_start;
wire       spi_mst_busy;
wire       spi_mst_done;
wire       spi_mst_sclk;
wire       spi_mst_cs_n;
wire       spi_mst_mosi;
// --- MISO/SDO/PDI/SDI signals are not used in this TX-only design ---

reg  [2:0] state;
reg  [7:0] load_byte_idx;
reg  [1:0] load_wait_cnt;
reg  [7:0] byte_buf[0:2];

wire       pat_rx_128_done;
reg        pat_done_d1, pat_done_d2;
wire       pat_done_rise;
reg        pat_pending;

reg  [15:0] spi_timeout_cnt;
reg  [7:0]  spi_error_code;

reg  [24:0] led_tick_cnt;
reg  [1:0]  led_state;

reg spi_mst_done_d1, spi_mst_done_d2;
wire spi_mst_done_rise;

assign gpio_LED = led_state;
assign pat_done_rise = (~pat_done_d2) & pat_done_d1;
assign spi_mst_done_rise = (~spi_mst_done_d2) & spi_mst_done_d1;

// --- BRAM Port B is now fully controlled by the new streaming master ---
// assign bram_rd_en_b   = spi_reader_bram_rd_en; // Removed
// assign bram_rd_addr_b = spi_reader_bram_rd_addr; // Removed

assign eep_sclk = spi_mst_sclk;
assign eep_cs_n = spi_mst_cs_n;

always @(posedge x2osc_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        pat_done_d1     <= 1'b0;
        pat_done_d2     <= 1'b0;
        pat_pending     <= 1'b0;
        spi_mst_done_d1 <= 1'b0;
        spi_mst_done_d2 <= 1'b0;
    end
    else begin
        pat_done_d1     <= pat_rx_128_done;
        pat_done_d2     <= pat_done_d1;
        spi_mst_done_d1 <= spi_mst_done;
        spi_mst_done_d2 <= spi_mst_done_d1;

        if (pat_done_rise)
            pat_pending <= 1'b1;
        else if (state == ST_LOAD_BRAM)
            pat_pending <= 1'b0;
    end
end

always @(posedge x2osc_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        led_tick_cnt <= 25'd0;
        led_state    <= 2'b00;
    end
    else begin
        led_tick_cnt <= led_tick_cnt + 25'd1;

        if (led_tick_cnt[24]) begin
            case (state)
                ST_IDLE:
                    led_state <= 2'b01;
                ST_SPI_WAIT: // Changed from EXECUTE
                    led_state <= 2'b10;
                ST_ERROR:
                    led_state <= 2'b11;
                default:
                    led_state <= 2'b00;
            endcase
        end
    end
end

// --- Removed the large 1024-bit buffer 'always' block ---

integer i;
always @(posedge x2osc_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        state          <= ST_IDLE;
        load_byte_idx  <= 8'd0;
        load_wait_cnt  <= 2'd0;
        for (i = 0; i < 3; i = i + 1)
            byte_buf[i]  <= 8'd0;
        cfg_tx_we      <= 1'b0;
        cfg_tx_addr    <= 8'd0;
        cfg_tx_wdata   <= 8'd0;
        cfg_rx_re      <= 1'b0;
        cfg_rx_addr    <= 8'd0;
        bram_we_a      <= 1'b0;
        bram_addr_a    <= 8'd0;
        bram_wdata_a   <= 32'd0;
        spi_mst_start  <= 1'b0;
        spi_timeout_cnt<= 16'd0;
        spi_error_code <= ERR_NONE;
    end
    else begin
        cfg_tx_we      <= 1'b0;
        cfg_rx_re      <= 1'b0;
        bram_we_a      <= 1'b0;
        spi_mst_start  <= 1'b0; // Default to 0, pulse in states

        case (state)
            ST_IDLE: begin
                load_byte_idx  <= 8'd0;
                load_wait_cnt  <= 2'd0;
                spi_error_code <= ERR_NONE;

                if (pat_pending) begin
                    state <= ST_LOAD_BRAM;
                end
            end

            ST_LOAD_BRAM: begin
                if (load_byte_idx < 8'd128) begin
                    case (load_wait_cnt)
                        2'd0: begin
                            cfg_rx_addr   <= load_byte_idx;
                            cfg_rx_re     <= 1'b1;
                            load_wait_cnt <= 2'd1;
                        end

                        2'd1: begin
                            load_wait_cnt <= 2'd2;
                        end

                        2'd2: begin
                            load_wait_cnt <= 2'd0;

                            case (load_byte_idx[1:0])
                                2'd0:
                                    byte_buf[0] <= cfg_rx_rdata;
                                2'd1:
                                    byte_buf[1] <= cfg_rx_rdata;
                                2'd2:
                                    byte_buf[2] <= cfg_rx_rdata;
                                2'd3: begin
                                    bram_addr_a  <= load_byte_idx[7:2];
                                    bram_wdata_a <= {byte_buf[0], byte_buf[1], byte_buf[2], cfg_rx_rdata};
                                    bram_we_a    <= 1'b1;
                                end
                            endcase

                            load_byte_idx <= load_byte_idx + 8'd1;

                            if (load_byte_idx == 8'd127) begin
                                state <= ST_START_SPI; // Go directly to start SPI
                            end
                        end
                    endcase
                end
            end

            // --- ST_BRAM_SETTLE and ST_SPI_COLLECT are removed ---

            ST_START_SPI: begin
                bram_we_a       <= 1'b0;
                spi_mst_start   <= 1'b1; // Pulse start to the new master
                spi_timeout_cnt <= 16'd0;
                state           <= ST_SPI_WAIT;
            end

            ST_SPI_WAIT: begin
                // spi_mst_start is already 0 (from default)

                if (spi_mst_done_rise) begin
                    cfg_tx_addr  <= 8'hFF;
                    cfg_tx_wdata <= ERR_NONE;
                    cfg_tx_we    <= 1'b1;
                    state        <= ST_IDLE;
                end
                else if (spi_mst_busy) begin // Only count timeout if busy
                    if (spi_timeout_cnt < TIMEOUT_SPI_MASTER) begin
                        spi_timeout_cnt <= spi_timeout_cnt + 16'd1;
                    end
                    else begin
                        spi_error_code <= ERR_SPI_MASTER_TO;
                        state          <= ST_ERROR;
                    end
                end
            end

            ST_ERROR: begin
                cfg_tx_addr  <= 8'hFF;
                cfg_tx_wdata <= spi_error_code;
                cfg_tx_we    <= 1'b1;
                state        <= ST_IDLE;
            end

            default:
                state <= ST_IDLE;
        endcase
    end
end

pll pll_u0 (
        .CLKI  (Osc_Clk),
        .CLKOP (x2osc_clk)
    );

OSCH #(.NOM_FREQ("133.00"))
     OSCH_u0 (
         .STDBY (1'b0),
         .OSC   (Osc_Clk),
         .SEDSTDBY ()
     );

dp_bram_256x32 u_bram (
                   .clk     (x2osc_clk),
                   .rst_n   (sys_rst_n),
                   .we_a    (bram_we_a),
                   .addr_a  (bram_addr_a),
                   .wdata_a (bram_wdata_a),
                   .rd_en_b (bram_rd_en_b),   // Driven by new master
                   .addr_b  (bram_rd_addr_b), // Driven by new master
                   .rdata_b (bram_rd_data_b)
               );

spi_slave_minimal u_spi_slave (
                      .rst_n          (sys_rst_n),
                      .sclk_i         (sclk),
                      .cs_n_i         (cs_n),
                      .mosi_i         (mosi),
                      .miso_o         (miso),
                      .data           (spi_data),
                      .got_packet     (spi_got),
                      .pat_rx_128_done(pat_rx_128_done),
                      .cfg_clk        (x2osc_clk),
                      .cfg_tx_we      (cfg_tx_we),
                      .cfg_tx_addr    (cfg_tx_addr),
                      .cfg_tx_wdata   (cfg_tx_wdata),
                      .cfg_rx_re      (cfg_rx_re),
                      .cfg_rx_addr    (cfg_rx_addr),
                      .cfg_rx_rdata   (cfg_rx_rdata)
                  );

// --- u_spi_reader and u_spi_master are REMOVED ---

// Instantiate the new streaming SPI master
// spi_bram_streaming_master #(
//                               .TOTAL_BITS(SPI_MAX_BITS), // Pass parameter
//                               .CPOL(1'b0),
//                               .CPHA(1'b0),
//                               .CLK_DIV(1)                // 2 system clocks per SPI bit
//                           ) u_spi_streaming_master (
//                               .clk          (x2osc_clk),
//                               .rst_n        (sys_rst_n),
//                               .start        (spi_mst_start),
//                               .busy         (spi_mst_busy),
//                               .done         (spi_mst_done),

//                               // BRAM Interface (Port B)
//                               .bram_rd_en   (bram_rd_en_b),
//                               .bram_rd_addr (bram_rd_addr_b),
//                               .bram_rd_data (bram_rd_data_b),

//                               // SPI Interface (Output)
//                               .sclk         (spi_mst_sclk),
//                               .cs_n         (spi_mst_cs_n),
//                               .mosi         (spi_mst_mosi)
//                               // .miso is an input to a master, not used here
//                           );

qspi_bram_streaming_master #(
                               .TOTAL_BITS(SPI_MAX_BITS), // Pass parameter
                               .CPOL(1'b0),
                               .CPHA(1'b0),
                               .CLK_DIV(1),               // 2 system clocks per SPI bit
                               .QD_MODE(2'd2)             // Force Quad-SPI mode for this transfer
                           ) u_qspi_streaming_master (
                               .clk          (x2osc_clk),
                               .rst_n        (sys_rst_n),
                               .start        (spi_mst_start),
                               .busy         (spi_mst_busy),
                               .done         (spi_mst_done),

                               // BRAM Interface (Port B) [cite: 172]
                               .bram_rd_en   (bram_rd_en_b),
                               .bram_rd_addr (bram_rd_addr_b),
                               .bram_rd_data (bram_rd_data_b),

                               // QSPI Interface (Output)
                               .sclk         (eep_sclk),
                               .cs_n         (eep_cs_n),
                               .dq0          (eep_dq0),
                               .dq1          (eep_dq1),
                               .dq2          (eep_dq2),
                               .dq3          (eep_dq3)
                           );

endmodule
