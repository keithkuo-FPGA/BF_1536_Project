`timescale 1ns/1ps
/*
 * QSPI Streaming Master
 *
 * Reads 32-bit words from a BRAM (with 2-cycle read latency)
 * and streams them out as a continuous QSPI (4-bit) bitstream.
 * Assumes TOTAL_BITS is a multiple of 32.
 */
module qspi_bram_streaming_master #(
           parameter integer TOTAL_BITS = 1024,
           parameter integer CPOL       = 0,
           parameter integer CPHA       = 0,
           parameter integer CLK_DIV    = 1,   // 1 = 2 system clocks per SPI bit
           parameter [1:0] QD_MODE    = 2'd2 // 2'd0 = Single, 2'd2 = Quad
       )(
           input  wire         clk,
           input  wire         rst_n,
           input  wire         start, // 1-cycle pulse to start transaction

           output reg          busy,
           output reg          done,

           // BRAM Interface (Port B)
           output reg          bram_rd_en,
           output reg  [7:0]   bram_rd_addr,
           input  wire [31:0]  bram_rd_data,

           // QSPI Interface (Output)
           output reg          sclk,
           output reg          cs_n,
           inout  wire         dq0,
           inout  wire         dq1,
           inout  wire         dq2,
           inout  wire         dq3
       );

// 1024 bits / 32-bits per word = 32 words
localparam BRAM_WORDS = TOTAL_BITS / 32;
localparam BRAM_LATENCY = 2; // 2-cycle read latency

localparam [2:0] S_IDLE     = 3'd0;
localparam [2:0] S_START_CS = 3'd1;
localparam [2:0] S_REQ_BRAM = 3'd2;
localparam [2:0] S_WAIT_BRAM= 3'd3;
localparam [2:0] S_RUN_BITS = 3'd4;
localparam [2:0] S_END_CS   = 3'd5;

reg [2:0] state;
reg [31:0] tx_word_buf;     // 32-bit buffer for SPI
reg [5:0]  bram_addr_cnt;   // Counts BRAM words (0 to 31)
reg [4:0]  bit_in_word_cnt; // Counts bits within a word (31 down to 0)
reg [1:0]  latency_cnt;     // Counts BRAM latency cycles
reg [15:0] sclk_div_cnt;    // For CLK_DIV
reg        spi_clk_phase;   // 0=leading edge, 1=trailing edge

// QSPI/SPI data registers
reg       sg_dout; // Single-bit dout
reg [3:0] qd_dout; // Quad-bit dout

// Wires for RX (unused in this TX-only master)
wire      sg_din = dq1;
wire [3:0] qd_din = {dq3, dq2, dq1, dq0};

// Tri-state buffer assignments for QSPI
assign dq0 = (QD_MODE == 2'd0) ? sg_dout :
       (QD_MODE == 2'd2) ? qd_dout[0] : 1'bz;
assign dq1 = (QD_MODE == 2'd2) ? qd_dout[1] : 1'bz;
assign dq2 = (QD_MODE == 2'd2) ? qd_dout[2] : 1'bz;
assign dq3 = (QD_MODE == 2'd2) ? qd_dout[3] : 1'bz;


// CPOL=0, CPHA=0: Data changes on falling edge, sampled on rising edge
// CPOL=0, CPHA=1: Data changes on rising edge, sampled on falling edge
wire do_shift_on_le = (CPHA == 1);
wire do_shift_on_te = (CPHA == 0);

// Calculate how many bits to decrement per cycle
localparam [2:0] BITS_PER_CYCLE = (QD_MODE == 2'd0) ? 1 : 4;

always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
        state           <= S_IDLE;
        busy            <= 1'b0;
        done            <= 1'b0;
        bram_rd_en      <= 1'b0;
        bram_rd_addr    <= 8'd0;
        sclk            <= CPOL;
        cs_n            <= 1'b1;
        sg_dout         <= 1'b0;
        qd_dout         <= 4'd0;
        tx_word_buf     <= 32'd0;
        bram_addr_cnt   <= 6'd0;
        bit_in_word_cnt <= 5'd31;
        latency_cnt     <= 2'd0;
        sclk_div_cnt    <= 16'd0;
        spi_clk_phase   <= 1'b0;
    end
    else begin
        // Defaults
        done       <= 1'b0;
        bram_rd_en <= 1'b0;

        case (state)
            S_IDLE: begin
                busy <= 1'b0;
                cs_n <= 1'b1;
                sclk <= CPOL;
                sg_dout <= 1'b0;
                qd_dout <= 4'd0;

                if (start) begin
                    busy            <= 1'b1;
                    bram_addr_cnt   <= 6'd0;
                    sclk_div_cnt    <= 16'd0;
                    spi_clk_phase   <= 1'b0;
                    state           <= S_START_CS;
                end
            end

            S_START_CS: begin
                cs_n  <= 1'b0;
                state <= S_REQ_BRAM;
            end

            S_REQ_BRAM: begin
                bram_rd_en    <= 1'b1;
                bram_rd_addr  <= {3'b0, bram_addr_cnt};
                bram_addr_cnt <= bram_addr_cnt + 6'd1;
                latency_cnt   <= 2'd0;
                state         <= S_WAIT_BRAM;
            end

            S_WAIT_BRAM: begin
                if (latency_cnt == BRAM_LATENCY - 1) begin
                    tx_word_buf     <= bram_rd_data;
                    bit_in_word_cnt <= 5'd31;

                    // Pre-load first nibble BEFORE first clock edge
                    qd_dout         <= bram_rd_data[31:28];
                    sg_dout         <= bram_rd_data[31];

                    state           <= S_RUN_BITS;
                end
                else begin
                    latency_cnt <= latency_cnt + 2'd1;
                end
            end

            S_RUN_BITS: begin
                if (sclk_div_cnt == CLK_DIV) begin
                    sclk_div_cnt  <= 16'd0;
                    sclk          <= ~sclk;
                    spi_clk_phase <= ~spi_clk_phase;

                    // For CPHA=0: Change data on falling edge (trailing edge when CPOL=0)
                    if (spi_clk_phase == 1'b1) begin // Trailing Edge (falling edge of SCLK)
                        if (do_shift_on_te) begin
                            // Decrement first
                            if (bit_in_word_cnt >= BITS_PER_CYCLE) begin
                                bit_in_word_cnt <= bit_in_word_cnt - BITS_PER_CYCLE;
                                // Then update data for next cycle
                                sg_dout <= tx_word_buf[bit_in_word_cnt - BITS_PER_CYCLE];
                                qd_dout <= tx_word_buf[(bit_in_word_cnt - BITS_PER_CYCLE) -: 4];
                            end
                            else begin
                                // Word complete
                                if (bram_addr_cnt == BRAM_WORDS) begin
                                    state <= S_END_CS;
                                end
                                else begin
                                    state <= S_REQ_BRAM;
                                end
                            end
                        end
                    end
                    else begin // Leading Edge (rising edge of SCLK)
                        if (do_shift_on_le) begin
                            // For CPHA=1: would change data on rising edge
                            if (bit_in_word_cnt >= BITS_PER_CYCLE) begin
                                bit_in_word_cnt <= bit_in_word_cnt - BITS_PER_CYCLE;
                                sg_dout <= tx_word_buf[bit_in_word_cnt - BITS_PER_CYCLE];
                                qd_dout <= tx_word_buf[(bit_in_word_cnt - BITS_PER_CYCLE) -: 4];
                            end
                            else begin
                                if (bram_addr_cnt == BRAM_WORDS) begin
                                    state <= S_END_CS;
                                end
                                else begin
                                    state <= S_REQ_BRAM;
                                end
                            end
                        end
                    end
                end
                else begin
                    sclk_div_cnt <= sclk_div_cnt + 16'd1;
                end
            end

            S_END_CS: begin
                cs_n    <= 1'b1;
                sclk    <= CPOL;
                sg_dout <= 1'b0;
                qd_dout <= 4'd0;
                done    <= 1'b1;
                state   <= S_IDLE;
            end

            default: begin
                state <= S_IDLE;
            end
        endcase
    end
end

endmodule
