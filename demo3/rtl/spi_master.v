`timescale 1ns / 1ps
// Generic SPI Master supporting Mode 0 (CPOL=0, CPHA=0) and Mode 3 (CPOL=1, CPHA=1).
// Holds CS_N low across multi-byte bursts while `hold_cs` is asserted when `start` fires.
module spi_master #(
    parameter integer CLK_DIV = 50  // half-period in sys_clk ticks: 100MHz/(2*50) = 1MHz
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       mode3,      // 0: Mode 0 (CPOL=0, CPHA=0), 1: Mode 3 (CPOL=1, CPHA=1)
    input  wire       start,      // pulse to shift one byte
    input  wire       hold_cs,    // 1: keep CS low after byte; 0: deassert CS after byte
    input  wire [7:0] tx_data,
    output reg  [7:0] rx_data,
    output reg        busy,
    output reg        done,       // 1-cycle pulse when byte completes
    output reg        cs_n,
    output reg        sclk,
    output reg        mosi,
    input  wire       miso
);
    localparam [2:0] ST_IDLE   = 3'd0,
                     ST_SETUP  = 3'd1,
                     ST_PHASE1 = 3'd2,
                     ST_PHASE2 = 3'd3,
                     ST_END_CS = 3'd4;

    reg [2:0]  state;
    reg [7:0]  clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  tx_shift;
    reg [7:0]  rx_shift;
    reg        hold_cs_r;
    reg        mode3_r;

    always @(posedge clk) begin
        if (rst) begin
            state     <= ST_IDLE;
            clk_cnt   <= 8'd0;
            bit_idx   <= 3'd7;
            tx_shift  <= 8'd0;
            rx_shift  <= 8'd0;
            rx_data   <= 8'd0;
            busy      <= 1'b0;
            done      <= 1'b0;
            cs_n      <= 1'b1;
            sclk      <= 1'b0;
            mosi      <= 1'b0;
            hold_cs_r <= 1'b0;
            mode3_r   <= 1'b0;
        end else begin
            done <= 1'b0;
            case (state)
                ST_IDLE: begin
                    sclk <= mode3;
                    if (start) begin
                        busy      <= 1'b1;
                        tx_shift  <= tx_data;
                        rx_shift  <= 8'd0;
                        bit_idx   <= 3'd7;
                        hold_cs_r <= hold_cs;
                        mode3_r   <= mode3;
                        cs_n      <= 1'b0;
                        sclk      <= mode3;
                        mosi      <= tx_data[7];
                        clk_cnt   <= 8'd0;
                        state     <= ST_SETUP;
                    end else begin
                        busy <= 1'b0;
                    end
                end

                // Half-period setup before first active clock edge
                ST_SETUP: begin
                    if (clk_cnt == CLK_DIV - 1) begin
                        clk_cnt <= 8'd0;
                        if (mode3_r) begin
                            // Mode 3: first edge is falling (1->0), drive MOSI
                            sclk  <= 1'b0;
                            mosi  <= tx_shift[7];
                            state <= ST_PHASE1;
                        end else begin
                            // Mode 0: first edge is rising (0->1), sample MISO
                            sclk     <= 1'b1;
                            rx_shift <= {rx_shift[6:0], miso};
                            state    <= ST_PHASE1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 8'd1;
                    end
                end

                // First half of bit period
                ST_PHASE1: begin
                    if (clk_cnt == CLK_DIV - 1) begin
                        clk_cnt <= 8'd0;
                        if (mode3_r) begin
                            // Mode 3: second edge is rising (0->1), sample MISO
                            sclk     <= 1'b1;
                            rx_shift <= {rx_shift[6:0], miso};
                            state    <= ST_PHASE2;
                        end else begin
                            // Mode 0: second edge is falling (1->0), advance MOSI
                            sclk <= 1'b0;
                            if (bit_idx == 3'd0) begin
                                state <= ST_END_CS;
                            end else begin
                                bit_idx  <= bit_idx - 3'd1;
                                tx_shift <= {tx_shift[6:0], 1'b0};
                                mosi     <= tx_shift[6];
                                state    <= ST_PHASE2;
                            end
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 8'd1;
                    end
                end

                // Second half of bit period
                ST_PHASE2: begin
                    if (clk_cnt == CLK_DIV - 1) begin
                        clk_cnt <= 8'd0;
                        if (mode3_r) begin
                            if (bit_idx == 3'd0) begin
                                state <= ST_END_CS;
                            end else begin
                                bit_idx  <= bit_idx - 3'd1;
                                tx_shift <= {tx_shift[6:0], 1'b0};
                                mosi     <= tx_shift[6];
                                sclk     <= 1'b0;
                                state    <= ST_PHASE1;
                            end
                        end else begin
                            // Mode 0: next rising edge, sample MISO
                            sclk     <= 1'b1;
                            rx_shift <= {rx_shift[6:0], miso};
                            state    <= ST_PHASE1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 8'd1;
                    end
                end

                // Finish byte, optionally release CS_N
                ST_END_CS: begin
                    if (clk_cnt == CLK_DIV - 1) begin
                        clk_cnt <= 8'd0;
                        rx_data <= rx_shift;
                        done    <= 1'b1;
                        busy    <= 1'b0;
                        if (!hold_cs_r) begin
                            cs_n <= 1'b1;
                        end
                        state <= ST_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 8'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
