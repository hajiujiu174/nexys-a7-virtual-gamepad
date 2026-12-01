`timescale 1ns / 1ps
// Standard 8N1 UART Receiver (default 115200 baud @ 100 MHz)
module uart_rx #(
    parameter integer CLKS_PER_BIT = 868
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       rxd,
    output reg  [7:0] rx_data,
    output reg        rx_valid
);
    localparam [1:0] ST_IDLE  = 2'd0,
                     ST_START = 2'd1,
                     ST_DATA  = 2'd2,
                     ST_STOP  = 2'd3;

    reg [1:0]  rx_sync;
    always @(posedge clk) begin
        if (rst) rx_sync <= 2'b11;
        else     rx_sync <= {rx_sync[0], rxd};
    end
    wire rx_s = rx_sync[1];

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shift_r;

    always @(posedge clk) begin
        if (rst) begin
            state    <= ST_IDLE;
            clk_cnt  <= 16'd0;
            bit_idx  <= 3'd0;
            shift_r  <= 8'd0;
            rx_data  <= 8'd0;
            rx_valid <= 1'b0;
        end else begin
            rx_valid <= 1'b0;
            case (state)
                ST_IDLE: begin
                    if (!rx_s) begin
                        clk_cnt <= 16'd0;
                        state   <= ST_START;
                    end
                end
                ST_START: begin
                    if (clk_cnt == (CLKS_PER_BIT / 2) - 1) begin
                        if (!rx_s) begin
                            clk_cnt <= 16'd0;
                            bit_idx <= 3'd0;
                            state   <= ST_DATA;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end else clk_cnt <= clk_cnt + 16'd1;
                end
                ST_DATA: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        shift_r <= {rx_s, shift_r[7:1]};
                        if (bit_idx == 3'd7) begin
                            state <= ST_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                        end
                    end else clk_cnt <= clk_cnt + 16'd1;
                end
                ST_STOP: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt  <= 16'd0;
                        if (rx_s) begin
                            rx_data  <= shift_r;
                            rx_valid <= 1'b1;
                        end
                        state <= ST_IDLE;
                    end else clk_cnt <= clk_cnt + 16'd1;
                end
                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
