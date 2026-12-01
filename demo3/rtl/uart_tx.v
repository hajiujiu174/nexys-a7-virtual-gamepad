`timescale 1ns / 1ps
// Standard 8N1 UART Transmitter (default 115200 baud @ 100 MHz)
module uart_tx #(
    parameter integer CLKS_PER_BIT = 868
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       tx_start,
    input  wire [7:0] tx_data,
    output reg        tx_busy,
    output reg        txd
);
    localparam [1:0] ST_IDLE  = 2'd0,
                     ST_START = 2'd1,
                     ST_DATA  = 2'd2,
                     ST_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shift_r;

    always @(posedge clk) begin
        if (rst) begin
            state   <= ST_IDLE;
            clk_cnt <= 16'd0;
            bit_idx <= 3'd0;
            shift_r <= 8'd0;
            tx_busy <= 1'b0;
            txd     <= 1'b1;
        end else begin
            case (state)
                ST_IDLE: begin
                    txd <= 1'b1;
                    if (tx_start) begin
                        tx_busy <= 1'b1;
                        shift_r <= tx_data;
                        clk_cnt <= 16'd0;
                        txd     <= 1'b0;
                        state   <= ST_START;
                    end else begin
                        tx_busy <= 1'b0;
                    end
                end
                ST_START: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        bit_idx <= 3'd0;
                        txd     <= shift_r[0];
                        state   <= ST_DATA;
                    end else clk_cnt <= clk_cnt + 16'd1;
                end
                ST_DATA: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        if (bit_idx == 3'd7) begin
                            txd   <= 1'b1;
                            state <= ST_STOP;
                        end else begin
                            bit_idx <= bit_idx + 3'd1;
                            shift_r <= {1'b0, shift_r[7:1]};
                            txd     <= shift_r[1];
                        end
                    end else clk_cnt <= clk_cnt + 16'd1;
                end
                ST_STOP: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        tx_busy <= 1'b0;
                        state   <= ST_IDLE;
                    end else clk_cnt <= clk_cnt + 16'd1;
                end
                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
