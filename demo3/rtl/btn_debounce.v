`timescale 1ns / 1ps
// Button Synchronizer + 20 ms Debouncer + Single-Cycle Rising-Edge Pulse
module btn_debounce #(
    parameter integer DEBOUNCE_TICKS = 2_000_000  // 20 ms @ 100 MHz
) (
    input  wire clk,
    input  wire rst,
    input  wire btn_in,
    output reg  btn_level,
    output reg  btn_pulse
);
    reg [1:0]  sync_r;
    reg [21:0] cnt;
    reg        prev_level;

    always @(posedge clk) begin
        if (rst) begin
            sync_r     <= 2'b00;
            cnt        <= 22'd0;
            btn_level  <= 1'b0;
            prev_level <= 1'b0;
            btn_pulse  <= 1'b0;
        end else begin
            sync_r <= {sync_r[0], btn_in};
            if (sync_r[1] != btn_level) begin
                if (cnt >= DEBOUNCE_TICKS - 1) begin
                    btn_level <= sync_r[1];
                    cnt       <= 22'd0;
                end else begin
                    cnt <= cnt + 22'd1;
                end
            end else begin
                cnt <= 22'd0;
            end
            prev_level <= btn_level;
            btn_pulse  <= btn_level && !prev_level;
        end
    end
endmodule
