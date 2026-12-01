`timescale 1ns / 1ps
// 128-frame Dual-Axis Neutral Calibration Module (On-board ADXL362 Roll + Pitch)
// Does NOT depend on external gyro; averages 128 stationary 100 Hz frames (~1.28 s).
module neutral_cal #(
    parameter integer NUM_FRAMES   = 128,
    parameter integer SHIFT_BITS   = 7,
    parameter [24:0] ANG_WINDOW = 25'd20480             // 5.0 deg from the first sample
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               start_cal,      // 1-cycle pulse to begin calibration
    input  wire               sample_valid,   // 100 Hz accel-angle sample pulse
    input  wire               sensor_ok,      // on-board ADXL362 active
    input  wire signed [23:0] roll_a_q12,     // accelerometer roll angle (S24/F12)
    input  wire signed [23:0] pitch_a_q12,    // accelerometer pitch angle (S24/F12)
    output reg  signed [23:0] roll_zero_q12,
    output reg  signed [23:0] pitch_zero_q12,
    output reg                cal_busy,
    output reg                cal_ready,
    output reg  [7:0]         cal_progress    // 0..255
);
    reg signed [35:0] sum_roll, sum_pitch;
    reg signed [23:0] ref_roll, ref_pitch;
    reg [7:0]         cnt;

    wire signed [24:0] droll  = roll_a_q12  - ref_roll;
    wire signed [24:0] dpitch = pitch_a_q12 - ref_pitch;

    wire [24:0] abs_dr  = droll[24]  ? -droll  : droll;
    wire [24:0] abs_dp  = dpitch[24] ? -dpitch : dpitch;

    wire moved = cnt != 8'd0 && ((abs_dr > ANG_WINDOW) || (abs_dp > ANG_WINDOW));

    always @(posedge clk) begin
        if (rst) begin
            roll_zero_q12  <= 24'sd0;
            pitch_zero_q12 <= 24'sd0;
            cal_busy       <= 1'b0;
            cal_ready      <= 1'b0;
            cal_progress   <= 8'd0;
            sum_roll       <= 36'sd0;
            sum_pitch      <= 36'sd0;
            ref_roll       <= 24'sd0;
            ref_pitch      <= 24'sd0;
            cnt            <= 8'd0;
        end else begin
            if (start_cal) begin
                cal_busy     <= 1'b1;
                cal_ready    <= 1'b0;
                cal_progress <= 8'd0;
                sum_roll     <= 36'sd0;
                sum_pitch    <= 36'sd0;
                cnt          <= 8'd0;
            end else if (cal_busy && sample_valid) begin
                if (!sensor_ok || moved) begin
                    sum_roll     <= 36'sd0;
                    sum_pitch    <= 36'sd0;
                    cnt          <= 8'd0;
                    cal_progress <= 8'd0;
                end else begin
                    if (cnt == 8'd0) begin
                        ref_roll  <= roll_a_q12;
                        ref_pitch <= pitch_a_q12;
                    end

                    if (cnt == NUM_FRAMES - 1) begin
                        roll_zero_q12  <= (sum_roll + roll_a_q12) >>> SHIFT_BITS;
                        pitch_zero_q12 <= (sum_pitch + pitch_a_q12) >>> SHIFT_BITS;
                        cal_busy       <= 1'b0;
                        cal_ready      <= 1'b1;
                        cal_progress   <= 8'd255;
                    end else begin
                        sum_roll     <= sum_roll + roll_a_q12;
                        sum_pitch    <= sum_pitch + pitch_a_q12;
                        cnt          <= cnt + 8'd1;
                        cal_progress <= {cnt[6:0], 1'b0}; // 0..254
                    end
                end
            end
        end
    end
endmodule
