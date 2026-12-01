`timescale 1ns / 1ps
// Gesture Recognition FSM: Hysteresis Tilt (+-8 deg enter, +-5 deg exit, 180 ms repeat)
// and Wrist-Flick Confirm (2 consecutive frames |gz| > 120 dps, 300 ms lockout + < 60 dps re-arm).
module gesture_fsm #(
    parameter integer REPEAT_MS  = 180,
    parameter integer LOCKOUT_MS = 300
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               ms_tick,        // 1 kHz millisecond pulse
    input  wire               sample_valid,   // 100 Hz filter update pulse
    input  wire               clear_edges,    // clear pending gesture state (e.g. on pause resume)
    input  wire signed [23:0] rel_roll_q12,   // S24/F12 degrees
    input  wire signed [15:0] gz_dps,         // deg/s
    output reg  signed [1:0]  tilt_dir,       // -1=left, 0=neutral, +1=right
    output reg                step_left,      // 1-cycle pulse
    output reg                step_right,     // 1-cycle pulse
    output reg                confirm_pulse,  // 1-cycle pulse
    output reg  [15:0]        event_id,       // increments once per confirm event
    output wire               is_neutral_calm // 1 when tilt neutral and |gz| < 60 dps
);
    localparam signed [23:0] TH_ENTER = 24'sd32768;  //  8.0 deg * 4096
    localparam signed [23:0] TH_EXIT  = 24'sd20480;  //  5.0 deg * 4096
    localparam [15:0]        GZ_TRIG  = 16'd120;     // 120 deg/s confirm threshold
    localparam [15:0]        GZ_REARM = 16'd60;      //  60 deg/s re-arm threshold

    wire [15:0] abs_gz = gz_dps[15] ? (-gz_dps) : gz_dps;
    assign is_neutral_calm = (tilt_dir == 2'sd0) && (abs_gz < GZ_REARM);

    reg [9:0] rep_ms_cnt;
    reg [9:0] lock_ms_cnt;
    reg       gz_prev_over;
    reg       confirm_locked;

    always @(posedge clk) begin
        if (rst) begin
            tilt_dir       <= 2'sd0;
            step_left      <= 1'b0;
            step_right     <= 1'b0;
            confirm_pulse  <= 1'b0;
            event_id       <= 16'd0;
            rep_ms_cnt     <= 10'd0;
            lock_ms_cnt    <= 10'd0;
            gz_prev_over   <= 1'b0;
            confirm_locked <= 1'b0;
        end else begin
            step_left     <= 1'b0;
            step_right    <= 1'b0;
            confirm_pulse <= 1'b0;

            if (clear_edges) begin
                gz_prev_over <= 1'b0;
                rep_ms_cnt   <= 10'd0;
            end else begin
                // Millisecond timers
                if (ms_tick) begin
                    if (lock_ms_cnt > 10'd0)
                        lock_ms_cnt <= lock_ms_cnt - 10'd1;

                    if (tilt_dir != 2'sd0) begin
                        if (rep_ms_cnt >= REPEAT_MS - 1) begin
                            rep_ms_cnt <= 10'd0;
                            if (tilt_dir == 2'sd1)  step_right <= 1'b1;
                            if (tilt_dir == -2'sd1) step_left  <= 1'b1;
                        end else begin
                            rep_ms_cnt <= rep_ms_cnt + 10'd1;
                        end
                    end else begin
                        rep_ms_cnt <= 10'd0;
                    end
                end

                // 100 Hz gesture update
                if (sample_valid) begin
                    // 1. Tilt hysteresis FSM
                    case (tilt_dir)
                        2'sd0: begin
                            if (rel_roll_q12 >= TH_ENTER) begin
                                tilt_dir   <= 2'sd1;
                                step_right <= 1'b1;
                                rep_ms_cnt <= 10'd0;
                            end else if (rel_roll_q12 <= -TH_ENTER) begin
                                tilt_dir   <= -2'sd1;
                                step_left  <= 1'b1;
                                rep_ms_cnt <= 10'd0;
                            end
                        end
                        2'sd1: begin
                            if (rel_roll_q12 <= TH_EXIT) begin
                                tilt_dir   <= 2'sd0;
                                rep_ms_cnt <= 10'd0;
                            end
                        end
                        -2'sd1: begin
                            if (rel_roll_q12 >= -TH_EXIT) begin
                                tilt_dir   <= 2'sd0;
                                rep_ms_cnt <= 10'd0;
                            end
                        end
                        default: tilt_dir <= 2'sd0;
                    endcase

                    // 2. Wrist-flick confirm detector
                    if (confirm_locked) begin
                        gz_prev_over <= 1'b0;
                        // Unlock only after lockout timer expired AND rate drops below 60 deg/s
                        if ((lock_ms_cnt == 10'd0) && (abs_gz < GZ_REARM)) begin
                            confirm_locked <= 1'b0;
                        end
                    end else begin
                        if (abs_gz > GZ_TRIG) begin
                            if (gz_prev_over) begin
                                // Second consecutive frame > 120 deg/s -> emit confirm!
                                confirm_pulse  <= 1'b1;
                                event_id       <= event_id + 16'd1;
                                confirm_locked <= 1'b1;
                                lock_ms_cnt    <= LOCKOUT_MS[9:0];
                                gz_prev_over   <= 1'b0;
                            end else begin
                                gz_prev_over <= 1'b1;
                            end
                        end else begin
                            gz_prev_over <= 1'b0;
                        end
                    end
                end
            end
        end
    end
endmodule
