`timescale 1ns / 1ps
// 30-Second Chase-Light Game Core (Sections 1, 4, 7.1, 8.1)
// States: 0=IDLE, 1=PLAYING, 2=PAUSED, 3=FINISHED
module game_core #(
    parameter integer ROUND_MS = 30000
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        ms_tick,          // 1 kHz pulse
    input  wire        btn_start,        // BTNC pulse: start / restart round
    input  wire        btn_pause,        // BTNL pulse: toggle pause (in IMU mode)
    input  wire        debug_mode,       // SW[0]: 1 = allow playing without cal/sensors via buttons
    input  wire        cal_ready,
    input  wire        sensor_valid,
    input  wire        is_neutral_calm,  // required to resume from pause in IMU mode
    input  wire        step_left,        // 1-cycle move left pulse (cursor - 1)
    input  wire        step_right,       // 1-cycle move right pulse (cursor + 1)
    input  wire        confirm_in,       // 1-cycle confirm pulse
    output reg  [1:0]  game_state,       // 0=IDLE, 1=PLAYING, 2=PAUSED, 3=FINISHED
    output reg  [3:0]  cursor_pos,       // 0..15 (starts at 8)
    output reg  [3:0]  target_pos,       // 0..15 (starts at 11)
    output reg  [7:0]  score,            // U8
    output reg  [15:0] rem_ms,           // 30000..0 ms
    output reg  [15:0] elapsed_ms,       // 0..30000 ms
    output wire [7:0]  rem_sec,          // ceiling/floor remaining seconds 0..30
    output reg         hit_pulse,        // 1-cycle pulse on valid hit
    output reg         miss_pulse,       // 1-cycle pulse on confirm miss
    output reg         clear_gesture     // 1-cycle pulse when resuming from pause
);
    localparam [1:0] ST_IDLE     = 2'd0,
                     ST_PLAYING  = 2'd1,
                     ST_PAUSED   = 2'd2,
                     ST_FINISHED = 2'd3;

    // Fixed non-repeating adjacent target table (Section 7.1 & 8.1: first target = 11)
    reg [3:0] lvl_idx;
    function [3:0] target_lut;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:  target_lut = 4'd11;
                4'd1:  target_lut = 4'd3;
                4'd2:  target_lut = 4'd14;
                4'd3:  target_lut = 4'd6;
                4'd4:  target_lut = 4'd1;
                4'd5:  target_lut = 4'd12;
                4'd6:  target_lut = 4'd5;
                4'd7:  target_lut = 4'd15;
                4'd8:  target_lut = 4'd2;
                4'd9:  target_lut = 4'd9;
                4'd10: target_lut = 4'd0;
                4'd11: target_lut = 4'd13;
                4'd12: target_lut = 4'd4;
                4'd13: target_lut = 4'd10;
                4'd14: target_lut = 4'd7;
                4'd15: target_lut = 4'd14;
                default: target_lut = 4'd11;
            endcase
        end
    endfunction

    // Remaining whole seconds (0..30): floor(rem_ms / 1000) matches Scheme 3 example (1000ms -> 29s)
    // Wait: at 30000ms -> 30, at 29000ms -> 29, at 0ms -> 0!
    reg [7:0] sec_cnt;
    reg [9:0] ms_in_sec;
    assign rem_sec = sec_cnt;

    wire ready_to_play = debug_mode || (cal_ready && sensor_valid);

    always @(posedge clk) begin
        if (rst) begin
            game_state    <= ST_IDLE;
            cursor_pos    <= 4'd8;
            lvl_idx       <= 4'd0;
            target_pos    <= 4'd11;
            score         <= 8'd0;
            rem_ms        <= ROUND_MS[15:0];
            elapsed_ms    <= 16'd0;
            sec_cnt       <= 8'd30;
            ms_in_sec     <= 10'd0;
            hit_pulse     <= 1'b0;
            miss_pulse    <= 1'b0;
            clear_gesture <= 1'b0;
        end else begin
            hit_pulse     <= 1'b0;
            miss_pulse    <= 1'b0;
            clear_gesture <= 1'b0;

            case (game_state)
                ST_IDLE: begin
                    cursor_pos <= 4'd8;
                    lvl_idx    <= 4'd0;
                    target_pos <= 4'd11;
                    score      <= 8'd0;
                    rem_ms     <= ROUND_MS[15:0];
                    elapsed_ms <= 16'd0;
                    sec_cnt    <= 8'd30;
                    ms_in_sec  <= 10'd0;
                    if (btn_start && ready_to_play) begin
                        game_state    <= ST_PLAYING;
                        clear_gesture <= 1'b1;
                    end
                end

                ST_PLAYING: begin
                    // Restart shortcut
                    if (btn_start && ready_to_play) begin
                        cursor_pos    <= 4'd8;
                        lvl_idx       <= 4'd0;
                        target_pos    <= 4'd11;
                        score         <= 8'd0;
                        rem_ms        <= ROUND_MS[15:0];
                        elapsed_ms    <= 16'd0;
                        sec_cnt       <= 8'd30;
                        ms_in_sec     <= 10'd0;
                        clear_gesture <= 1'b1;
                    end else if (btn_pause || (!debug_mode && !sensor_valid)) begin
                        game_state <= ST_PAUSED;
                    end else begin
                        // Rule priority (Section 7.1): time reaching 0 beats same-tick confirm
                        if (ms_tick && (rem_ms <= 16'd1)) begin
                            rem_ms     <= 16'd0;
                            elapsed_ms <= ROUND_MS[15:0];
                            sec_cnt    <= 8'd0;
                            ms_in_sec  <= 10'd0;
                            game_state <= ST_FINISHED;
                        end else begin
                            // Update millisecond countdown
                            if (ms_tick) begin
                                rem_ms     <= rem_ms - 16'd1;
                                elapsed_ms <= elapsed_ms + 16'd1;
                                if (ms_in_sec == 10'd0) begin
                                    ms_in_sec <= 10'd999;
                                    if (sec_cnt > 8'd0) sec_cnt <= sec_cnt - 8'd1;
                                end else begin
                                    ms_in_sec <= ms_in_sec - 10'd1;
                                end
                            end

                            // Confirm checks cursor_pos at START of tick (before simultaneous move)
                            if (confirm_in) begin
                                if (cursor_pos == target_pos) begin
                                    if (score < 8'd255) score <= score + 8'd1;
                                    lvl_idx    <= lvl_idx + 4'd1;
                                    target_pos <= target_lut(lvl_idx + 4'd1);
                                    hit_pulse  <= 1'b1;
                                end else begin
                                    miss_pulse <= 1'b1;
                                end
                            end

                            // Simultaneous cursor move applies after confirm comparison, clamped 0..15
                            if (step_right && !step_left) begin
                                if (cursor_pos < 4'd15) cursor_pos <= cursor_pos + 4'd1;
                            end else if (step_left && !step_right) begin
                                if (cursor_pos > 4'd0) cursor_pos <= cursor_pos - 4'd1;
                            end
                        end
                    end
                end

                ST_PAUSED: begin
                    if (btn_start && ready_to_play) begin
                        cursor_pos    <= 4'd8;
                        lvl_idx       <= 4'd0;
                        target_pos    <= 4'd11;
                        score         <= 8'd0;
                        rem_ms        <= ROUND_MS[15:0];
                        elapsed_ms    <= 16'd0;
                        sec_cnt       <= 8'd30;
                        ms_in_sec     <= 10'd0;
                        game_state    <= ST_PLAYING;
                        clear_gesture <= 1'b1;
                    end else if (btn_pause && (debug_mode || (cal_ready && sensor_valid && is_neutral_calm))) begin
                        game_state    <= ST_PLAYING;
                        clear_gesture <= 1'b1;
                    end
                end

                ST_FINISHED: begin
                    // Score frozen until player starts a new round
                    if (btn_start && ready_to_play) begin
                        cursor_pos    <= 4'd8;
                        lvl_idx       <= 4'd0;
                        target_pos    <= 4'd11;
                        score         <= 8'd0;
                        rem_ms        <= ROUND_MS[15:0];
                        elapsed_ms    <= 16'd0;
                        sec_cnt       <= 8'd30;
                        ms_in_sec     <= 10'd0;
                        game_state    <= ST_PLAYING;
                        clear_gesture <= 1'b1;
                    end
                end

                default: game_state <= ST_IDLE;
            endcase
        end
    end
endmodule
