`timescale 1ns / 1ps
// Automated Self-Checking Testbench for Scheme 3 + Wireless Gamepad Core Modules:
// 1) cordic_atan2 accuracy
// 2) tilt_filter adaptive response, axis scaling & neutral calibration
// 3) gesture_fsm Section 4.2 hand-calculated vectors
// 4) game_core Section 8.1 scenario
// 5) ble_frame: Section 6.2 exact 0x30 frame (CRC 9C 03) AND 0x31 gamepad frame
module tb_core;
    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg rst = 1'b1;
    integer err_cnt = 0;

    // ---- 1. CORDIC DUT ----
    reg               c_start = 0;
    reg signed [15:0] c_y = 0, c_x = 0;
    wire              c_busy, c_done;
    wire signed [23:0] c_ang;

    cordic_atan2 u_cordic (
        .clk(clk), .rst(rst), .start(c_start),
        .y_in(c_y), .x_in(c_x),
        .busy(c_busy), .done(c_done), .angle_q12(c_ang)
    );

    // ---- 2. Pipelined Tilt Filter DUT ----
    reg               tf_sv = 0, tf_snap = 0;
    reg signed [23:0] tf_ra = 0, tf_rz = 0;
    wire signed [23:0] tf_rel_q12;
    wire signed [15:0] tf_cdeg;
    wire signed [7:0]  tf_axis;
    wire               tf_ov;

    tilt_filter u_tf (
        .clk(clk), .rst(rst), .sample_valid(tf_sv), .reset_to_acc(tf_snap),
        .acc_norm_ok(1'b1), .inv_dir(1'b0),
        .roll_a_q12(tf_ra), .roll_zero_q12(tf_rz),
        .rel_roll_q12(tf_rel_q12), .rel_roll_cdeg(tf_cdeg),
        .axis_s8(tf_axis), .out_valid(tf_ov)
    );

    reg cal_start = 0, cal_sv = 0;
    reg signed [23:0] cal_roll = 0;
    wire signed [23:0] cal_zero;
    wire cal_ready;

    neutral_cal #(.NUM_FRAMES(4), .SHIFT_BITS(2)) u_cal (
        .clk(clk), .rst(rst), .start_cal(cal_start), .sample_valid(cal_sv),
        .sensor_ok(1'b1), .roll_a_q12(cal_roll), .pitch_a_q12(24'sd0),
        .roll_zero_q12(cal_zero), .pitch_zero_q12(), .cal_busy(),
        .cal_ready(cal_ready), .cal_progress()
    );

    task cal_sample;
        input signed [23:0] angle;
        begin
            cal_roll = angle;
            cal_sv = 1;
            @(negedge clk); cal_sv = 0;
            @(negedge clk);
        end
    endtask

    // ---- 3. Gesture FSM DUT ----
    reg               g_ms = 0, g_sv = 0, g_clr = 0;
    reg signed [23:0] g_roll = 0;
    reg signed [15:0] g_gz = 0;
    wire signed [1:0] g_dir;
    wire              g_left, g_right, g_conf, g_calm;
    wire [15:0]       g_evid;

    gesture_fsm #(.REPEAT_MS(180), .LOCKOUT_MS(300)) u_gest (
        .clk(clk), .rst(rst), .ms_tick(g_ms), .sample_valid(g_sv),
        .clear_edges(g_clr), .rel_roll_q12(g_roll), .gz_dps(g_gz),
        .tilt_dir(g_dir), .step_left(g_left), .step_right(g_right),
        .confirm_pulse(g_conf), .event_id(g_evid), .is_neutral_calm(g_calm)
    );

    // ---- 4. Game Core DUT ----
    reg        gm_ms = 0, gm_start = 0, gm_pause = 0;
    reg        gm_sl = 0, gm_sr = 0, gm_conf = 0;
    wire [1:0] gm_state;
    wire [3:0] gm_cur, gm_tgt;
    wire [7:0] gm_score, gm_rsec;
    wire [15:0] gm_rms, gm_ems;
    wire       gm_hit, gm_miss, gm_clrg;

    game_core #(.ROUND_MS(30000)) u_game (
        .clk(clk), .rst(rst), .ms_tick(gm_ms),
        .btn_start(gm_start), .btn_pause(gm_pause),
        .debug_mode(1'b0), .cal_ready(1'b1), .sensor_valid(1'b1),
        .is_neutral_calm(1'b1), .step_left(gm_sl), .step_right(gm_sr),
        .confirm_in(gm_conf), .game_state(gm_state),
        .cursor_pos(gm_cur), .target_pos(gm_tgt), .score(gm_score),
        .rem_ms(gm_rms), .elapsed_ms(gm_ems), .rem_sec(gm_rsec),
        .hit_pulse(gm_hit), .miss_pulse(gm_miss), .clear_gesture(gm_clrg)
    );

    // ---- 5. BLE Frame DUT ----
    reg        bf_ms = 0, bf_gp_mode = 0, bf_gp_en = 0;
    wire       bf_tx_start;
    wire [7:0] bf_tx_byte;

    ble_frame u_bf (
        .clk(clk), .rst(rst), .ms_tick(bf_ms),
        .gp_mode(bf_gp_mode), .gp_frame_en(bf_gp_en),
        .t_ms(16'd1000), .rel_roll_cdeg(16'sd1000), .axis_s8(8'sd51),
        .event_id(16'd1), .status_byte(8'h05),
        .cursor_pos(4'd9), .target_pos(4'd11), .score(8'd0), .rem_sec(8'd29),
        .gp_t_ms(16'd2000), .rel_pitch_cdeg(-16'sd1250), .axis_y_s8(-8'sd64),
        .gz_half_s8(8'sd30), .btn_mask(8'hE5),
        .hygro_raw_t(16'h63A2), .hygro_raw_rh(16'h4B00), .hygro_valid(1'b1),
        .hygro_new_sample(1'b0), .ble_connected(1'b1),
        .rx_byte(8'd0), .rx_valid(1'b0),
        .tx_busy(1'b0), .tx_start(bf_tx_start), .tx_byte(bf_tx_byte),
        .client_debug_mode()
    );

    reg [7:0] cap [0:39];
    integer cap_n = 0;
    always @(posedge clk) begin
        if (bf_tx_start && cap_n < 40) begin
            cap[cap_n] <= bf_tx_byte;
            cap_n      <= cap_n + 1;
        end
    end

    task check_eq;
        input [255:0] label;
        input integer got;
        input integer exp;
        begin
            if (got !== exp) begin
                $display("FAIL [%0s]: got=%0d (0x%0X) exp=%0d (0x%0X)", label, got, got, exp, exp);
                err_cnt = err_cnt + 1;
            end else begin
                $display("PASS [%0s]: %0d (0x%0X)", label, got, got);
            end
        end
    endtask

    integer i;
    reg [7:0] exp_frame [0:19];

    initial begin
        exp_frame[0]  = 8'hA5; exp_frame[1]  = 8'h5A; exp_frame[2]  = 8'h01; exp_frame[3]  = 8'h30;
        exp_frame[4]  = 8'h01; exp_frame[5]  = 8'h0C; exp_frame[6]  = 8'hE8; exp_frame[7]  = 8'h03;
        exp_frame[8]  = 8'hE8; exp_frame[9]  = 8'h03; exp_frame[10] = 8'h33; exp_frame[11] = 8'h01;
        exp_frame[12] = 8'h00; exp_frame[13] = 8'h05; exp_frame[14] = 8'h09; exp_frame[15] = 8'h0B;
        exp_frame[16] = 8'h00; exp_frame[17] = 8'h1D; exp_frame[18] = 8'h9C; exp_frame[19] = 8'h03;

        repeat (5) @(negedge clk);
        rst = 1'b0;
        repeat (2) @(negedge clk);

        // === Test 1: CORDIC atan2(1000, 1000) == 45 deg ===
        c_y = 16'sd1000; c_x = 16'sd1000; c_start = 1;
        @(negedge clk); c_start = 0;
        wait (c_done); @(negedge clk);
        if (c_ang > 24'sd184000 && c_ang < 24'sd184700)
            $display("PASS [CORDIC 45deg]: %0d (%.2f deg)", c_ang, c_ang / 4096.0);
        else begin
            $display("FAIL [CORDIC 45deg]: %0d", c_ang);
            err_cnt = err_cnt + 1;
        end

        // === Test 2: Pipelined Tilt Filter (+10.00 deg -> axis +50/+51) ===
        tf_ra = 24'sd10 * 24'sd4096; tf_rz = 24'sd0; tf_snap = 1;
        @(negedge clk); tf_snap = 0;
        tf_sv = 1; @(negedge clk); tf_sv = 0;
        wait (tf_ov); @(negedge clk);
        check_eq("TiltFilt cdeg", tf_cdeg, 1000);
        if (tf_axis >= 8'sd50 && tf_axis <= 8'sd51)
            $display("PASS [TiltFilt axis]: %0d", tf_axis);
        else begin
            $display("FAIL [TiltFilt axis]: %0d", tf_axis);
            err_cnt = err_cnt + 1;
        end

        tf_ra = 24'sd34 * 24'sd4096;
        tf_sv = 1; @(negedge clk); tf_sv = 0;
        wait (tf_ov); @(negedge clk);
        check_eq("TiltFilt large step, first sample", tf_cdeg, 2200);
        tf_ra = 24'sd26 * 24'sd4096;
        tf_sv = 1; @(negedge clk); tf_sv = 0;
        wait (tf_ov); @(negedge clk);
        check_eq("TiltFilt small step, first sample", tf_cdeg, 2300);

        cal_start = 1; @(negedge clk); cal_start = 0;
        cal_sample(24'sd0);
        cal_sample(24'sd3 * 24'sd4096);
        cal_sample(24'sd6 * 24'sd4096);
        repeat (3) cal_sample(24'sd6 * 24'sd4096);
        check_eq("Calibration rejects slow drift", cal_ready, 0);
        cal_sample(24'sd6 * 24'sd4096);
        check_eq("Calibration accepts stable samples", cal_ready, 1);
        check_eq("Calibration neutral angle Q12", cal_zero, 6 * 4096);

        // === Test 3: Gesture FSM Section 4.2 ===
        g_roll = 24'sd7 * 24'sd4096; g_sv = 1; @(negedge clk); g_sv = 0;
        check_eq("Gest +7deg dir", g_dir, 0);
        g_roll = 24'sd9 * 24'sd4096; g_sv = 1; @(negedge clk); g_sv = 0;
        check_eq("Gest +9deg dir", g_dir, 1);
        g_roll = 24'sd6 * 24'sd4096; g_sv = 1; @(negedge clk); g_sv = 0;
        check_eq("Gest +6deg dir", g_dir, 1);
        g_roll = 24'sd4 * 24'sd4096; g_sv = 1; @(negedge clk); g_sv = 0;
        check_eq("Gest +4deg dir", g_dir, 0);

        g_gz = 16'sd128; g_sv = 1; @(negedge clk); g_sv = 0;
        check_eq("Flick frame1 evid", g_evid, 0);
        g_gz = 16'sd136; g_sv = 1; @(negedge clk); g_sv = 0;
        check_eq("Flick frame2 evid", g_evid, 1);
        g_gz = 16'sd140; g_sv = 1; @(negedge clk); g_sv = 0;
        check_eq("Flick frame3 locked", g_evid, 1);

        // === Test 4: Game Core Section 8.1 ===
        gm_start = 1; @(negedge clk); gm_start = 0;
        repeat (3) begin gm_sr = 1; @(negedge clk); gm_sr = 0; end
        check_eq("Cursor at 11", gm_cur, 11);
        gm_conf = 1; @(negedge clk); gm_conf = 0;
        check_eq("Score after hit", gm_score, 1);
        gm_conf = 1; @(negedge clk); gm_conf = 0;
        check_eq("Score after miss", gm_score, 1);

        // === Test 5A: BLE Frame 0x30 Exact Section 6.2 Match ===
        repeat (40) begin bf_ms = 1; @(negedge clk); bf_ms = 0; end
        repeat (80) @(negedge clk);
        check_eq("BLE 0x30 len", cap_n, 20);
        for (i = 0; i < 20; i = i + 1) begin
            if (cap[i] !== exp_frame[i]) begin
                $display("FAIL [BLE 0x30 byte %0d]: got=0x%02X exp=0x%02X", i, cap[i], exp_frame[i]);
                err_cnt = err_cnt + 1;
            end
        end

        // === Test 5B: BLE Frame 0x31 Gamepad Frame (20 ms in GP mode) ===
        bf_gp_mode = 1'b1; bf_gp_en = 1'b1;
        repeat (20) begin bf_ms = 1; @(negedge clk); bf_ms = 0; end
        repeat (80) @(negedge clk);
        check_eq("BLE 0x30+0x31 total", cap_n, 40);
        check_eq("BLE 0x31 header0", cap[20], 8'hA5);
        check_eq("BLE 0x31 type",    cap[23], 8'h31);
        check_eq("BLE 0x31 len",     cap[25], 8'h0C);
        check_eq("BLE 0x31 btn_mask",cap[35], 8'hE5);

        if (err_cnt == 0) $display("ALL_TESTS_PASSED");
        else              $display("TESTS_FAILED: %0d errors", err_cnt);
        $finish;
    end
endmodule
