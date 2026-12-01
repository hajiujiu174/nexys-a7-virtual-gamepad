`timescale 1ns / 1ps
// Nexys A7-100T Wireless Motion Gamepad Top-Level (Pure On-Board ADXL362 + Directional XYAB)
// Default (SW[4]=0): 50 Hz Wireless Xbox 360 Virtual Gamepad (Left Stick = ADXL362, BTNU/D/L/R/C = Y/A/X/B/START)
// Optional (SW[4]=1): Scheme 3 30-second Chase-Light Game (ADXL362 tilt + BTND confirm)
// Zero dependency on external Pmod GYRO.
module game_top (
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,
    input  wire        BTNC,        // Gamepad: START (Hold >=0.8s to recalibrate) | Game: Start/Restart
    input  wire        BTNU,        // Gamepad: Y (Top)                            | Game: Calibrate
    input  wire        BTNL,        // Gamepad: X (Left)                           | Game: Pause/Left
    input  wire        BTNR,        // Gamepad: B (Right)                          | Game: Debug Right
    input  wire        BTND,        // Gamepad: A (Bottom)                         | Game: Confirm
    input  wire [15:0] SW,          // SW0=GameDbgKey, SW1=InvX, SW2=SwapXY, SW4=ChaseGameMode, SW5=InvY, SW14=HidUart, SW15=BleBridge
    output wire [15:0] LED,
    output wire        LED16_R,
    output wire        LED16_G,
    output wire        LED16_B,
    output wire        LED17_R,
    output wire        LED17_G,
    output wire        LED17_B,
    output wire [7:0]  AN,
    output wire        CA, CB, CC, CD, CE, CF, CG,
    output wire        DP,
    output wire [3:0]  VGA_R, VGA_G, VGA_B,
    output wire        VGA_HS, VGA_VS,
    // USB-UART (debug mirror & BLE bridge)
    input  wire        UART_TXD_IN,
    output wire        UART_RXD_OUT,
    // On-board ADXL362 Accelerometer
    output wire        ACL_CSN,
    output wire        ACL_SCLK,
    output wire        ACL_MOSI,
    input  wire        ACL_MISO,
    // JB: Pmod BLE (RN4871)
    output wire        JB_HOST_RTS,
    output wire        JB_RXD,
    input  wire        JB_TXD,
    input  wire        JB_HOST_CTS,
    input  wire        JB_PIN7,
    output wire        JB_RSTN,
    output wire        JB_MODE,
    input  wire        JB_STATUS,
    // JC: Pmod HYGRO (HDC1080, optional)
    inout  wire        JC_SCL,
    inout  wire        JC_SDA
);
    // ---- Synchronized Reset ----
    reg [3:0] rst_sr = 4'hF;
    always @(posedge CLK100MHZ) begin
        if (!CPU_RESETN) rst_sr <= 4'hF;
        else             rst_sr <= {rst_sr[2:0], 1'b0};
    end
    wire rst = rst_sr[3];

    // ---- 1 kHz Millisecond Tick & Timestamp ----
    reg [16:0] ms_cnt;
    reg        ms_tick;
    reg [15:0] gp_t_ms;
    always @(posedge CLK100MHZ) begin
        if (rst) begin
            ms_cnt  <= 17'd0;
            ms_tick <= 1'b0;
            gp_t_ms <= 16'd0;
        end else if (ms_cnt == 17'd99_999) begin
            ms_cnt  <= 17'd0;
            ms_tick <= 1'b1;
            gp_t_ms <= gp_t_ms + 16'd1;
        end else begin
            ms_cnt  <= ms_cnt + 17'd1;
            ms_tick <= 1'b0;
        end
    end

    // ---- Button Debouncers (level + rising pulse) ----
    wire btnc_lvl, btnu_lvl, btnl_lvl, btnr_lvl, btnd_lvl;
    wire btnc_p,   btnu_p,   btnl_p,   btnr_p,   btnd_p;
    btn_debounce u_db_c (.clk(CLK100MHZ), .rst(rst), .btn_in(BTNC), .btn_level(btnc_lvl), .btn_pulse(btnc_p));
    btn_debounce u_db_u (.clk(CLK100MHZ), .rst(rst), .btn_in(BTNU), .btn_level(btnu_lvl), .btn_pulse(btnu_p));
    btn_debounce u_db_l (.clk(CLK100MHZ), .rst(rst), .btn_in(BTNL), .btn_level(btnl_lvl), .btn_pulse(btnl_p));
    btn_debounce u_db_r (.clk(CLK100MHZ), .rst(rst), .btn_in(BTNR), .btn_level(btnr_lvl), .btn_pulse(btnr_p));
    btn_debounce u_db_d (.clk(CLK100MHZ), .rst(rst), .btn_in(BTND), .btn_level(btnd_lvl), .btn_pulse(btnd_p));

    wire debug_mode = SW[0];
    wire inv_x      = SW[1];
    wire swap_xy    = SW[2];
    wire gp_mode    = ~SW[4];   // DEFAULT (SW[4]=0) = Wireless Gamepad Mode! SW[4]=1 = Chase-Light Game
    wire inv_y      = SW[5];
    wire hid_uart   = SW[14];
    wire ble_bridge = SW[15];

    // Hold BTNC >= 800 ms in Gamepad Mode to recalibrate neutral tilt
    reg [9:0] btnc_hold_ms;
    reg       btnc_long_p;
    always @(posedge CLK100MHZ) begin
        if (rst) begin
            btnc_hold_ms <= 10'd0;
            btnc_long_p  <= 1'b0;
        end else begin
            btnc_long_p <= 1'b0;
            if (!btnc_lvl) begin
                btnc_hold_ms <= 10'd0;
            end else if (ms_tick) begin
                if (btnc_hold_ms == 10'd799) begin
                    btnc_hold_ms <= 10'd800;
                    btnc_long_p  <= 1'b1;
                end else if (btnc_hold_ms < 10'd800) begin
                    btnc_hold_ms <= btnc_hold_ms + 10'd1;
                end
            end
        end
    end

    // ---- 1. On-Board ADXL362 Accelerometer ----
    wire               adxl_id_ok;
    wire signed [15:0] ax, ay, az;
    wire               adxl_valid;
    adxl362_driver u_adxl (
        .clk          (CLK100MHZ),
        .rst          (rst),
        .cs_n         (ACL_CSN),
        .sclk         (ACL_SCLK),
        .mosi         (ACL_MOSI),
        .miso         (ACL_MISO),
        .devid_ad     (),
        .devid_mst    (),
        .partid       (),
        .id_ok        (adxl_id_ok),
        .ax           (ax),
        .ay           (ay),
        .az           (az),
        .sample_valid (adxl_valid),
        .sample_cnt   ()
    );

    // ---- 2. JC: Pmod HYGRO (HDC1080, optional) ----
    wire        scl_oe, sda_oe;
    wire [15:0] hygro_t, hygro_rh;
    wire        hygro_valid, hygro_new;
    assign JC_SCL = scl_oe ? 1'b0 : 1'bz;
    assign JC_SDA = sda_oe ? 1'b0 : 1'bz;
    hygro_driver u_hygro (
        .clk        (CLK100MHZ),
        .rst        (rst),
        .scl_oe     (scl_oe),
        .sda_oe     (sda_oe),
        .scl_in     (JC_SCL),
        .sda_in     (JC_SDA),
        .mfr_id     (),
        .dev_id     (),
        .id_ok      (),
        .raw_temp   (hygro_t),
        .raw_rh     (hygro_rh),
        .data_valid (hygro_valid),
        .new_sample (hygro_new),
        .err_code   ()
    );

    // ---- Sensor Freshness Watchdog (only on-board ADXL362 required) ----
    reg [7:0] adxl_age_ms;
    always @(posedge CLK100MHZ) begin
        if (rst) adxl_age_ms <= 8'd255;
        else if (adxl_valid) adxl_age_ms <= 8'd0;
        else if (ms_tick && adxl_age_ms < 8'd255) adxl_age_ms <= adxl_age_ms + 8'd1;
    end
    wire sensor_valid = adxl_id_ok && (adxl_age_ms < 8'd100);

    // ---- Axis Mapping (Verified from Digilent Nexys A7 AccelArithmetics.vhd) ----
    // Holding board landscape (switches/LEDs at bottom, 5-way buttons on right):
    //   Horizontal tilt (Right = +X): -ay
    //   Forward tilt   (Push up = +Y): -ax
    //   Normal to the board plane: |az|
    wire signed [15:0] a_lat = -ay;
    wire signed [15:0] a_fwd = -ax;
    // The stick measures tilt away from the board plane. Keep atan2 in its
    // continuous +/-90 degree range even when the Z reading is negative.
    // A nonzero denominator also keeps the two CORDIC completions aligned.
    wire signed [15:0] a_up = (az == 16'sd0) ? 16'sd1 :
                               (az < 16'sd0) ? -az : az;

    // Registered accel norm^2 sanity guard (0.6g..1.5g -> rejects hard bumps while allowing agile tilting)
    reg signed [31:0] ax2_r, ay2_r, az2_r;
    reg [32:0]        a_norm2_r;
    always @(posedge CLK100MHZ) begin
        if (rst) begin
            ax2_r     <= 32'sd0;
            ay2_r     <= 32'sd0;
            az2_r     <= 32'sd0;
            a_norm2_r <= 33'd0;
        end else begin
            ax2_r     <= ax * ax;
            ay2_r     <= ay * ay;
            az2_r     <= az * az;
            a_norm2_r <= ax2_r + ay2_r + az2_r;
        end
    end
    wire acc_norm_ok = (a_norm2_r >= 33'd360_000) && (a_norm2_r <= 33'd2_250_000);

    // ---- 3. Dual CORDIC atan2 (Roll X + Pitch Y) ----
    wire               cordic_roll_done, cordic_pitch_done;
    wire signed [23:0] roll_a_q12, pitch_a_q12;

    cordic_atan2 u_cordic_roll (
        .clk       (CLK100MHZ),
        .rst       (rst),
        .start     (adxl_valid),
        .y_in      (a_lat),
        .x_in      (a_up),
        .busy      (),
        .done      (cordic_roll_done),
        .angle_q12 (roll_a_q12)
    );

    cordic_atan2 u_cordic_pitch (
        .clk       (CLK100MHZ),
        .rst       (rst),
        .start     (adxl_valid),
        .y_in      (a_fwd),
        .x_in      (a_up),
        .busy      (),
        .done      (cordic_pitch_done),
        .angle_q12 (pitch_a_q12)
    );

    // ---- 4. Dual-Axis Neutral Calibration (Boot + Hold BTNC in Gamepad / Press BTNU in Game) ----
    reg [9:0] boot_cal_ms;
    reg       boot_cal_fired;
    reg       auto_cal_pulse;
    always @(posedge CLK100MHZ) begin
        if (rst) begin
            boot_cal_ms    <= 10'd0;
            boot_cal_fired <= 1'b0;
            auto_cal_pulse <= 1'b0;
        end else begin
            auto_cal_pulse <= 1'b0;
            if (!boot_cal_fired && sensor_valid) begin
                if (ms_tick) begin
                    if (boot_cal_ms >= 10'd300) begin
                        boot_cal_fired <= 1'b1;
                        auto_cal_pulse <= 1'b1;
                    end else begin
                        boot_cal_ms <= boot_cal_ms + 10'd1;
                    end
                end
            end
        end
    end

    wire signed [23:0] roll_zero_q12, pitch_zero_q12;
    wire               cal_busy, cal_ready;
    wire [7:0]         cal_progress;

    wire cal_trigger = auto_cal_pulse | (gp_mode ? btnc_long_p : btnu_p);

    neutral_cal u_cal (
        .clk            (CLK100MHZ),
        .rst            (rst),
        .start_cal      (cal_trigger),
        .sample_valid   (cordic_roll_done),
        .sensor_ok      (sensor_valid && acc_norm_ok),
        .roll_a_q12     (roll_a_q12),
        .pitch_a_q12    (pitch_a_q12),
        .roll_zero_q12  (roll_zero_q12),
        .pitch_zero_q12 (pitch_zero_q12),
        .cal_busy       (cal_busy),
        .cal_ready      (cal_ready),
        .cal_progress   (cal_progress)
    );

    reg cal_ready_d;
    always @(posedge CLK100MHZ) begin
        if (rst) cal_ready_d <= 1'b0;
        else     cal_ready_d <= cal_ready;
    end
    wire cal_just_done = cal_ready && !cal_ready_d;

    // ---- 5. Dual Low-Latency IIR Tilt Filters (Left Stick X & Y) ----
    wire signed [23:0] roll_rel_q12, pitch_rel_q12;
    wire signed [15:0] roll_rel_cdeg, pitch_rel_cdeg;
    wire signed [7:0]  roll_axis_s8, pitch_axis_s8;
    wire               filt_roll_valid;

    // Remap already-centered axes so changing a switch preserves the zero.
    wire signed [23:0] mapped_x_q12 = swap_xy ? pitch_rel_q12 : roll_rel_q12;
    wire signed [15:0] mapped_x_cdeg = swap_xy ? pitch_rel_cdeg : roll_rel_cdeg;
    wire signed [15:0] mapped_y_cdeg = swap_xy ? roll_rel_cdeg : pitch_rel_cdeg;
    wire signed [7:0] mapped_x_s8 = swap_xy ? pitch_axis_s8 : roll_axis_s8;
    wire signed [7:0] mapped_y_s8 = swap_xy ? roll_axis_s8 : pitch_axis_s8;
    wire signed [23:0] rel_roll_q12 = inv_x ? -mapped_x_q12 : mapped_x_q12;
    wire signed [15:0] rel_roll_cdeg = inv_x ? -mapped_x_cdeg : mapped_x_cdeg;
    wire signed [15:0] rel_pitch_cdeg = inv_y ? -mapped_y_cdeg : mapped_y_cdeg;
    wire signed [7:0] axis_x_s8 = inv_x ? -mapped_x_s8 : mapped_x_s8;
    wire signed [7:0] axis_y_s8 = inv_y ? -mapped_y_s8 : mapped_y_s8;

    tilt_filter u_filt_roll (
        .clk           (CLK100MHZ),
        .rst           (rst),
        .sample_valid  (cordic_roll_done),
        .reset_to_acc  (cal_just_done),
        .acc_norm_ok   (acc_norm_ok),
        .inv_dir       (1'b0),
        .roll_a_q12    (roll_a_q12),
        .roll_zero_q12 (roll_zero_q12),
        .rel_roll_q12  (roll_rel_q12),
        .rel_roll_cdeg (roll_rel_cdeg),
        .axis_s8       (roll_axis_s8),
        .out_valid     (filt_roll_valid)
    );

    tilt_filter u_filt_pitch (
        .clk           (CLK100MHZ),
        .rst           (rst),
        .sample_valid  (cordic_pitch_done),
        .reset_to_acc  (cal_just_done),
        .acc_norm_ok   (acc_norm_ok),
        .inv_dir       (1'b0),
        .roll_a_q12    (pitch_a_q12),
        .roll_zero_q12 (pitch_zero_q12),
        .rel_roll_q12  (pitch_rel_q12),
        .rel_roll_cdeg (pitch_rel_cdeg),
        .axis_s8       (pitch_axis_s8),
        .out_valid     ()
    );

    // ---- 6. Gesture FSM & Chase-Light Game Core (optional when SW[4]=1) ----
    wire signed [1:0] tilt_dir;
    wire              imu_step_left, imu_step_right;
    wire              is_neutral_calm;
    wire              clear_gesture;

    gesture_fsm u_gest (
        .clk             (CLK100MHZ),
        .rst             (rst),
        .ms_tick         (ms_tick),
        .sample_valid    (filt_roll_valid),
        .clear_edges     (clear_gesture | cal_busy),
        .rel_roll_q12    (rel_roll_q12),
        .gz_dps          (16'sd0),
        .tilt_dir        (tilt_dir),
        .step_left       (imu_step_left),
        .step_right      (imu_step_right),
        .confirm_pulse   (),
        .event_id        (),
        .is_neutral_calm (is_neutral_calm)
    );

    // Confirm event counter tracks BTND (A) presses
    reg [15:0] btn_event_id;
    always @(posedge CLK100MHZ) begin
        if (rst) btn_event_id <= 16'd0;
        else if (btnd_p) btn_event_id <= btn_event_id + 16'd1;
    end

    wire eff_step_left  = (!gp_mode && debug_mode) ? btnl_p : imu_step_left;
    wire eff_step_right = (!gp_mode && debug_mode) ? btnr_p : imu_step_right;
    wire eff_confirm    = (!gp_mode) ? btnd_p : 1'b0;
    wire eff_pause      = (!gp_mode && !debug_mode) ? btnl_p : 1'b0;
    wire eff_start      = (!gp_mode) ? btnc_p : 1'b0;

    wire [1:0]  game_state;
    wire [3:0]  cursor_pos, target_pos;
    wire [7:0]  score, rem_sec;
    wire [15:0] rem_ms, elapsed_ms;
    wire        hit_pulse, miss_pulse;

    game_core u_game (
        .clk             (CLK100MHZ),
        .rst             (rst),
        .ms_tick         (ms_tick),
        .btn_start       (eff_start),
        .btn_pause       (eff_pause),
        .debug_mode      (debug_mode),
        .cal_ready       (cal_ready),
        .sensor_valid    (sensor_valid),
        .is_neutral_calm (is_neutral_calm),
        .step_left       (eff_step_left),
        .step_right      (eff_step_right),
        .confirm_in      (eff_confirm),
        .game_state      (game_state),
        .cursor_pos      (cursor_pos),
        .target_pos      (target_pos),
        .score           (score),
        .rem_ms          (rem_ms),
        .elapsed_ms      (elapsed_ms),
        .rem_sec         (rem_sec),
        .hit_pulse       (hit_pulse),
        .miss_pulse      (miss_pulse),
        .clear_gesture   (clear_gesture)
    );

    // ---- 7. BLE Link & Telemetry Engine ----
    reg [1:0] ble_st_sync;
    always @(posedge CLK100MHZ) begin
        if (rst) ble_st_sync <= 2'b11;
        else     ble_st_sync <= {ble_st_sync[0], JB_STATUS};
    end
    wire ble_connected = ~ble_st_sync[1];

    reg [20:0] ble_rst_cnt;
    always @(posedge CLK100MHZ) begin
        if (rst) ble_rst_cnt <= 21'd1_000_000;
        else if (ble_rst_cnt != 21'd0) ble_rst_cnt <= ble_rst_cnt - 21'd1;
    end
    assign JB_HOST_RTS = 1'b0;
    assign JB_MODE     = 1'b1;
    assign JB_RSTN     = (ble_rst_cnt == 21'd0) ? 1'b1 : 1'b0;

    wire [7:0] ble_rx_b, pc_rx_b;
    wire       ble_rx_v, pc_rx_v;
    uart_rx #(.CLKS_PER_BIT(868)) u_ble_rx (.clk(CLK100MHZ), .rst(rst), .rxd(JB_TXD),      .rx_data(ble_rx_b), .rx_valid(ble_rx_v));
    uart_rx #(.CLKS_PER_BIT(868)) u_pc_rx  (.clk(CLK100MHZ), .rst(rst), .rxd(UART_TXD_IN), .rx_data(pc_rx_b),  .rx_valid(pc_rx_v));

    wire [7:0] cmd_rx_b = ble_rx_v ? ble_rx_b : pc_rx_b;
    wire       cmd_rx_v = ble_rx_v | pc_rx_v;

    wire [7:0] status_byte = {1'b0, gp_mode, ble_connected, debug_mode, cal_ready, sensor_valid, game_state};
    // btn_mask: bit0=BTNC(START), bit1=BTNU(Y), bit2=BTND(A), bit3=BTNL(X), bit4=BTNR(B), bit5=gp_mode, bit6=cal_ready, bit7=sensor_valid
    wire [7:0] btn_mask    = {sensor_valid, cal_ready, gp_mode, btnr_lvl, btnl_lvl, btnd_lvl, btnu_lvl, btnc_lvl};

    wire       frm_tx_start;
    wire [7:0] frm_tx_byte;
    wire       uart_tx_busy_ble, uart_tx_busy_pc;
    wire       ble_txd_core, pc_txd_core;
    wire signed [7:0] vga_stick_x, vga_stick_y;

    ble_frame u_frame (
        .clk               (CLK100MHZ),
        .rst               (rst),
        .ms_tick           (ms_tick),
        .gp_mode           (gp_mode),
        .gp_frame_en       (1'b1),
        .t_ms              (elapsed_ms),
        .rel_roll_cdeg     (rel_roll_cdeg),
        .axis_s8           (hid_uart ? vga_stick_x : axis_x_s8),
        .event_id          (btn_event_id),
        .status_byte       (status_byte),
        .cursor_pos        (cursor_pos),
        .target_pos        (target_pos),
        .score             (score),
        .rem_sec           (rem_sec),
        .gp_t_ms           (gp_t_ms),
        .rel_pitch_cdeg    (rel_pitch_cdeg),
        .axis_y_s8         (hid_uart ? vga_stick_y : axis_y_s8),
        .gz_half_s8        (8'sd0),
        .btn_mask          (btn_mask),
        .hygro_raw_t       (hygro_t),
        .hygro_raw_rh      (hygro_rh),
        .hygro_valid       (hygro_valid),
        .hygro_new_sample  (hygro_new),
        .ble_connected     (ble_connected),
        .rx_byte           (cmd_rx_b),
        .rx_valid          (cmd_rx_v),
        .tx_busy           (uart_tx_busy_pc | uart_tx_busy_ble),
        .tx_start          (frm_tx_start),
        .tx_byte           (frm_tx_byte),
        .client_debug_mode ()
    );

    uart_tx #(.CLKS_PER_BIT(868)) u_pc_tx (
        .clk      (CLK100MHZ),
        .rst      (rst),
        .tx_start (frm_tx_start && !ble_bridge),
        .tx_data  (frm_tx_byte),
        .tx_busy  (uart_tx_busy_pc),
        .txd      (pc_txd_core)
    );

    uart_tx #(.CLKS_PER_BIT(868)) u_ble_tx (
        .clk      (CLK100MHZ),
        .rst      (rst),
        .tx_start (frm_tx_start && (ble_connected || hid_uart) && !ble_bridge),
        .tx_data  (frm_tx_byte),
        .tx_busy  (uart_tx_busy_ble),
        .txd      (ble_txd_core)
    );

    assign JB_RXD       = ble_bridge ? UART_TXD_IN : ble_txd_core;
    assign UART_RXD_OUT = ble_bridge ? JB_TXD      : pc_txd_core;

    // ---- 8. Local UI ----
    wire [6:0] seg_bus;
    assign {CG, CF, CE, CD, CC, CB, CA} = seg_bus;

    local_ui u_ui (
        .clk            (CLK100MHZ),
        .rst            (rst),
        .ms_tick        (ms_tick),
        .gp_mode        (gp_mode),
        .game_state     (game_state),
        .cursor_pos     (cursor_pos),
        .target_pos     (target_pos),
        .score          (score),
        .rem_ms         (rem_ms),
        .rem_sec        (rem_sec),
        .axis_x_s8      (axis_x_s8),
        .rel_roll_cdeg  (rel_roll_cdeg),
        .rel_pitch_cdeg (rel_pitch_cdeg),
        .btn_levels     ({btnr_lvl, btnl_lvl, btnd_lvl, btnu_lvl, btnc_lvl}),
        .cal_busy       (cal_busy),
        .cal_progress   (cal_progress),
        .cal_ready      (cal_ready),
        .sensor_valid   (sensor_valid),
        .ble_connected  (ble_connected),
        .debug_mode     (debug_mode),
        .hit_pulse      (hit_pulse),
        .miss_pulse     (miss_pulse),
        .led            (LED),
        .led16_r        (LED16_R),
        .led16_g        (LED16_G),
        .led16_b        (LED16_B),
        .led17_r        (LED17_R),
        .led17_g        (LED17_G),
        .led17_b        (LED17_B),
        .an             (AN),
        .seg            (seg_bus),
        .dp             (DP)
    );

    stick_shape u_stick_shape (
        .clk          (CLK100MHZ),
        .rst          (rst),
        .ready        (sensor_valid && cal_ready),
        .sample_valid (filt_roll_valid),
        .tilt_x       (rel_roll_cdeg),
        .tilt_y       (rel_pitch_cdeg),
        .stick_x      (vga_stick_x),
        .stick_y      (vga_stick_y)
    );

    gamepad_vga u_vga (
        .clk          (CLK100MHZ),
        .rst          (rst),
        .gamepad_mode (gp_mode),
        .sensor_valid (sensor_valid),
        .cal_ready    (cal_ready),
        .stick_x      (vga_stick_x),
        .stick_y      (vga_stick_y),
        .buttons      (btn_mask[4:0]),
        .game_state   (game_state),
        .cursor_pos   (cursor_pos),
        .target_pos   (target_pos),
        .score        (score),
        .rem_sec      (rem_sec),
        .hsync        (VGA_HS),
        .vsync        (VGA_VS),
        .rgb          ({VGA_R, VGA_G, VGA_B})
    );
endmodule
