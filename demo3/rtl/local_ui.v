`timescale 1ns / 1ps
// Local On-Board UI: 16 LEDs, Dual RGB LEDs (Xbox XYAB color-matched!), and 8-Digit 7-Segment Display
// Gamepad Mode (gp_mode=1, default):
//   - 16 LEDs: bidirectional Left Stick X steering bar
//   - 8-digit 7-seg: "L±xx P±xx" (Roll X and Pitch Y degrees)
//   - RGB16: Y(BTNU)=Yellow, A(BTND)=Green, X(BTNL)=Blue, B(BTNR)=Red, START(BTNC)=White
//   - RGB17: Green=BLE connected, Cyan=Ready/Advertising, Yellow=Calibrating, Red blink=ADXL fault
module local_ui (
    input  wire               clk,
    input  wire               rst,
    input  wire               ms_tick,
    input  wire               gp_mode,         // 1=Gamepad mode (default), 0=Chase-Light Game mode
    input  wire [1:0]         game_state,
    input  wire [3:0]         cursor_pos,
    input  wire [3:0]         target_pos,
    input  wire [7:0]         score,
    input  wire [15:0]        rem_ms,
    input  wire [7:0]         rem_sec,
    input  wire signed [7:0]  axis_x_s8,
    input  wire signed [15:0] rel_roll_cdeg,
    input  wire signed [15:0] rel_pitch_cdeg,
    input  wire [4:0]         btn_levels,      // {BTNR(B), BTNL(X), BTND(A), BTNU(Y), BTNC(START)}
    input  wire               cal_busy,
    input  wire [7:0]         cal_progress,
    input  wire               cal_ready,
    input  wire               sensor_valid,
    input  wire               ble_connected,
    input  wire               debug_mode,
    input  wire               hit_pulse,
    input  wire               miss_pulse,
    output reg  [15:0]        led,
    output wire               led16_r,
    output wire               led16_g,
    output wire               led16_b,
    output wire               led17_r,
    output wire               led17_g,
    output wire               led17_b,
    output reg  [7:0]         an,
    output reg  [6:0]         seg,
    output reg                dp
);
    reg [9:0] blink_ms;
    reg [8:0] hit_flash_ms;
    reg [8:0] miss_flash_ms;

    always @(posedge clk) begin
        if (rst) begin
            blink_ms      <= 10'd0;
            hit_flash_ms  <= 9'd0;
            miss_flash_ms <= 9'd0;
        end else begin
            if (ms_tick) begin
                blink_ms <= blink_ms + 10'd1;
                if (hit_flash_ms > 9'd0)  hit_flash_ms  <= hit_flash_ms - 9'd1;
                if (miss_flash_ms > 9'd0) miss_flash_ms <= miss_flash_ms - 9'd1;
            end
            if (hit_pulse)  hit_flash_ms  <= 9'd220;
            if (miss_pulse) miss_flash_ms <= 9'd160;
        end
    end

    wire target_blink_fast = blink_ms[7];
    wire target_blink_slow = blink_ms[8];
    wire aligned           = (cursor_pos == target_pos);

    wire       ax_neg = axis_x_s8[7];
    wire [7:0] ax_abs = ax_neg ? (~axis_x_s8 + 8'd1) : axis_x_s8;
    wire [2:0] ax_seg = ax_abs[6:4]; // 0..7

    // ---- 16 LEDs ----
    integer k;
    wire [3:0] cal_bar = cal_progress[7:4];
    always @(*) begin
        led = 16'h0000;
        if (cal_busy) begin
            for (k = 0; k < 16; k = k + 1) begin
                led[15 - k] = (k <= cal_bar);
            end
        end else if (gp_mode) begin
            // Center steering gauge: LED[8] and LED[7] = neutral
            led[8] = 1'b1;
            led[7] = 1'b1;
            if (ax_neg) begin
                for (k = 1; k <= 7; k = k + 1) begin
                    if (ax_seg >= k[2:0]) led[8 + k] = 1'b1;
                end
            end else begin
                for (k = 1; k <= 7; k = k + 1) begin
                    if (ax_seg >= k[2:0]) led[7 - k] = 1'b1;
                end
            end
        end else if (game_state == 2'd3) begin
            led = target_blink_slow ? 16'hAAAA : 16'h5555;
            led[15 - cursor_pos] = 1'b1;
        end else begin
            led[15 - cursor_pos] = 1'b1;
            if (cursor_pos != target_pos) begin
                led[15 - target_pos] = (game_state == 2'd1) ? target_blink_fast : target_blink_slow;
            end
        end
    end

    // ---- Dual RGB LEDs (PWM dimmed) ----
    reg [7:0] pwm_cnt;
    always @(posedge clk) begin
        if (rst) pwm_cnt <= 8'd0;
        else     pwm_cnt <= pwm_cnt + 8'd1;
    end
    wire pwm_dim  = (pwm_cnt < 8'd28);
    wire pwm_high = (pwm_cnt < 8'd96);

    wire btn_c = btn_levels[0]; // START -> White
    wire btn_u = btn_levels[1]; // Y     -> Yellow
    wire btn_d = btn_levels[2]; // A     -> Green
    wire btn_l = btn_levels[3]; // X     -> Blue
    wire btn_r = btn_levels[4]; // B     -> Red

    reg r16, g16, b16;
    always @(*) begin
        r16 = 1'b0; g16 = 1'b0; b16 = 1'b0;
        if (cal_busy) begin
            b16 = target_blink_fast & pwm_dim;
        end else if (gp_mode) begin
            if (btn_c)      begin r16 = pwm_high; g16 = pwm_high; b16 = pwm_high; end // START: White
            else if (btn_d) begin g16 = pwm_high; end                                 // A: Green
            else if (btn_r) begin r16 = pwm_high; end                                 // B: Red
            else if (btn_l) begin b16 = pwm_high; end                                 // X: Blue
            else if (btn_u) begin r16 = pwm_high; g16 = pwm_high; end                 // Y: Yellow
        end else begin
            if (hit_flash_ms > 9'd0) begin
                r16 = pwm_high; g16 = pwm_high; b16 = pwm_high;
            end else if (miss_flash_ms > 9'd0) begin
                r16 = pwm_high;
            end else if ((game_state == 2'd1) && aligned) begin
                g16 = pwm_high;
            end
        end
    end
    assign led16_r = r16;
    assign led16_g = g16;
    assign led16_b = b16;

    reg r17, g17, b17;
    always @(*) begin
        r17 = 1'b0; g17 = 1'b0; b17 = 1'b0;
        if (!sensor_valid && !debug_mode) begin
            r17 = target_blink_fast & pwm_dim;
        end else if (cal_busy) begin
            r17 = pwm_dim; g17 = pwm_dim;
        end else if (!gp_mode && (game_state == 2'd2)) begin
            r17 = target_blink_slow & pwm_dim;
            g17 = target_blink_slow & pwm_dim;
        end else if (cal_ready || debug_mode) begin
            if (ble_connected) begin
                g17 = pwm_dim;
            end else begin
                g17 = pwm_dim; b17 = pwm_dim;
            end
        end
    end
    assign led17_r = r17;
    assign led17_g = g17;
    assign led17_b = b17;

    // ---- 8-Digit 7-Segment Display ----
    reg [19:0] scan_cnt;
    always @(posedge clk) begin
        if (rst) scan_cnt <= 20'd0;
        else     scan_cnt <= scan_cnt + 20'd1;
    end
    wire [2:0] digit_sel = scan_cnt[19:17];

    // Divider-free BCD helpers
    reg [3:0]  sc_tens, sc_ones, sec_tens, sec_ones, sec_tenth;
    reg [3:0]  roll_tens, roll_ones, pitch_tens, pitch_ones;
    reg        roll_is_neg, pitch_is_neg;
    reg [15:0] roll_abs_r, pitch_abs_r;
    reg [7:0]  roll_deg_r, pitch_deg_r;

    wire [15:0] roll_abs_w  = rel_roll_cdeg[15]  ? (-rel_roll_cdeg)  : rel_roll_cdeg;
    wire [15:0] pitch_abs_w = rel_pitch_cdeg[15] ? (-rel_pitch_cdeg) : rel_pitch_cdeg;
    wire [21:0] roll_mul_w  = roll_abs_r  * 22'd41;
    wire [21:0] pitch_mul_w = pitch_abs_r * 22'd41;
    wire [7:0]  roll_deg_w  = (roll_abs_r  >= 16'd9900) ? 8'd99 : roll_mul_w[19:12];
    wire [7:0]  pitch_deg_w = (pitch_abs_r >= 16'd9900) ? 8'd99 : pitch_mul_w[19:12];

    function [3:0] div10_u8;
        input [7:0] v;
        reg [15:0] p;
        begin
            p = v * 16'd205;
            div10_u8 = p[14:11];
        end
    endfunction

    wire [7:0] score_clamped = (score > 8'd99) ? 8'd99 : score;
    wire [3:0] sc_t_w        = div10_u8(score_clamped);
    wire [3:0] sec_t_w       = div10_u8(rem_sec);
    wire [3:0] rdeg_t_w      = div10_u8(roll_deg_r);
    wire [3:0] pdeg_t_w      = div10_u8(pitch_deg_r);
    wire [9:0] rem_sub_ms    = rem_ms - (rem_sec * 16'd1000);

    always @(posedge clk) begin
        if (rst) begin
            sc_tens <= 4'd0; sc_ones <= 4'd0;
            sec_tens <= 4'd3; sec_ones <= 4'd0; sec_tenth <= 4'd0;
            roll_tens <= 4'd0; roll_ones <= 4'd0; roll_is_neg <= 1'b0;
            pitch_tens <= 4'd0; pitch_ones <= 4'd0; pitch_is_neg <= 1'b0;
            roll_abs_r <= 16'd0; pitch_abs_r <= 16'd0;
            roll_deg_r <= 8'd0; pitch_deg_r <= 8'd0;
        end else if (ms_tick) begin
            roll_abs_r   <= roll_abs_w;
            pitch_abs_r  <= pitch_abs_w;
            roll_deg_r   <= roll_deg_w;
            pitch_deg_r  <= pitch_deg_w;
            sc_tens      <= sc_t_w;
            sc_ones      <= score_clamped - (sc_t_w * 8'd10);
            sec_tens     <= sec_t_w;
            sec_ones     <= rem_sec - (sec_t_w * 8'd10);
            sec_tenth    <= (rem_sub_ms >= 10'd900) ? 4'd9 :
                            (rem_sub_ms >= 10'd800) ? 4'd8 :
                            (rem_sub_ms >= 10'd700) ? 4'd7 :
                            (rem_sub_ms >= 10'd600) ? 4'd6 :
                            (rem_sub_ms >= 10'd500) ? 4'd5 :
                            (rem_sub_ms >= 10'd400) ? 4'd4 :
                            (rem_sub_ms >= 10'd300) ? 4'd3 :
                            (rem_sub_ms >= 10'd200) ? 4'd2 :
                            (rem_sub_ms >= 10'd100) ? 4'd1 : 4'd0;
            roll_is_neg  <= rel_roll_cdeg[15]  && (roll_deg_r  != 8'd0);
            pitch_is_neg <= rel_pitch_cdeg[15] && (pitch_deg_r != 8'd0);
            roll_tens    <= rdeg_t_w;
            roll_ones    <= roll_deg_r  - (rdeg_t_w * 8'd10);
            pitch_tens   <= pdeg_t_w;
            pitch_ones   <= pitch_deg_r - (pdeg_t_w * 8'd10);
        end
    end

    localparam [4:0] G_BLK = 5'd16,
                     G_S   = 5'd17,
                     G_C   = 5'd18,
                     G_A   = 5'd19,
                     G_L   = 5'd20,
                     G_P   = 5'd21,
                     G_Y   = 5'd22,
                     G_H   = 5'd23,
                     G_t   = 5'd25,
                     G_DSH = 5'd26;

    reg [4:0] glyph;
    reg       dp_on;

    always @(*) begin
        an            = 8'hFF;
        an[digit_sel] = 1'b0;
        glyph         = G_BLK;
        dp_on         = 1'b0;

        if (cal_busy) begin
            case (digit_sel)
                3'd7: glyph = G_C;
                3'd6: glyph = G_A;
                3'd5: glyph = G_L;
                3'd4: glyph = G_BLK;
                3'd3: glyph = G_DSH;
                3'd2: glyph = G_DSH;
                3'd1: glyph = {1'b0, cal_progress[7:4]};
                3'd0: glyph = {1'b0, cal_progress[3:0]};
            endcase
        end else if (gp_mode) begin
            // Display "H±xx y±xx" (Left 4: X/Roll deg, Right 4: Y/Pitch deg)
            case (digit_sel)
                3'd7: glyph = G_H;
                3'd6: glyph = roll_is_neg ? G_DSH : G_BLK;
                3'd5: glyph = {1'b0, roll_tens};
                3'd4: glyph = {1'b0, roll_ones};
                3'd3: glyph = G_Y;
                3'd2: glyph = pitch_is_neg ? G_DSH : G_BLK;
                3'd1: glyph = {1'b0, pitch_tens};
                3'd0: glyph = {1'b0, pitch_ones};
            endcase
        end else begin
            case (digit_sel)
                3'd7: glyph = (game_state == 2'd2) ? G_P : G_S;
                3'd6: glyph = (game_state == 2'd2) ? G_A : G_C;
                3'd5: glyph = {1'b0, sc_tens};
                3'd4: glyph = {1'b0, sc_ones};
                3'd3: glyph = G_t;
                3'd2: glyph = {1'b0, sec_tens};
                3'd1: begin glyph = {1'b0, sec_ones}; dp_on = 1'b1; end
                3'd0: glyph = {1'b0, sec_tenth};
            endcase
        end
    end

    always @(*) begin
        dp = ~dp_on;
        case (glyph)
            5'd0:  seg = 7'b1000000;
            5'd1:  seg = 7'b1111001;
            5'd2:  seg = 7'b0100100;
            5'd3:  seg = 7'b0110000;
            5'd4:  seg = 7'b0011001;
            5'd5:  seg = 7'b0010010;
            5'd6:  seg = 7'b0000010;
            5'd7:  seg = 7'b1111000;
            5'd8:  seg = 7'b0000000;
            5'd9:  seg = 7'b0010000;
            5'd10: seg = 7'b0001000;
            5'd11: seg = 7'b0000011;
            5'd12: seg = 7'b1000110;
            5'd13: seg = 7'b0100001;
            5'd14: seg = 7'b0000110;
            5'd15: seg = 7'b0001110;
            G_S:   seg = 7'b0010010;
            G_C:   seg = 7'b1000110;
            G_A:   seg = 7'b0001000;
            G_L:   seg = 7'b1000111;
            G_P:   seg = 7'b0001100;
            G_Y:   seg = 7'b0010001; // y
            G_H:   seg = 7'b0001001; // H (X-like symbol on 7-seg)
            G_t:   seg = 7'b0000111;
            G_DSH: seg = 7'b0111111;
            default: seg = 7'b1111111;
        endcase
    end
endmodule
