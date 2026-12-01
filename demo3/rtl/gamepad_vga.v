`timescale 1ns / 1ps

// 640x480 VGA at 25 MHz, using a pixel enable in the 100 MHz clock domain.
module gamepad_vga (
    input  wire               clk,
    input  wire               rst,
    input  wire               gamepad_mode,
    input  wire               sensor_valid,
    input  wire               cal_ready,
    input  wire signed [7:0]  stick_x,
    input  wire signed [7:0]  stick_y,
    input  wire [4:0]         buttons,
    input  wire [1:0]         game_state,
    input  wire [3:0]         cursor_pos,
    input  wire [3:0]         target_pos,
    input  wire [7:0]         score,
    input  wire [7:0]         rem_sec,
    output reg                hsync,
    output reg                vsync,
    output reg  [11:0]        rgb
);
    localparam [11:0] BG      = 12'h123,
                      CARD    = 12'h234,
                      WELL    = 12'h112,
                      RULE    = 12'h457,
                      TEXT    = 12'hefF,
                      MUTED   = 12'h9ac,
                      TEAL    = 12'h3ed,
                      GREEN   = 12'h6e9,
                      AMBER   = 12'hfc5,
                      RED     = 12'hf66,
                      BLUE    = 12'h68f;

    reg [1:0] pixel_div;
    reg [9:0] x, y;
    reg frame_gamepad, frame_sensor, frame_ready;
    reg [4:0] frame_buttons;
    reg [1:0] frame_state;
    reg [3:0] frame_cursor, frame_target;
    reg [7:0] frame_score, frame_seconds;
    reg [9:0] dot_x, dot_y;
    wire signed [10:0] offset_x = ($signed(stick_x) * 11'sd7) >>> 3;
    wire signed [10:0] offset_y = ($signed(stick_y) * 11'sd7) >>> 3;

    function [34:0] glyph;
        input [7:0] ch;
        begin
            case (ch)
                "0": glyph = 35'b01110_10001_10011_10101_11001_10001_01110;
                "1": glyph = 35'b00100_01100_00100_00100_00100_00100_01110;
                "2": glyph = 35'b01110_10001_00001_00010_00100_01000_11111;
                "3": glyph = 35'b11110_00001_00001_01110_00001_00001_11110;
                "4": glyph = 35'b00010_00110_01010_10010_11111_00010_00010;
                "5": glyph = 35'b11111_10000_10000_11110_00001_00001_11110;
                "6": glyph = 35'b01110_10000_10000_11110_10001_10001_01110;
                "7": glyph = 35'b11111_00001_00010_00100_01000_01000_01000;
                "8": glyph = 35'b01110_10001_10001_01110_10001_10001_01110;
                "9": glyph = 35'b01110_10001_10001_01111_00001_00001_01110;
                "A": glyph = 35'b01110_10001_10001_11111_10001_10001_10001;
                "B": glyph = 35'b11110_10001_10001_11110_10001_10001_11110;
                "C": glyph = 35'b01111_10000_10000_10000_10000_10000_01111;
                "D": glyph = 35'b11110_10001_10001_10001_10001_10001_11110;
                "E": glyph = 35'b11111_10000_10000_11110_10000_10000_11111;
                "F": glyph = 35'b11111_10000_10000_11110_10000_10000_10000;
                "G": glyph = 35'b01110_10001_10000_10111_10001_10001_01110;
                "H": glyph = 35'b10001_10001_10001_11111_10001_10001_10001;
                "I": glyph = 35'b01110_00100_00100_00100_00100_00100_01110;
                "J": glyph = 35'b00111_00010_00010_00010_00010_10010_01100;
                "K": glyph = 35'b10001_10010_10100_11000_10100_10010_10001;
                "L": glyph = 35'b10000_10000_10000_10000_10000_10000_11111;
                "M": glyph = 35'b10001_11011_10101_10101_10001_10001_10001;
                "N": glyph = 35'b10001_11001_10101_10011_10001_10001_10001;
                "O": glyph = 35'b01110_10001_10001_10001_10001_10001_01110;
                "P": glyph = 35'b11110_10001_10001_11110_10000_10000_10000;
                "Q": glyph = 35'b01110_10001_10001_10001_10101_10010_01101;
                "R": glyph = 35'b11110_10001_10001_11110_10100_10010_10001;
                "S": glyph = 35'b01111_10000_10000_01110_00001_00001_11110;
                "T": glyph = 35'b11111_00100_00100_00100_00100_00100_00100;
                "U": glyph = 35'b10001_10001_10001_10001_10001_10001_01110;
                "V": glyph = 35'b10001_10001_10001_10001_10001_01010_00100;
                "W": glyph = 35'b10001_10001_10001_10101_10101_11011_10001;
                "X": glyph = 35'b10001_10001_01010_00100_01010_10001_10001;
                "Y": glyph = 35'b10001_10001_01010_00100_00100_00100_00100;
                "Z": glyph = 35'b11111_00001_00010_00100_01000_10000_11111;
                default: glyph = 35'b0;
            endcase
        end
    endfunction

    function in_box;
        input [9:0] px, py, l, t, r, b;
        begin
            in_box = px >= l && px < r && py >= t && py < b;
        end
    endfunction

    function [7:0] ascii_digit;
        input [7:0] value;
        begin
            ascii_digit = "0" + value;
        end
    endfunction

    wire [23:0] score_chars = {ascii_digit(frame_score / 8'd100),
                              ascii_digit((frame_score % 8'd100) / 8'd10),
                              ascii_digit(frame_score % 8'd10)};
    wire [15:0] time_chars = {ascii_digit(frame_seconds / 8'd10),
                             ascii_digit(frame_seconds % 8'd10)};
    wire signed [10:0] stick_dx = $signed({1'b0, x}) - 11'sd193;
    wire signed [10:0] stick_dy = $signed({1'b0, y}) - 11'sd260;
    wire signed [10:0] dot_dx = $signed({1'b0, x}) - $signed({1'b0, dot_x});
    wire signed [10:0] dot_dy = $signed({1'b0, y}) - $signed({1'b0, dot_y});
    reg [21:0] stick_dist, dot_dist;
    wire [9:0] tile_x = x - 10'd64;
    wire [3:0] tile = tile_x[8:5];

    reg [9:0] label_left, label_top;
    reg [1:0] label_scale;
    reg [207:0] label_message;
    reg [4:0] label_length;
    reg [11:0] label_color;

    task select_text;
        input [9:0] px, py, left, top;
        input [1:0] scale;
        input [207:0] message;
        input [4:0] length;
        input [11:0] color;
        begin
            if (in_box(px, py, left, top, left + ({5'b0, length} << (scale + 3'd3)),
                       top + (10'd7 << scale))) begin
                label_left    = left;
                label_top     = top;
                label_scale   = scale;
                label_message = message;
                label_length  = length;
                label_color   = color;
            end
        end
    endtask

    always @* begin
        label_left    = 0;
        label_top     = 0;
        label_scale   = 0;
        label_message = 0;
        label_length  = 0;
        label_color   = TEXT;
        if (frame_gamepad) begin
            select_text(x,y,24,40,2,"TILT GAMEPAD",12,TEXT);
            select_text(x,y,42,119,1,"LEFT STICK",10,TEXT);
            select_text(x,y,393,119,1,"BUTTONS",7,TEXT);
            select_text(x,y,482,169,2,"Y",1,TEXT);
            select_text(x,y,482,320,2,"A",1,TEXT);
            select_text(x,y,415,245,2,"X",1,TEXT);
            select_text(x,y,549,245,2,"B",1,TEXT);
            select_text(x,y,472,252,0,"START",5,TEXT);
            select_text(x,y,24,443,1,"HOLD CENTER TO CALIBRATE",24,MUTED);
            select_text(x,y,445,443,1,"SW4 GAME",8,MUTED);
        end else begin
            select_text(x,y,24,40,2,"TILT CHASE",10,TEXT);
            select_text(x,y,44,120,1,"SCORE",5,MUTED);
            select_text(x,y,334,120,1,"SECONDS",7,MUTED);
            select_text(x,y,44,155,2,score_chars,3,TEAL);
            select_text(x,y,334,155,2,time_chars,2,AMBER);
            case (frame_state)
                0: select_text(x,y,64,269,1,"CENTER TO START",15,TEXT);
                1: select_text(x,y,64,269,1,"TILT TO MOVE",12,TEXT);
                2: select_text(x,y,64,269,1,"PAUSED",6,TEXT);
                3: select_text(x,y,64,269,1,"ROUND OVER",10,TEXT);
            endcase
            select_text(x,y,24,441,1,"DOWN CONFIRM",12,MUTED);
            select_text(x,y,236,441,1,"LEFT PAUSE",10,MUTED);
            select_text(x,y,420,441,1,"UP CALIBRATE",12,MUTED);
        end
        if (!frame_sensor) select_text(x,y,456,47,1,"NO SENSOR",9,RED);
        else if (!frame_ready) select_text(x,y,456,47,1,"CALIBRATE",9,AMBER);
        else select_text(x,y,456,47,1,"READY",5,GREEN);
    end

    // Select a character, then look up its pixel. These stages run while
    // the current raster position remains stable between VGA pixel enables.
    reg [7:0] text_dx;
    reg [2:0] text_dy;
    reg [4:0] text_length;
    reg [207:0] text_message;
    reg [11:0] text_color;
    reg [7:0] text_character;
    reg [2:0] glyph_x, glyph_y;
    reg text_visible, text_ink;
    wire [4:0] reverse_index = text_length - 5'd1 - text_dx[7:3];
    wire [34:0] bitmap = glyph(text_character);
    wire [5:0] glyph_index = 6'd34 - (glyph_y * 6'd5 + glyph_x);

    always @(posedge clk) begin
        case (pixel_div)
            2'd0: begin
                text_dx      <= (x - label_left) >> label_scale;
                text_dy      <= (y - label_top) >> label_scale;
                text_length  <= label_length;
                text_message <= label_message;
                text_color   <= label_color;
            end
            2'd1: begin
                text_character <= text_length != 0 ? text_message[{reverse_index, 3'b0} +: 8] : 8'd0;
                text_visible   <= text_length != 0;
                glyph_x        <= text_dx[2:0];
                glyph_y        <= text_dy;
            end
            2'd2: text_ink <= text_visible && glyph_x < 5 && glyph_y < 7 && bitmap[glyph_index];
            default: ;
        endcase
    end

    reg [11:0] scene;
    always @* begin
        scene = BG;
        if (frame_gamepad) begin
            if (in_box(x, y, 24, 105, 362, 426) || in_box(x, y, 374, 105, 616, 426))
                scene = CARD;
            if (stick_dist <= 22'd15376) scene = WELL;
            if (stick_dist <= 22'd15376 &&
                (stick_dist >= 22'd14884 || x == 193 || y == 260))
                scene = RULE;
            if (stick_dist > 22'd100 && stick_dist <= 22'd144) scene = MUTED;
            if (dot_dist <= 22'd81) scene = frame_ready ? TEAL : MUTED;

            if (in_box(x, y, 464, 155, 520, 211)) scene = frame_buttons[1] ? AMBER : RULE;
            if (in_box(x, y, 464, 306, 520, 362)) scene = frame_buttons[2] ? GREEN : RULE;
            if (in_box(x, y, 397, 231, 453, 287)) scene = frame_buttons[3] ? BLUE  : RULE;
            if (in_box(x, y, 531, 231, 587, 287)) scene = frame_buttons[4] ? RED   : RULE;
            if (in_box(x, y, 464, 231, 520, 287)) scene = frame_buttons[0] ? TEAL  : RULE;

        end else begin
            if (in_box(x,y,24,105,302,221) || in_box(x,y,314,105,616,221) ||
                in_box(x,y,24,240,616,414))
                scene = CARD;
            if (in_box(x,y,64,315,576,373) && tile_x[4:0] < 27) begin
                scene = RULE;
                if (tile == frame_target) scene = AMBER;
                if (tile == frame_cursor) begin
                    if (tile != frame_target) scene = TEAL;
                    else if (y >= 350) scene = TEAL;
                end
            end

        end

        if (in_box(x,y,443,33,616,76)) scene = CARD;
    end

    // The raster position holds for four clocks. Register the products before
    // the distance sum and emit the color together with the syncs.
    reg [21:0] stick_x2, stick_y2, dot_x2, dot_y2;
    always @(posedge clk) begin
        stick_x2 <= stick_dx * stick_dx;
        stick_y2 <= stick_dy * stick_dy;
        dot_x2   <= dot_dx * dot_dx;
        dot_y2   <= dot_dy * dot_dy;
        stick_dist <= stick_x2 + stick_y2;
        dot_dist   <= dot_x2 + dot_y2;

        if (rst) begin
            pixel_div     <= 0;
            x             <= 0;
            y             <= 0;
            hsync         <= 1;
            vsync         <= 1;
            rgb           <= 0;
            frame_gamepad <= 1;
            frame_sensor  <= 0;
            frame_ready   <= 0;
            frame_buttons <= 0;
            frame_state   <= 0;
            frame_cursor  <= 8;
            frame_target  <= 11;
            frame_score   <= 0;
            frame_seconds <= 30;
            dot_x         <= 193;
            dot_y         <= 260;
        end else begin
            pixel_div <= pixel_div + 1'b1;
            if (pixel_div == 3) begin
                hsync <= !(x >= 656 && x < 752);
                vsync <= !(y >= 490 && y < 492);
                rgb   <= (x < 640 && y < 480) ? (text_ink ? text_color : scene) : 12'b0;
                if (x == 799) begin
                    x <= 0;
                    y <= (y == 524) ? 10'd0 : y + 1'b1;
                end else x <= x + 1'b1;

                if (x == 0 && y == 480) begin
                    frame_gamepad <= gamepad_mode;
                    frame_sensor  <= sensor_valid;
                    frame_ready   <= sensor_valid && cal_ready;
                    frame_buttons <= buttons;
                    frame_state   <= game_state;
                    frame_cursor  <= cursor_pos;
                    frame_target  <= target_pos;
                    frame_score   <= score;
                    frame_seconds <= rem_sec;
                    dot_x <= (sensor_valid && cal_ready) ? 11'sd193 + offset_x : 10'd193;
                    dot_y <= (sensor_valid && cal_ready) ? 11'sd260 - offset_y : 10'd260;
                end
            end
        end
    end
endmodule
