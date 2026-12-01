`timescale 1ns / 1ps

// Circular dead zone and saturation for the two calibrated centidegree axes.
// One sample takes fewer than 30 clocks. The accelerometer runs near 100 Hz.
module stick_shape (
    input  wire               clk,
    input  wire               rst,
    input  wire               ready,
    input  wire               sample_valid,
    input  wire signed [15:0] tilt_x,
    input  wire signed [15:0] tilt_y,
    output reg  signed [7:0]  stick_x,
    output reg  signed [7:0]  stick_y
);
    localparam [2:0] IDLE = 0, SQUARE = 1, SQRT = 2, SCALE = 3,
                     MULTIPLY = 4, DIVIDE = 5;
    localparam [15:0] DEAD_ZONE = 250, FULL_TILT = 2500;

    reg [2:0] state;
    reg [3:0] step;
    reg neg_x, neg_y;
    reg [15:0] abs_x, abs_y;
    reg [31:0] radicand;
    reg [15:0] radius;
    reg [17:0] root_remainder;
    reg [6:0] level;
    reg [22:0] remainder_x, remainder_y, divisor;
    reg [6:0] quotient_x, quotient_y;

    wire [31:0] square_x = abs_x * abs_x;
    wire [31:0] square_y = abs_y * abs_y;
    wire [17:0] next_pair = {root_remainder[15:0], radicand[31:30]};
    wire [17:0] trial_root = {radius, 2'b01};
    wire root_bit = next_pair >= trial_root;
    wire [15:0] outside_dead_zone = radius - DEAD_ZONE;
    // Rounded fixed-point coefficient for 127/(FULL_TILT-DEAD_ZONE).
    wire [31:0] scale_product = outside_dead_zone * 16'd3699;
    wire div_x_bit = remainder_x >= divisor;
    wire div_y_bit = remainder_y >= divisor;
    wire signed [7:0] result_x = $signed({1'b0, quotient_x[5:0], div_x_bit});
    wire signed [7:0] result_y = $signed({1'b0, quotient_y[5:0], div_y_bit});

    always @(posedge clk) begin
        if (rst || !ready) begin
            state          <= IDLE;
            step           <= 0;
            neg_x          <= 0;
            neg_y          <= 0;
            abs_x          <= 0;
            abs_y          <= 0;
            radicand       <= 0;
            radius         <= 0;
            root_remainder <= 0;
            level          <= 0;
            remainder_x    <= 0;
            remainder_y    <= 0;
            divisor        <= 0;
            quotient_x     <= 0;
            quotient_y     <= 0;
            stick_x        <= 0;
            stick_y        <= 0;
        end else begin
            case (state)
                IDLE: if (sample_valid) begin
                    neg_x <= tilt_x[15];
                    neg_y <= tilt_y[15];
                    abs_x <= tilt_x[15] ? -tilt_x : tilt_x;
                    abs_y <= tilt_y[15] ? -tilt_y : tilt_y;
                    state <= SQUARE;
                end

                SQUARE: begin
                    radicand       <= square_x + square_y;
                    radius         <= 0;
                    root_remainder <= 0;
                    step           <= 4'd15;
                    state          <= SQRT;
                end

                // Restoring square root, consuming two radicand bits each clock.
                SQRT: begin
                    radicand       <= {radicand[29:0], 2'b00};
                    radius         <= {radius[14:0], root_bit};
                    root_remainder <= root_bit ? next_pair - trial_root : next_pair;
                    step           <= step - 1'b1;
                    if (step == 0) state <= SCALE;
                end

                SCALE: begin
                    if (radius <= DEAD_ZONE) begin
                        stick_x <= 0;
                        stick_y <= 0;
                        state   <= IDLE;
                    end else begin
                        level <= radius >= FULL_TILT ? 7'd127 : scale_product[22:16];
                        state <= MULTIPLY;
                    end
                end

                MULTIPLY: begin
                    remainder_x <= abs_x * level;
                    remainder_y <= abs_y * level;
                    divisor     <= {1'b0, radius, 6'b0};
                    quotient_x  <= 0;
                    quotient_y  <= 0;
                    step        <= 4'd6;
                    state       <= DIVIDE;
                end

                // Both quotients are at most 127, so seven iterations suffice.
                DIVIDE: begin
                    if (div_x_bit) remainder_x <= remainder_x - divisor;
                    if (div_y_bit) remainder_y <= remainder_y - divisor;
                    quotient_x <= {quotient_x[5:0], div_x_bit};
                    quotient_y <= {quotient_y[5:0], div_y_bit};
                    divisor    <= divisor >> 1;
                    step       <= step - 1'b1;
                    if (step == 0) begin
                        stick_x <= neg_x ? -result_x : result_x;
                        stick_y <= neg_y ? -result_y : result_y;
                        state   <= IDLE;
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end
endmodule
