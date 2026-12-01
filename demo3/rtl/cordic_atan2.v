`timescale 1ns / 1ps
// 12-iteration CORDIC atan2(y_in, x_in) returning degrees in S24/F12 format (1 deg = 4096)
// Output range: [-180.0, +180.0] degrees ([-737280, +737280]).
module cordic_atan2 (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,
    input  wire signed [15:0] y_in,
    input  wire signed [15:0] x_in,
    output reg                busy,
    output reg                done,
    output reg  signed [23:0] angle_q12
);
    localparam signed [23:0] DEG_180_Q12 = 24'sd737280;  // 180 * 4096
    localparam signed [23:0] DEG_90_Q12  = 24'sd368640;  //  90 * 4096

    function signed [23:0] atan_lut;
        input [3:0] k;
        begin
            case (k)
                4'd0:  atan_lut = 24'sd184320; // 45.0000 deg
                4'd1:  atan_lut = 24'sd108811; // 26.5651 deg
                4'd2:  atan_lut = 24'sd57492;  // 14.0362 deg
                4'd3:  atan_lut = 24'sd29184;  //  7.1250 deg
                4'd4:  atan_lut = 24'sd14649;  //  3.5763 deg
                4'd5:  atan_lut = 24'sd7331;   //  1.7899 deg
                4'd6:  atan_lut = 24'sd3667;   //  0.8952 deg
                4'd7:  atan_lut = 24'sd1833;   //  0.4476 deg
                4'd8:  atan_lut = 24'sd917;    //  0.2238 deg
                4'd9:  atan_lut = 24'sd458;    //  0.1119 deg
                4'd10: atan_lut = 24'sd229;    //  0.0560 deg
                4'd11: atan_lut = 24'sd115;    //  0.0280 deg
                default: atan_lut = 24'sd0;
            endcase
        end
    endfunction

    reg signed [23:0] x_r, y_r, z_r;
    reg [3:0]         iter;

    wire signed [23:0] x_shift = x_r >>> iter;
    wire signed [23:0] y_shift = y_r >>> iter;
    wire signed [23:0] lut_val = atan_lut(iter);

    always @(posedge clk) begin
        if (rst) begin
            busy      <= 1'b0;
            done      <= 1'b0;
            angle_q12 <= 24'sd0;
            x_r       <= 24'sd0;
            y_r       <= 24'sd0;
            z_r       <= 24'sd0;
            iter      <= 4'd0;
        end else begin
            done <= 1'b0;
            if (!busy) begin
                if (start) begin
                    if (x_in == 16'sd0 && y_in == 16'sd0) begin
                        angle_q12 <= 24'sd0;
                        done      <= 1'b1;
                    end else begin
                        busy <= 1'b1;
                        iter <= 4'd0;
                        // Pre-rotate into right half-plane (x >= 0) with 4-bit precision upscale
                        if (x_in < 16'sd0) begin
                            if (y_in >= 16'sd0) begin
                                // Quadrant II: rotate -90 deg
                                x_r <= {{4{y_in[15]}}, y_in, 4'b0};
                                y_r <= -{{4{x_in[15]}}, x_in, 4'b0};
                                z_r <= DEG_90_Q12;
                            end else begin
                                // Quadrant III: rotate +90 deg
                                x_r <= -{{4{y_in[15]}}, y_in, 4'b0};
                                y_r <= {{4{x_in[15]}}, x_in, 4'b0};
                                z_r <= -DEG_90_Q12;
                            end
                        end else begin
                            x_r <= {{4{x_in[15]}}, x_in, 4'b0};
                            y_r <= {{4{y_in[15]}}, y_in, 4'b0};
                            z_r <= 24'sd0;
                        end
                    end
                end
            end else begin
                // Vectoring mode: drive y_r toward 0
                if (y_r >= 24'sd0) begin
                    x_r <= x_r + y_shift;
                    y_r <= y_r - x_shift;
                    z_r <= z_r + lut_val;
                end else begin
                    x_r <= x_r - y_shift;
                    y_r <= y_r + x_shift;
                    z_r <= z_r - lut_val;
                end

                if (iter == 4'd11) begin
                    busy      <= 1'b0;
                    done      <= 1'b1;
                    angle_q12 <= (y_r >= 24'sd0) ? (z_r + lut_val) : (z_r - lut_val);
                end else begin
                    iter <= iter + 4'd1;
                end
            end
        end
    end
endmodule
