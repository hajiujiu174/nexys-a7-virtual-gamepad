`timescale 1ns / 1ps
// Deep-Pipelined Low-Latency Tilt Filter for On-board ADXL362 (6-stage, clean 100 MHz WNS > 0)
// Smooth small changes with alpha=1/4 and follow larger changes with alpha=1/2.
module tilt_filter (
    input  wire               clk,
    input  wire               rst,
    input  wire               sample_valid,   // 100 Hz tick after CORDIC completes
    input  wire               reset_to_acc,   // pulse when calibration finishes to snap filter
    input  wire               acc_norm_ok,    // 1 if |a|^2 in reasonable range around 1g
    input  wire               inv_dir,        // invert output angle/axis sign
    input  wire signed [23:0] roll_a_q12,     // accelerometer atan2 angle (S24/F12)
    input  wire signed [23:0] roll_zero_q12,  // calibrated neutral angle (S24/F12)
    output reg  signed [23:0] rel_roll_q12,   // relative angle in S24/F12 degrees
    output reg  signed [15:0] rel_roll_cdeg,  // relative angle in 0.01 deg (i16)
    output reg  signed [7:0]  axis_s8,        // [-127, +127] mapping +-25 deg linearly
    output reg                out_valid       // 1-cycle pulse when outputs update
);
    localparam signed [24:0] DEG_180 = 25'sd737280;   //  180 * 4096
    localparam signed [24:0] DEG_360 = 25'sd1474560;  //  360 * 4096

    function signed [23:0] wrap180;
        input signed [24:0] ang;
        begin
            if (ang > DEG_180)       wrap180 = ang - DEG_360;
            else if (ang < -DEG_180) wrap180 = ang + DEG_360;
            else                     wrap180 = ang[23:0];
        end
    endfunction

    reg signed [23:0] phi_q12;
    reg v1, v2, v3, v4, v5;

    // Stage 1: latch inputs
    reg signed [23:0] s1_roll_a, s1_roll_zero;
    reg               s1_acc_ok, s1_inv_dir;

    // Stage 2: wrapped error (roll_a - phi_q12)
    reg signed [23:0] s2_err_w, s2_roll_zero;
    reg               s2_acc_ok, s2_inv_dir;

    // Stage 3: updated phi_q12 (adaptive IIR with signed rounding)
    reg signed [23:0] s3_phi_next, s3_roll_zero;
    reg               s3_inv_dir;

    // Stage 4: relative angle (phi_next - roll_zero, wrapped + optional invert)
    reg signed [23:0] s4_rel_eff;

    // Stage 5: DSP scaling products
    reg signed [23:0] s5_rel_eff;
    reg signed [31:0] s5_cdeg_prod;
    reg signed [35:0] s5_axis_prod;

    // Beyond 8 degrees of lag, close half the gap each sample. Smaller errors
    // retain the original smoothing. Round symmetrically around zero.
    wire large_step = s2_err_w > 24'sd32768 || s2_err_w < -24'sd32768;
    wire signed [23:0] slow_corr = (s2_err_w >= 24'sd0) ? ((s2_err_w + 24'sd2) >>> 2)
                                                       : ((s2_err_w + 24'sd1) >>> 2);
    wire signed [23:0] fast_corr = (s2_err_w >= 24'sd0) ? ((s2_err_w + 24'sd1) >>> 1)
                                                       : (s2_err_w >>> 1);
    wire signed [23:0] s2_corr_w = large_step ? fast_corr : slow_corr;
    wire signed [23:0] s2_phi_corr = wrap180($signed(phi_q12) + $signed(s2_corr_w));
    wire signed [23:0] s3_rel_raw  = wrap180($signed(s3_phi_next) - $signed(s3_roll_zero));
    wire signed [31:0] s5_cdeg_s   = s5_cdeg_prod >>> 10;
    wire signed [35:0] s5_axis_s   = s5_axis_prod >>> 17;

    always @(posedge clk) begin
        if (rst) begin
            phi_q12 <= 24'sd0;
            v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0; v5 <= 1'b0;
            s1_roll_a <= 24'sd0; s1_roll_zero <= 24'sd0; s1_acc_ok <= 1'b0; s1_inv_dir <= 1'b0;
            s2_err_w <= 24'sd0; s2_roll_zero <= 24'sd0; s2_acc_ok <= 1'b0; s2_inv_dir <= 1'b0;
            s3_phi_next <= 24'sd0; s3_roll_zero <= 24'sd0; s3_inv_dir <= 1'b0;
            s4_rel_eff <= 24'sd0;
            s5_rel_eff <= 24'sd0; s5_cdeg_prod <= 32'sd0; s5_axis_prod <= 36'sd0;
            rel_roll_q12  <= 24'sd0;
            rel_roll_cdeg <= 16'sd0;
            axis_s8       <= 8'sd0;
            out_valid     <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            if (reset_to_acc) begin
                phi_q12       <= roll_a_q12;
                rel_roll_q12  <= 24'sd0;
                rel_roll_cdeg <= 16'sd0;
                axis_s8       <= 8'sd0;
                v1 <= 1'b0; v2 <= 1'b0; v3 <= 1'b0; v4 <= 1'b0; v5 <= 1'b0;
            end else begin
                // Stage 1: latch inputs
                v1 <= sample_valid;
                if (sample_valid) begin
                    s1_roll_a    <= roll_a_q12;
                    s1_roll_zero <= roll_zero_q12;
                    s1_acc_ok    <= acc_norm_ok;
                    s1_inv_dir   <= inv_dir;
                end

                // Stage 2: compute wrapped error (roll_a - phi_q12)
                v2 <= v1;
                if (v1) begin
                    s2_err_w     <= wrap180($signed(s1_roll_a) - $signed(phi_q12));
                    s2_roll_zero <= s1_roll_zero;
                    s2_acc_ok    <= s1_acc_ok;
                    s2_inv_dir   <= s1_inv_dir;
                end

                // Stage 3: apply IIR smoothing & update phi_q12
                v3 <= v2;
                if (v2) begin
                    phi_q12      <= s2_acc_ok ? s2_phi_corr : phi_q12;
                    s3_phi_next  <= s2_acc_ok ? s2_phi_corr : phi_q12;
                    s3_roll_zero <= s2_roll_zero;
                    s3_inv_dir   <= s2_inv_dir;
                end

                // Stage 4: relative angle from neutral zero
                v4 <= v3;
                if (v3) begin
                    s4_rel_eff <= s3_inv_dir ? -s3_rel_raw : s3_rel_raw;
                end

                // Stage 5: DSP scaling to 0.01 deg and +-127 axis
                v5 <= v4;
                if (v4) begin
                    s5_rel_eff   <= s4_rel_eff;
                    s5_cdeg_prod <= s4_rel_eff * 32'sd25;
                    s5_axis_prod <= s4_rel_eff * 36'sd163;
                end

                // Stage 6: saturate & emit
                if (v5) begin
                    rel_roll_q12 <= s5_rel_eff;
                    if (s5_cdeg_s > 32'sd18000)       rel_roll_cdeg <= 16'sd18000;
                    else if (s5_cdeg_s < -32'sd18000) rel_roll_cdeg <= -16'sd18000;
                    else                              rel_roll_cdeg <= s5_cdeg_s[15:0];

                    if (s5_axis_s > 36'sd127)         axis_s8 <= 8'sd127;
                    else if (s5_axis_s < -36'sd127)   axis_s8 <= -8'sd127;
                    else                              axis_s8 <= s5_axis_s[7:0];

                    out_valid <= 1'b1;
                end
            end
        end
    end
endmodule
