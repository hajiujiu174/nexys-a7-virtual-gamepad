`timescale 1ns / 1ps
// Pmod HYGRO (TI HDC1080) Driver on JC (I2C addr 0x40, 100 kHz, 1 Hz polling)
module hygro_driver #(
    parameter integer SYS_CLK_HZ = 100_000_000
) (
    input  wire        clk,
    input  wire        rst,
    output wire        scl_oe,
    output wire        sda_oe,
    input  wire        scl_in,
    input  wire        sda_in,
    output reg  [15:0] mfr_id,      // expected 0x5449
    output reg  [15:0] dev_id,      // expected 0x1050
    output reg         id_ok,
    output reg  [15:0] raw_temp,    // T(C) = raw_temp / 65536 * 165 - 40
    output reg  [15:0] raw_rh,      // RH(%) = raw_rh / 65536 * 100
    output reg         data_valid,  // 1 when last measurement succeeded without NACK
    output reg         new_sample,  // 1-cycle pulse on update
    output reg  [7:0]  err_code     // 0=OK, 1=ID_NACK, 2=CFG_NACK, 3=TRIG_NACK, 4=READ_NACK
);
    localparam integer WAIT_50MS  = SYS_CLK_HZ / 20;
    localparam integer WAIT_25MS  = SYS_CLK_HZ / 40;
    localparam integer WAIT_1S    = SYS_CLK_HZ;
    localparam integer WAIT_200US = SYS_CLK_HZ / 5000;

    localparam [2:0] CMD_START   = 3'd0,
                     CMD_WRITE   = 3'd1,
                     CMD_READ    = 3'd2,
                     CMD_STOP    = 3'd3,
                     CMD_RECOVER = 3'd4;

    reg        i2c_start;
    reg  [2:0] i2c_cmd;
    reg  [7:0] i2c_tx;
    reg        i2c_rx_ack;
    wire [7:0] i2c_rx;
    wire       i2c_ack_err;
    wire       i2c_busy;
    wire       i2c_done;

    i2c_master #(
        .QTR_TICKS(250)
    ) u_i2c (
        .clk     (clk),
        .rst     (rst),
        .start   (i2c_start),
        .cmd     (i2c_cmd),
        .tx_byte (i2c_tx),
        .rx_ack  (i2c_rx_ack),
        .rx_byte (i2c_rx),
        .ack_err (i2c_ack_err),
        .busy    (i2c_busy),
        .done    (i2c_done),
        .scl_oe  (scl_oe),
        .sda_oe  (sda_oe),
        .scl_in  (scl_in),
        .sda_in  (sda_in)
    );

    localparam [4:0] S_BOOT     = 5'd0,
                     S_RECOVER  = 5'd1,
                     S_RD_MFR_W = 5'd2,
                     S_GAP_MFR  = 5'd3,
                     S_RD_MFR_R = 5'd4,
                     S_GAP_1    = 5'd5,
                     S_RD_DEV_W = 5'd6,
                     S_GAP_DEV  = 5'd7,
                     S_RD_DEV_R = 5'd8,
                     S_GAP_2    = 5'd9,
                     S_CFG_WR   = 5'd10,
                     S_GAP_3    = 5'd11,
                     S_TRIG_W   = 5'd12,
                     S_CONV_WT  = 5'd13,
                     S_READ_4B  = 5'd14,
                     S_POLL_WT  = 5'd15,
                     S_ABORT_SP = 5'd16;

    reg [4:0]  state;
    reg [4:0]  next_after_abort;
    reg [3:0]  step;
    reg        in_flight;
    reg [27:0] timer;
    reg [7:0]  b0, b1, b2;

    task issue_i2c;
        input [2:0] c;
        input [7:0] d;
        input       nack;
        begin
            i2c_start  <= 1'b1;
            i2c_cmd    <= c;
            i2c_tx     <= d;
            i2c_rx_ack <= nack;
            in_flight  <= 1'b1;
        end
    endtask

    always @(posedge clk) begin
        if (rst) begin
            state            <= S_BOOT;
            next_after_abort <= S_POLL_WT;
            step             <= 4'd0;
            in_flight        <= 1'b0;
            timer            <= 28'd0;
            i2c_start        <= 1'b0;
            i2c_cmd          <= 3'd0;
            i2c_tx           <= 8'd0;
            i2c_rx_ack       <= 1'b1;
            mfr_id           <= 16'd0;
            dev_id           <= 16'd0;
            id_ok            <= 1'b0;
            raw_temp         <= 16'd0;
            raw_rh           <= 16'd0;
            data_valid       <= 1'b0;
            new_sample       <= 1'b0;
            err_code         <= 8'd0;
            b0               <= 8'd0;
            b1               <= 8'd0;
            b2               <= 8'd0;
        end else begin
            i2c_start  <= 1'b0;
            new_sample <= 1'b0;

            case (state)
                S_BOOT: begin
                    if (timer == WAIT_50MS - 1) begin
                        timer     <= 28'd0;
                        in_flight <= 1'b0;
                        state     <= S_RECOVER;
                    end else timer <= timer + 28'd1;
                end

                S_RECOVER: begin
                    if (!in_flight) begin
                        issue_i2c(CMD_RECOVER, 8'h00, 1'b1);
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        step      <= 4'd0;
                        state     <= S_RD_MFR_W;
                    end
                end

                // Write pointer 0xFE (Manufacturer ID)
                S_RD_MFR_W: begin
                    if (!in_flight) begin
                        case (step)
                            4'd0: issue_i2c(CMD_START, 8'h00, 1'b1);
                            4'd1: issue_i2c(CMD_WRITE, 8'h80, 1'b1);
                            4'd2: issue_i2c(CMD_WRITE, 8'hFE, 1'b1);
                            default: issue_i2c(CMD_STOP, 8'h00, 1'b1);
                        endcase
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        if ((step == 4'd1 || step == 4'd2) && i2c_ack_err) begin
                            err_code         <= 8'd1;
                            next_after_abort <= S_POLL_WT;
                            state            <= S_ABORT_SP;
                        end else if (step == 4'd3) begin
                            step  <= 4'd0;
                            timer <= 28'd0;
                            state <= S_GAP_MFR;
                        end else step <= step + 4'd1;
                    end
                end

                S_GAP_MFR: begin
                    if (timer == WAIT_200US - 1) begin
                        timer <= 28'd0;
                        step  <= 4'd0;
                        state <= S_RD_MFR_R;
                    end else timer <= timer + 28'd1;
                end

                // Read 2 bytes MFR ID
                S_RD_MFR_R: begin
                    if (!in_flight) begin
                        case (step)
                            4'd0: issue_i2c(CMD_START, 8'h00, 1'b1);
                            4'd1: issue_i2c(CMD_WRITE, 8'h81, 1'b1);
                            4'd2: issue_i2c(CMD_READ,  8'h00, 1'b0); // ACK
                            4'd3: issue_i2c(CMD_READ,  8'h00, 1'b1); // NACK
                            default: issue_i2c(CMD_STOP, 8'h00, 1'b1);
                        endcase
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        if (step == 4'd1 && i2c_ack_err) begin
                            err_code         <= 8'd1;
                            next_after_abort <= S_POLL_WT;
                            state            <= S_ABORT_SP;
                        end else begin
                            if (step == 4'd2) mfr_id[15:8] <= i2c_rx;
                            if (step == 4'd3) mfr_id[7:0]  <= i2c_rx;
                            if (step == 4'd4) begin
                                step  <= 4'd0;
                                timer <= 28'd0;
                                state <= S_GAP_1;
                            end else step <= step + 4'd1;
                        end
                    end
                end

                S_GAP_1: begin
                    if (timer == WAIT_200US - 1) begin
                        timer <= 28'd0;
                        step  <= 4'd0;
                        state <= S_RD_DEV_W;
                    end else timer <= timer + 28'd1;
                end

                // Write pointer 0xFF (Device ID)
                S_RD_DEV_W: begin
                    if (!in_flight) begin
                        case (step)
                            4'd0: issue_i2c(CMD_START, 8'h00, 1'b1);
                            4'd1: issue_i2c(CMD_WRITE, 8'h80, 1'b1);
                            4'd2: issue_i2c(CMD_WRITE, 8'hFF, 1'b1);
                            default: issue_i2c(CMD_STOP, 8'h00, 1'b1);
                        endcase
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        if ((step == 4'd1 || step == 4'd2) && i2c_ack_err) begin
                            err_code         <= 8'd1;
                            next_after_abort <= S_POLL_WT;
                            state            <= S_ABORT_SP;
                        end else if (step == 4'd3) begin
                            step  <= 4'd0;
                            timer <= 28'd0;
                            state <= S_GAP_DEV;
                        end else step <= step + 4'd1;
                    end
                end

                S_GAP_DEV: begin
                    if (timer == WAIT_200US - 1) begin
                        timer <= 28'd0;
                        step  <= 4'd0;
                        state <= S_RD_DEV_R;
                    end else timer <= timer + 28'd1;
                end

                // Read 2 bytes DEV ID
                S_RD_DEV_R: begin
                    if (!in_flight) begin
                        case (step)
                            4'd0: issue_i2c(CMD_START, 8'h00, 1'b1);
                            4'd1: issue_i2c(CMD_WRITE, 8'h81, 1'b1);
                            4'd2: issue_i2c(CMD_READ,  8'h00, 1'b0);
                            4'd3: issue_i2c(CMD_READ,  8'h00, 1'b1);
                            default: issue_i2c(CMD_STOP, 8'h00, 1'b1);
                        endcase
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        if (step == 4'd1 && i2c_ack_err) begin
                            err_code         <= 8'd1;
                            next_after_abort <= S_POLL_WT;
                            state            <= S_ABORT_SP;
                        end else begin
                            if (step == 4'd2) dev_id[15:8] <= i2c_rx;
                            if (step == 4'd3) begin
                                dev_id[7:0] <= i2c_rx;
                                id_ok <= (mfr_id == 16'h5449) && ({dev_id[15:8], i2c_rx} == 16'h1050);
                            end
                            if (step == 4'd4) begin
                                step  <= 4'd0;
                                timer <= 28'd0;
                                state <= S_GAP_2;
                            end else step <= step + 4'd1;
                        end
                    end
                end

                S_GAP_2: begin
                    if (timer == WAIT_200US - 1) begin
                        timer <= 28'd0;
                        step  <= 4'd0;
                        state <= S_CFG_WR;
                    end else timer <= timer + 28'd1;
                end

                // Write Config reg 0x02 = 0x1000 (T + RH sequential, 14-bit)
                S_CFG_WR: begin
                    if (!in_flight) begin
                        case (step)
                            4'd0: issue_i2c(CMD_START, 8'h00, 1'b1);
                            4'd1: issue_i2c(CMD_WRITE, 8'h80, 1'b1);
                            4'd2: issue_i2c(CMD_WRITE, 8'h02, 1'b1);
                            4'd3: issue_i2c(CMD_WRITE, 8'h10, 1'b1);
                            4'd4: issue_i2c(CMD_WRITE, 8'h00, 1'b1);
                            default: issue_i2c(CMD_STOP, 8'h00, 1'b1);
                        endcase
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        if ((step >= 4'd1 && step <= 4'd4) && i2c_ack_err) begin
                            err_code         <= 8'd2;
                            next_after_abort <= S_POLL_WT;
                            state            <= S_ABORT_SP;
                        end else if (step == 4'd5) begin
                            step  <= 4'd0;
                            timer <= 28'd0;
                            state <= S_GAP_3;
                        end else step <= step + 4'd1;
                    end
                end

                S_GAP_3: begin
                    if (timer == WAIT_200US - 1) begin
                        timer <= 28'd0;
                        step  <= 4'd0;
                        state <= S_TRIG_W;
                    end else timer <= timer + 28'd1;
                end

                // Trigger combined T+RH measurement by writing pointer 0x00
                S_TRIG_W: begin
                    if (!in_flight) begin
                        case (step)
                            4'd0: issue_i2c(CMD_START, 8'h00, 1'b1);
                            4'd1: issue_i2c(CMD_WRITE, 8'h80, 1'b1);
                            4'd2: issue_i2c(CMD_WRITE, 8'h00, 1'b1);
                            default: issue_i2c(CMD_STOP, 8'h00, 1'b1);
                        endcase
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        if ((step == 4'd1 || step == 4'd2) && i2c_ack_err) begin
                            err_code         <= 8'd3;
                            data_valid       <= 1'b0;
                            next_after_abort <= S_POLL_WT;
                            state            <= S_ABORT_SP;
                        end else if (step == 4'd3) begin
                            step  <= 4'd0;
                            timer <= 28'd0;
                            state <= S_CONV_WT;
                        end else step <= step + 4'd1;
                    end
                end

                // Wait 25 ms for 14-bit T + 14-bit RH conversion
                S_CONV_WT: begin
                    if (timer == WAIT_25MS - 1) begin
                        timer <= 28'd0;
                        step  <= 4'd0;
                        state <= S_READ_4B;
                    end else timer <= timer + 28'd1;
                end

                // Read 4 bytes: T_MSB, T_LSB, H_MSB, H_LSB
                S_READ_4B: begin
                    if (!in_flight) begin
                        case (step)
                            4'd0: issue_i2c(CMD_START, 8'h00, 1'b1);
                            4'd1: issue_i2c(CMD_WRITE, 8'h81, 1'b1);
                            4'd2: issue_i2c(CMD_READ,  8'h00, 1'b0);
                            4'd3: issue_i2c(CMD_READ,  8'h00, 1'b0);
                            4'd4: issue_i2c(CMD_READ,  8'h00, 1'b0);
                            4'd5: issue_i2c(CMD_READ,  8'h00, 1'b1);
                            default: issue_i2c(CMD_STOP, 8'h00, 1'b1);
                        endcase
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        if (step == 4'd1 && i2c_ack_err) begin
                            err_code         <= 8'd4;
                            data_valid       <= 1'b0;
                            next_after_abort <= S_POLL_WT;
                            state            <= S_ABORT_SP;
                        end else begin
                            if (step == 4'd2) b0 <= i2c_rx;
                            if (step == 4'd3) b1 <= i2c_rx;
                            if (step == 4'd4) b2 <= i2c_rx;
                            if (step == 4'd5) begin
                                raw_temp   <= {b0, b1};
                                raw_rh     <= {b2, i2c_rx};
                                data_valid <= 1'b1;
                                err_code   <= 8'd0;
                                new_sample <= 1'b1;
                            end
                            if (step == 4'd6) begin
                                step  <= 4'd0;
                                timer <= 28'd0;
                                state <= S_POLL_WT;
                            end else step <= step + 4'd1;
                        end
                    end
                end

                // Poll every 1 second (if ID failed, retry from recovery)
                S_POLL_WT: begin
                    if (timer == WAIT_1S - 1) begin
                        timer <= 28'd0;
                        step  <= 4'd0;
                        if (id_ok) state <= S_TRIG_W;
                        else       state <= S_RECOVER;
                    end else timer <= timer + 28'd1;
                end

                S_ABORT_SP: begin
                    if (!in_flight) begin
                        issue_i2c(CMD_STOP, 8'h00, 1'b1);
                    end else if (i2c_done) begin
                        in_flight <= 1'b0;
                        step      <= 4'd0;
                        timer     <= 28'd0;
                        state     <= next_after_abort;
                    end
                end

                default: state <= S_BOOT;
            endcase
        end
    end
endmodule
