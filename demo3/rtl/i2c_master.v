`timescale 1ns / 1ps
// Byte-level Open-Drain I2C Master (100 kHz at 100 MHz system clock)
// Supports explicit START, WRITE_BYTE, READ_BYTE (with ACK/NACK), STOP, and bus recovery.
module i2c_master #(
    parameter integer QTR_TICKS = 250  // 100MHz / (4 * 100kHz) = 250
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       start,     // pulse to execute command
    input  wire [2:0] cmd,       // 0=START, 1=WRITE, 2=READ, 3=STOP, 4=RECOVER
    input  wire [7:0] tx_byte,
    input  wire       rx_ack,    // for READ: 0 = send ACK (pull low), 1 = send NACK (release high)
    output reg  [7:0] rx_byte,
    output reg        ack_err,   // for WRITE: 1 if slave NACKed (SDA high during ACK)
    output reg        busy,
    output reg        done,      // 1-cycle pulse on command completion
    output reg        scl_oe,    // 1 = drive SCL low, 0 = release high-Z
    output reg        sda_oe,    // 1 = drive SDA low, 0 = release high-Z
    input  wire       scl_in,
    input  wire       sda_in
);
    localparam [2:0] CMD_START   = 3'd0,
                     CMD_WRITE   = 3'd1,
                     CMD_READ    = 3'd2,
                     CMD_STOP    = 3'd3,
                     CMD_RECOVER = 3'd4;

    localparam [3:0] ST_IDLE     = 4'd0,
                     ST_START_1  = 4'd1,
                     ST_START_2  = 4'd2,
                     ST_START_3  = 4'd3,
                     ST_BIT_LO   = 4'd4,
                     ST_BIT_HI1  = 4'd5,
                     ST_BIT_HI2  = 4'd6,
                     ST_BIT_END  = 4'd7,
                     ST_STOP_1   = 4'd8,
                     ST_STOP_2   = 4'd9,
                     ST_STOP_3   = 4'd10,
                     ST_REC_LO   = 4'd11,
                     ST_REC_HI   = 4'd12;

    reg [3:0]  state;
    reg [15:0] cnt;
    reg [3:0]  bit_cnt;   // 0..7 data bits, 8 = ACK bit
    reg [2:0]  cmd_r;
    reg [7:0]  shift_r;
    reg        rx_ack_r;
    reg [1:0]  sda_sync;

    always @(posedge clk) begin
        if (rst) sda_sync <= 2'b11;
        else     sda_sync <= {sda_sync[0], sda_in};
    end
    wire sda_s = sda_sync[1];

    always @(posedge clk) begin
        if (rst) begin
            state    <= ST_IDLE;
            cnt      <= 16'd0;
            bit_cnt  <= 4'd0;
            cmd_r    <= 3'd0;
            shift_r  <= 8'd0;
            rx_ack_r <= 1'b1;
            rx_byte  <= 8'd0;
            ack_err  <= 1'b0;
            busy     <= 1'b0;
            done     <= 1'b0;
            scl_oe   <= 1'b0;
            sda_oe   <= 1'b0;
        end else begin
            done <= 1'b0;
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        busy     <= 1'b1;
                        cmd_r    <= cmd;
                        shift_r  <= tx_byte;
                        rx_ack_r <= rx_ack;
                        cnt      <= 16'd0;
                        bit_cnt  <= 4'd0;
                        case (cmd)
                            CMD_START: begin
                                sda_oe <= 1'b0;
                                scl_oe <= 1'b0;
                                state  <= ST_START_1;
                            end
                            CMD_WRITE, CMD_READ: begin
                                scl_oe <= 1'b1; // keep SCL low
                                if (cmd == CMD_WRITE) sda_oe <= ~tx_byte[7];
                                else                  sda_oe <= 1'b0;
                                state <= ST_BIT_LO;
                            end
                            CMD_STOP: begin
                                scl_oe <= 1'b1;
                                sda_oe <= 1'b1;
                                state  <= ST_STOP_1;
                            end
                            CMD_RECOVER: begin
                                scl_oe <= 1'b1;
                                sda_oe <= 1'b0;
                                state  <= ST_REC_LO;
                            end
                            default: begin
                                busy  <= 1'b0;
                                done  <= 1'b1;
                                state <= ST_IDLE;
                            end
                        endcase
                    end else begin
                        busy <= 1'b0;
                    end
                end

                // START: SDA high, SCL high -> SDA low -> SCL low
                ST_START_1: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt    <= 16'd0;
                        sda_oe <= 1'b1; // pull SDA low while SCL is high
                        state  <= ST_START_2;
                    end else cnt <= cnt + 16'd1;
                end
                ST_START_2: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt    <= 16'd0;
                        scl_oe <= 1'b1; // pull SCL low
                        state  <= ST_START_3;
                    end else cnt <= cnt + 16'd1;
                end
                ST_START_3: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt   <= 16'd0;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end else cnt <= cnt + 16'd1;
                end

                // 8 data bits + 1 ACK bit
                ST_BIT_LO: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt    <= 16'd0;
                        scl_oe <= 1'b0; // release SCL high
                        state  <= ST_BIT_HI1;
                    end else cnt <= cnt + 16'd1;
                end
                ST_BIT_HI1: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt <= 16'd0;
                        // Sample at middle of SCL high
                        if (cmd_r == CMD_WRITE) begin
                            if (bit_cnt == 4'd8) ack_err <= sda_s;
                        end else begin
                            if (bit_cnt < 4'd8) shift_r <= {shift_r[6:0], sda_s};
                        end
                        state <= ST_BIT_HI2;
                    end else cnt <= cnt + 16'd1;
                end
                ST_BIT_HI2: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt    <= 16'd0;
                        scl_oe <= 1'b1; // pull SCL low
                        state  <= ST_BIT_END;
                    end else cnt <= cnt + 16'd1;
                end
                ST_BIT_END: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt <= 16'd0;
                        if (bit_cnt == 4'd8) begin
                            if (cmd_r == CMD_READ) rx_byte <= shift_r;
                            sda_oe <= 1'b0;
                            busy   <= 1'b0;
                            done   <= 1'b1;
                            state  <= ST_IDLE;
                        end else begin
                            bit_cnt <= bit_cnt + 4'd1;
                            if (cmd_r == CMD_WRITE) begin
                                if (bit_cnt == 4'd7) begin
                                    sda_oe <= 1'b0; // release SDA for slave ACK
                                end else begin
                                    shift_r <= {shift_r[6:0], 1'b0};
                                    sda_oe  <= ~shift_r[6];
                                end
                            end else begin
                                if (bit_cnt == 4'd7) begin
                                    sda_oe <= ~rx_ack_r; // drive master ACK/NACK
                                end else begin
                                    sda_oe <= 1'b0;
                                end
                            end
                            state <= ST_BIT_LO;
                        end
                    end else cnt <= cnt + 16'd1;
                end

                // STOP: SCL low, SDA low -> SCL high -> SDA high
                ST_STOP_1: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt    <= 16'd0;
                        scl_oe <= 1'b0; // release SCL high
                        state  <= ST_STOP_2;
                    end else cnt <= cnt + 16'd1;
                end
                ST_STOP_2: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt    <= 16'd0;
                        sda_oe <= 1'b0; // release SDA high while SCL high
                        state  <= ST_STOP_3;
                    end else cnt <= cnt + 16'd1;
                end
                ST_STOP_3: begin
                    if (cnt == QTR_TICKS - 1) begin
                        cnt   <= 16'd0;
                        busy  <= 1'b0;
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end else cnt <= cnt + 16'd1;
                end

                // 9-pulse bus recovery
                ST_REC_LO: begin
                    if (cnt == (QTR_TICKS * 2) - 1) begin
                        cnt    <= 16'd0;
                        scl_oe <= 1'b0;
                        state  <= ST_REC_HI;
                    end else cnt <= cnt + 16'd1;
                end
                ST_REC_HI: begin
                    if (cnt == (QTR_TICKS * 2) - 1) begin
                        cnt <= 16'd0;
                        if (bit_cnt == 4'd8) begin
                            busy  <= 1'b0;
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            bit_cnt <= bit_cnt + 4'd1;
                            scl_oe  <= 1'b1;
                            state   <= ST_REC_LO;
                        end
                    end else cnt <= cnt + 16'd1;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
