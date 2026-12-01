`timescale 1ns / 1ps
// Scheme 3 + Wireless Gamepad Binary Telemetry & Command Protocol Engine
// Frame: [A5 5A] [01] [TYPE] [SEQ8] [LEN8] [PAYLOAD (0..12B)] [CRC16_LO] [CRC16_HI]
// Types:
//   0x30: Chase-Light Game Snapshot (LEN=12, 25 Hz in game mode / 2 Hz in gamepad mode)
//   0x31: Dual-Axis Wireless Gamepad Control Frame (LEN=12, 50 Hz in gamepad mode / 25 Hz in game mode)
//   0x50: Pmod HYGRO Environment Frame (LEN=5, 1 Hz)
//   0x40 -> 0x41: Command Request & ACK (LEN=2)
module ble_frame (
    input  wire               clk,
    input  wire               rst,
    input  wire               ms_tick,
    input  wire               gp_mode,          // SW[4]: 1=50Hz Gamepad priority, 0=Chase-Light Game mode
    input  wire               gp_frame_en,      // 1=enable 0x31 frames
    // Game & Roll snapshot inputs (0x30)
    input  wire [15:0]        t_ms,
    input  wire signed [15:0] rel_roll_cdeg,
    input  wire signed [7:0]  axis_s8,
    input  wire [15:0]        event_id,
    input  wire [7:0]         status_byte,
    input  wire [3:0]         cursor_pos,
    input  wire [3:0]         target_pos,
    input  wire [7:0]         score,
    input  wire [7:0]         rem_sec,
    // Dual-axis Gamepad inputs (0x31)
    input  wire [15:0]        gp_t_ms,
    input  wire signed [15:0] rel_pitch_cdeg,
    input  wire signed [7:0]  axis_y_s8,
    input  wire signed [7:0]  gz_half_s8,
    input  wire [7:0]         btn_mask,
    // HYGRO environment inputs (0x50)
    input  wire [15:0]        hygro_raw_t,
    input  wire [15:0]        hygro_raw_rh,
    input  wire               hygro_valid,
    input  wire               hygro_new_sample,
    // BLE link status & RX byte stream
    input  wire               ble_connected,
    input  wire [7:0]         rx_byte,
    input  wire               rx_valid,
    // Output byte stream to UART transmitters
    input  wire               tx_busy,
    output reg                tx_start,
    output reg  [7:0]         tx_byte,
    output reg                client_debug_mode
);
    // CRC-16/CCITT-FALSE byte update
    function [15:0] crc16_step;
        input [15:0] crc_in;
        input [7:0]  d;
        integer i;
        reg [15:0] c;
        begin
            c = crc_in ^ {d, 8'h00};
            for (i = 0; i < 8; i = i + 1) begin
                if (c[15]) c = {c[14:0], 1'b0} ^ 16'h1021;
                else       c = {c[14:0], 1'b0};
            end
            crc16_step = c;
        end
    endfunction

    // Registered HDC1080 conversion to 0.01 C (signed i16) and 0.01 %RH (u16)
    reg [31:0]        t_scaled_r, rh_scaled_r;
    reg signed [15:0] temp_c100;
    reg [15:0]        rh_c100;
    always @(posedge clk) begin
        if (rst) begin
            t_scaled_r  <= 32'd0;
            rh_scaled_r <= 32'd0;
            temp_c100   <= 16'sd0;
            rh_c100     <= 16'd0;
        end else begin
            t_scaled_r  <= hygro_raw_t * 32'd16500;
            rh_scaled_r <= hygro_raw_rh * 32'd10000;
            temp_c100   <= $signed(t_scaled_r[31:16]) - 16'sd4000;
            rh_c100     <= rh_scaled_r[31:16];
        end
    end

    // ---- RX Command Parser (TYPE=0x40, LEN=2: cmd, param) ----
    localparam [3:0] RX_H0   = 4'd0,
                     RX_H1   = 4'd1,
                     RX_VER  = 4'd2,
                     RX_TYPE = 4'd3,
                     RX_SEQ  = 4'd4,
                     RX_LEN  = 4'd5,
                     RX_PAY  = 4'd6,
                     RX_CRCL = 4'd7,
                     RX_CRCH = 4'd8;

    reg [3:0]  rx_state;
    reg [7:0]  rx_type, rx_seq, rx_len;
    reg [3:0]  rx_pidx;
    reg [7:0]  rx_pay0, rx_pay1;
    reg [15:0] rx_crc;
    reg [7:0]  rx_crc_lo;

    reg        ack_pending;
    reg [7:0]  ack_req_seq;
    reg [7:0]  ack_status;
    reg        push_now;
    reg        tx_ack_taken;

    always @(posedge clk) begin
        if (rst) begin
            rx_state          <= RX_H0;
            rx_type           <= 8'd0;
            rx_seq            <= 8'd0;
            rx_len            <= 8'd0;
            rx_pidx           <= 4'd0;
            rx_pay0           <= 8'd0;
            rx_pay1           <= 8'd0;
            rx_crc            <= 16'hFFFF;
            rx_crc_lo         <= 8'd0;
            ack_pending       <= 1'b0;
            ack_req_seq       <= 8'd0;
            ack_status        <= 8'd0;
            push_now          <= 1'b0;
            client_debug_mode <= 1'b0;
        end else begin
            push_now <= 1'b0;
            if (tx_ack_taken) ack_pending <= 1'b0;

            if (rx_valid) begin
                case (rx_state)
                    RX_H0: begin
                        if (rx_byte == 8'hA5) rx_state <= RX_H1;
                    end
                    RX_H1: begin
                        if (rx_byte == 8'h5A)      rx_state <= RX_VER;
                        else if (rx_byte == 8'hA5) rx_state <= RX_H1;
                        else                       rx_state <= RX_H0;
                    end
                    RX_VER: begin
                        if (rx_byte == 8'h01) begin
                            rx_crc   <= crc16_step(16'hFFFF, 8'h01);
                            rx_state <= RX_TYPE;
                        end else begin
                            rx_state <= (rx_byte == 8'hA5) ? RX_H1 : RX_H0;
                        end
                    end
                    RX_TYPE: begin
                        rx_type  <= rx_byte;
                        rx_crc   <= crc16_step(rx_crc, rx_byte);
                        rx_state <= RX_SEQ;
                    end
                    RX_SEQ: begin
                        rx_seq   <= rx_byte;
                        rx_crc   <= crc16_step(rx_crc, rx_byte);
                        rx_state <= RX_LEN;
                    end
                    RX_LEN: begin
                        rx_len  <= rx_byte;
                        rx_crc  <= crc16_step(rx_crc, rx_byte);
                        rx_pidx <= 4'd0;
                        if (rx_byte > 8'd12)       rx_state <= RX_H0;
                        else if (rx_byte == 8'd0)  rx_state <= RX_CRCL;
                        else                       rx_state <= RX_PAY;
                    end
                    RX_PAY: begin
                        rx_crc <= crc16_step(rx_crc, rx_byte);
                        if (rx_pidx == 4'd0) rx_pay0 <= rx_byte;
                        if (rx_pidx == 4'd1) rx_pay1 <= rx_byte;
                        if ({4'd0, rx_pidx} + 8'd1 >= rx_len) rx_state <= RX_CRCL;
                        else rx_pidx <= rx_pidx + 4'd1;
                    end
                    RX_CRCL: begin
                        rx_crc_lo <= rx_byte;
                        rx_state  <= RX_CRCH;
                    end
                    RX_CRCH: begin
                        rx_state <= RX_H0;
                        if ({rx_byte, rx_crc_lo} == rx_crc) begin
                            if (rx_type == 8'h40 && rx_len == 8'd2) begin
                                ack_req_seq <= rx_seq;
                                ack_pending <= 1'b1;
                                if (rx_pay0 == 8'h01) begin
                                    ack_status <= 8'd0;
                                    push_now   <= 1'b1;
                                end else if (rx_pay0 == 8'h02) begin
                                    if (rx_pay1 <= 8'd1) begin
                                        client_debug_mode <= rx_pay1[0];
                                        ack_status        <= 8'd0;
                                    end else begin
                                        ack_status <= 8'd2;
                                    end
                                end else begin
                                    ack_status <= 8'd1;
                                end
                            end
                        end
                    end
                    default: rx_state <= RX_H0;
                endcase
            end
        end
    end

    // ---- TX Scheduler & Frame Serializer ----
    // Priority: 1) ACK (0x41), 2) Gamepad (0x31), 3) Game Snapshot (0x30), 4) HYGRO (0x50)
    reg [8:0]  snap_ms_cnt;
    reg [5:0]  gp_ms_cnt;
    reg        snap_pending;
    reg        gp_pending;
    reg        hygro_pending;
    reg [7:0]  seq_30, seq_31, seq_41, seq_50;

    reg [4:0]  tx_len_total;
    reg [4:0]  tx_idx;
    reg [7:0]  fbuf [0:19];
    reg [15:0] tx_crc;
    reg [4:0]  crc_idx;
    reg [1:0]  tx_phase; // 0=IDLE, 1=CALC_CRC, 2=SEND

    wire [8:0] snap_period = gp_mode ? 9'd499 : 9'd39; // 2 Hz in GP mode, 25 Hz in Game mode
    wire [5:0] gp_period   = gp_mode ? 6'd19  : 6'd39; // 50 Hz in GP mode, 25 Hz in Game mode

    always @(posedge clk) begin
        if (rst) begin
            snap_ms_cnt   <= 9'd0;
            gp_ms_cnt     <= 6'd0;
            snap_pending  <= 1'b0;
            gp_pending    <= 1'b0;
            hygro_pending <= 1'b0;
            seq_30        <= 8'd0;
            seq_31        <= 8'd0;
            seq_41        <= 8'd0;
            seq_50        <= 8'd0;
            tx_ack_taken  <= 1'b0;
            tx_len_total  <= 5'd0;
            tx_idx        <= 5'd0;
            tx_crc        <= 16'hFFFF;
            crc_idx       <= 5'd0;
            tx_phase      <= 2'd0;
            tx_start      <= 1'b0;
            tx_byte       <= 8'd0;
        end else begin
            tx_start     <= 1'b0;
            tx_ack_taken <= 1'b0;

            if (ms_tick) begin
                // 0x30 timer
                if (snap_ms_cnt >= snap_period) begin
                    snap_ms_cnt  <= 9'd0;
                    snap_pending <= 1'b1;
                end else begin
                    snap_ms_cnt <= snap_ms_cnt + 9'd1;
                end

                // 0x31 timer
                if (gp_frame_en) begin
                    if (gp_ms_cnt >= gp_period) begin
                        gp_ms_cnt  <= 6'd0;
                        gp_pending <= 1'b1;
                    end else begin
                        gp_ms_cnt <= gp_ms_cnt + 6'd1;
                    end
                end else begin
                    gp_ms_cnt  <= 6'd0;
                    gp_pending <= 1'b0;
                end
            end

            if (push_now) begin
                snap_pending <= 1'b1;
                if (gp_frame_en) gp_pending <= 1'b1;
            end
            if (hygro_new_sample) hygro_pending <= 1'b1;

            case (tx_phase)
                2'd0: begin
                    if (ack_pending) begin
                        tx_ack_taken <= 1'b1;
                        seq_41       <= seq_41 + 8'd1;
                        fbuf[0]  <= 8'hA5;
                        fbuf[1]  <= 8'h5A;
                        fbuf[2]  <= 8'h01;
                        fbuf[3]  <= 8'h41;
                        fbuf[4]  <= seq_41 + 8'd1;
                        fbuf[5]  <= 8'd2;
                        fbuf[6]  <= ack_req_seq;
                        fbuf[7]  <= ack_status;
                        tx_len_total <= 5'd10;
                        tx_crc   <= 16'hFFFF;
                        crc_idx  <= 5'd2;
                        tx_phase <= 2'd1;
                    end else if (gp_pending && gp_frame_en) begin
                        gp_pending <= 1'b0;
                        seq_31     <= seq_31 + 8'd1;
                        fbuf[0]  <= 8'hA5;
                        fbuf[1]  <= 8'h5A;
                        fbuf[2]  <= 8'h01;
                        fbuf[3]  <= 8'h31;
                        fbuf[4]  <= seq_31 + 8'd1;
                        fbuf[5]  <= 8'd12;
                        fbuf[6]  <= gp_t_ms[7:0];
                        fbuf[7]  <= gp_t_ms[15:8];
                        fbuf[8]  <= rel_roll_cdeg[7:0];
                        fbuf[9]  <= rel_roll_cdeg[15:8];
                        fbuf[10] <= rel_pitch_cdeg[7:0];
                        fbuf[11] <= rel_pitch_cdeg[15:8];
                        fbuf[12] <= axis_s8;
                        fbuf[13] <= axis_y_s8;
                        fbuf[14] <= gz_half_s8;
                        fbuf[15] <= btn_mask;
                        fbuf[16] <= event_id[7:0];
                        fbuf[17] <= event_id[15:8];
                        tx_len_total <= 5'd20;
                        tx_crc   <= 16'hFFFF;
                        crc_idx  <= 5'd2;
                        tx_phase <= 2'd1;
                    end else if (snap_pending) begin
                        snap_pending <= 1'b0;
                        seq_30       <= seq_30 + 8'd1;
                        fbuf[0]  <= 8'hA5;
                        fbuf[1]  <= 8'h5A;
                        fbuf[2]  <= 8'h01;
                        fbuf[3]  <= 8'h30;
                        fbuf[4]  <= seq_30 + 8'd1;
                        fbuf[5]  <= 8'd12;
                        fbuf[6]  <= t_ms[7:0];
                        fbuf[7]  <= t_ms[15:8];
                        fbuf[8]  <= rel_roll_cdeg[7:0];
                        fbuf[9]  <= rel_roll_cdeg[15:8];
                        fbuf[10] <= axis_s8;
                        fbuf[11] <= event_id[7:0];
                        fbuf[12] <= event_id[15:8];
                        fbuf[13] <= status_byte;
                        fbuf[14] <= {4'd0, cursor_pos};
                        fbuf[15] <= {4'd0, target_pos};
                        fbuf[16] <= score;
                        fbuf[17] <= rem_sec;
                        tx_len_total <= 5'd20;
                        tx_crc   <= 16'hFFFF;
                        crc_idx  <= 5'd2;
                        tx_phase <= 2'd1;
                    end else if (hygro_pending) begin
                        hygro_pending <= 1'b0;
                        seq_50        <= seq_50 + 8'd1;
                        fbuf[0]  <= 8'hA5;
                        fbuf[1]  <= 8'h5A;
                        fbuf[2]  <= 8'h01;
                        fbuf[3]  <= 8'h50;
                        fbuf[4]  <= seq_50 + 8'd1;
                        fbuf[5]  <= 8'd5;
                        fbuf[6]  <= temp_c100[7:0];
                        fbuf[7]  <= temp_c100[15:8];
                        fbuf[8]  <= rh_c100[7:0];
                        fbuf[9]  <= rh_c100[15:8];
                        fbuf[10] <= {7'd0, hygro_valid};
                        tx_len_total <= 5'd13;
                        tx_crc   <= 16'hFFFF;
                        crc_idx  <= 5'd2;
                        tx_phase <= 2'd1;
                    end
                end

                2'd1: begin
                    if (crc_idx == tx_len_total - 5'd2) begin
                        fbuf[tx_len_total - 5'd2] <= tx_crc[7:0];
                        fbuf[tx_len_total - 5'd1] <= tx_crc[15:8];
                        tx_idx   <= 5'd0;
                        tx_phase <= 2'd2;
                    end else begin
                        tx_crc  <= crc16_step(tx_crc, fbuf[crc_idx]);
                        crc_idx <= crc_idx + 5'd1;
                    end
                end

                2'd2: begin
                    if (!tx_busy && !tx_start) begin
                        tx_byte  <= fbuf[tx_idx];
                        tx_start <= 1'b1;
                        if (tx_idx == tx_len_total - 5'd1) begin
                            tx_phase <= 2'd0;
                        end else begin
                            tx_idx <= tx_idx + 5'd1;
                        end
                    end
                end

                default: tx_phase <= 2'd0;
            endcase
        end
    end
endmodule
