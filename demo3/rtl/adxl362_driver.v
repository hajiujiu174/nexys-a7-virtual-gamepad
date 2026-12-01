`timescale 1ns / 1ps
// On-board ADXL362 Accelerometer Driver (SPI Mode 0, 1 MHz, 100 Hz polling)
module adxl362_driver #(
    parameter integer SYS_CLK_HZ = 100_000_000
) (
    input  wire               clk,
    input  wire               rst,
    output wire               cs_n,
    output wire               sclk,
    output wire               mosi,
    input  wire               miso,
    output reg  [7:0]         devid_ad,
    output reg  [7:0]         devid_mst,
    output reg  [7:0]         partid,
    output reg                id_ok,
    output reg  signed [15:0] ax,
    output reg  signed [15:0] ay,
    output reg  signed [15:0] az,
    output reg                sample_valid, // 1-cycle pulse on new XYZ sample
    output reg  [31:0]        sample_cnt
);
    localparam integer WAIT_10MS = SYS_CLK_HZ / 100;     // 10 ms (100 Hz)
    localparam integer WAIT_50MS = SYS_CLK_HZ / 20;      // 50 ms power-up / settle
    localparam integer WAIT_10US = SYS_CLK_HZ / 100_000; // 10 us inter-transaction gap

    reg        spi_start;
    reg        spi_hold;
    reg  [7:0] spi_tx;
    wire [7:0] spi_rx;
    wire       spi_busy;
    wire       spi_done;

    spi_master #(
        .CLK_DIV(50)
    ) u_spi (
        .clk     (clk),
        .rst     (rst),
        .mode3   (1'b0),
        .start   (spi_start),
        .hold_cs (spi_hold),
        .tx_data (spi_tx),
        .rx_data (spi_rx),
        .busy    (spi_busy),
        .done    (spi_done),
        .cs_n    (cs_n),
        .sclk    (sclk),
        .mosi    (mosi),
        .miso    (miso)
    );

    localparam [3:0] S_BOOT_WAIT = 4'd0,
                     S_READ_ID   = 4'd1,
                     S_GAP1      = 4'd2,
                     S_CFG_FILT  = 4'd3,
                     S_GAP2      = 4'd4,
                     S_CFG_PWR   = 4'd5,
                     S_SETTLE    = 4'd6,
                     S_POLL_WAIT = 4'd7,
                     S_READ_XYZ  = 4'd8;

    reg [3:0]  state;
    reg [3:0]  byte_idx;
    reg        in_flight;
    reg [23:0] timer;
    reg [7:0]  buf_b [0:5];

    always @(posedge clk) begin
        if (rst) begin
            state        <= S_BOOT_WAIT;
            byte_idx     <= 4'd0;
            in_flight    <= 1'b0;
            timer        <= 24'd0;
            spi_start    <= 1'b0;
            spi_hold     <= 1'b0;
            spi_tx       <= 8'd0;
            devid_ad     <= 8'd0;
            devid_mst    <= 8'd0;
            partid       <= 8'd0;
            id_ok        <= 1'b0;
            ax           <= 16'sd0;
            ay           <= 16'sd0;
            az           <= 16'sd0;
            sample_valid <= 1'b0;
            sample_cnt   <= 32'd0;
        end else begin
            spi_start    <= 1'b0;
            sample_valid <= 1'b0;

            case (state)
                S_BOOT_WAIT: begin
                    if (timer == WAIT_50MS - 1) begin
                        timer     <= 24'd0;
                        byte_idx  <= 4'd0;
                        in_flight <= 1'b0;
                        state     <= S_READ_ID;
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                // Read 3 bytes starting at 0x00: cmd 0x0B, addr 0x00, d0, d1, d2
                S_READ_ID: begin
                    if (!in_flight) begin
                        spi_start <= 1'b1;
                        spi_hold  <= (byte_idx < 4'd4);
                        case (byte_idx)
                            4'd0: spi_tx <= 8'h0B;
                            4'd1: spi_tx <= 8'h00;
                            default: spi_tx <= 8'h00;
                        endcase
                        in_flight <= 1'b1;
                    end else if (spi_done) begin
                        in_flight <= 1'b0;
                        if (byte_idx == 4'd2) devid_ad  <= spi_rx;
                        if (byte_idx == 4'd3) devid_mst <= spi_rx;
                        if (byte_idx == 4'd4) begin
                            partid   <= spi_rx;
                            id_ok    <= (devid_ad == 8'hAD) && (devid_mst == 8'h1D) && (spi_rx == 8'hF2);
                            byte_idx <= 4'd0;
                            timer    <= 24'd0;
                            state    <= S_GAP1;
                        end else begin
                            byte_idx <= byte_idx + 4'd1;
                        end
                    end
                end

                S_GAP1: begin
                    if (timer == WAIT_10US - 1) begin
                        timer    <= 24'd0;
                        byte_idx <= 4'd0;
                        state    <= S_CFG_FILT;
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                // Write FILTER_CTL (0x2C) = 0x13 (±2g, half-bw, 100 Hz)
                S_CFG_FILT: begin
                    if (!in_flight) begin
                        spi_start <= 1'b1;
                        spi_hold  <= (byte_idx < 4'd2);
                        case (byte_idx)
                            4'd0: spi_tx <= 8'h0A;
                            4'd1: spi_tx <= 8'h2C;
                            default: spi_tx <= 8'h13;
                        endcase
                        in_flight <= 1'b1;
                    end else if (spi_done) begin
                        in_flight <= 1'b0;
                        if (byte_idx == 4'd2) begin
                            byte_idx <= 4'd0;
                            timer    <= 24'd0;
                            state    <= S_GAP2;
                        end else begin
                            byte_idx <= byte_idx + 4'd1;
                        end
                    end
                end

                S_GAP2: begin
                    if (timer == WAIT_10US - 1) begin
                        timer    <= 24'd0;
                        byte_idx <= 4'd0;
                        state    <= S_CFG_PWR;
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                // Write POWER_CTL (0x2D) = 0x02 (Measurement mode)
                S_CFG_PWR: begin
                    if (!in_flight) begin
                        spi_start <= 1'b1;
                        spi_hold  <= (byte_idx < 4'd2);
                        case (byte_idx)
                            4'd0: spi_tx <= 8'h0A;
                            4'd1: spi_tx <= 8'h2D;
                            default: spi_tx <= 8'h02;
                        endcase
                        in_flight <= 1'b1;
                    end else if (spi_done) begin
                        in_flight <= 1'b0;
                        if (byte_idx == 4'd2) begin
                            byte_idx <= 4'd0;
                            timer    <= 24'd0;
                            state    <= S_SETTLE;
                        end else begin
                            byte_idx <= byte_idx + 4'd1;
                        end
                    end
                end

                S_SETTLE: begin
                    if (timer == WAIT_50MS - 1) begin
                        timer <= 24'd0;
                        state <= S_READ_XYZ;
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                S_POLL_WAIT: begin
                    if (timer == WAIT_10MS - 1) begin
                        timer     <= 24'd0;
                        byte_idx  <= 4'd0;
                        in_flight <= 1'b0;
                        state     <= S_READ_XYZ;
                    end else begin
                        timer <= timer + 24'd1;
                    end
                end

                // Read 6 bytes from 0x0E: cmd 0x0B, addr 0x0E, XL, XH, YL, YH, ZL, ZH
                S_READ_XYZ: begin
                    if (!in_flight) begin
                        spi_start <= 1'b1;
                        spi_hold  <= (byte_idx < 4'd7);
                        case (byte_idx)
                            4'd0: spi_tx <= 8'h0B;
                            4'd1: spi_tx <= 8'h0E;
                            default: spi_tx <= 8'h00;
                        endcase
                        in_flight <= 1'b1;
                    end else if (spi_done) begin
                        in_flight <= 1'b0;
                        if (byte_idx >= 4'd2) begin
                            buf_b[byte_idx - 4'd2] <= spi_rx;
                        end
                        if (byte_idx == 4'd7) begin
                            // Sign-extend 12-bit values cleanly (upper 4 bits match bit 11 in ADXL362)
                            ax           <= $signed({{4{buf_b[1][3]}}, buf_b[1][3:0], buf_b[0]});
                            ay           <= $signed({{4{buf_b[3][3]}}, buf_b[3][3:0], buf_b[2]});
                            az           <= $signed({{4{spi_rx[3]}},   spi_rx[3:0],   buf_b[4]});
                            sample_valid <= 1'b1;
                            sample_cnt   <= sample_cnt + 32'd1;
                            byte_idx     <= 4'd0;
                            timer        <= 24'd0;
                            state        <= S_POLL_WAIT;
                        end else begin
                            byte_idx <= byte_idx + 4'd1;
                        end
                    end
                end

                default: state <= S_BOOT_WAIT;
            endcase
        end
    end
endmodule
