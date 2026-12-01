`timescale 1ns / 1ps

// Check the FPGA-to-ESP32 UART using the actual top-level transmitter.
module tb_gamepad_hid_route;
    reg clk = 0;
    always #5 clk = ~clk;

    reg reset_n = 0;
    reg [15:0] switches = 16'h4000;
    wire jb_tx;
    wire [7:0] rx_byte;
    wire rx_valid;

    game_top dut (
        .CLK100MHZ(clk), .CPU_RESETN(reset_n), .SW(switches),
        .BTNC(1'b0), .BTNU(1'b0), .BTND(1'b0), .BTNL(1'b0), .BTNR(1'b0),
        .UART_TXD_IN(1'b1), .ACL_MISO(1'b0), .JB_TXD(1'b1), .JB_HOST_CTS(1'b1),
        .JB_PIN7(1'b1), .JB_STATUS(1'b1), .JB_RXD(jb_tx)
    );

    uart_rx monitor (
        .clk(clk), .rst(!reset_n), .rxd(jb_tx), .rx_data(rx_byte), .rx_valid(rx_valid)
    );

    reg [7:0] frame [0:19];
    integer received = 0;
    always @(posedge clk) begin
        if (rx_valid) begin
            if (received < 20) frame[received] <= rx_byte;
            received <= received + 1;
        end
    end

    task schedule_report;
        begin
            repeat (20) begin
                @(negedge clk); force dut.ms_tick = 1'b1;
                @(negedge clk); force dut.ms_tick = 1'b0;
            end
        end
    endtask

    initial begin
        repeat (6) @(negedge clk);
        reset_n = 1;
        repeat (6) @(negedge clk);
        force dut.ms_tick = 1'b0;
        force dut.sensor_valid = 1'b1;
        force dut.cal_ready = 1'b1;
        force dut.rel_roll_cdeg = 16'sd2500;
        force dut.rel_pitch_cdeg = -16'sd2500;
        force dut.btnd_lvl = 1'b1;
        force dut.filt_roll_valid = 1'b1;
        @(negedge clk); force dut.filt_roll_valid = 1'b0;
        repeat (32) @(negedge clk);
        schedule_report;
        repeat (180000) @(negedge clk);

        if (received != 20 || frame[0] !== 8'ha5 || frame[1] !== 8'h5a ||
            frame[3] !== 8'h31 || frame[5] !== 8'd12)
            $fatal(1,"ESP32 UART did not receive its gamepad frame, count=%d",received);
        if (frame[12] !== 8'd89 || frame[13] !== 8'ha7 || frame[15] !== 8'he4)
            $fatal(1,"Incorrect HID axes/buttons: %h %h %h",frame[12],frame[13],frame[15]);

        switches = 0;
        schedule_report;
        repeat (180000) @(negedge clk);
        if (received != 20) $fatal(1,"Legacy BLE sent frames while disconnected");
        $display("FPGA_HID_UART_TEST_PASSED");
        $finish;
    end
endmodule
