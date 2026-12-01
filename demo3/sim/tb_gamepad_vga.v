`timescale 1ns / 1ps

module tb_gamepad_vga;
    reg clk = 0;
    always #5 clk = ~clk;

    reg rst = 1;
    reg ready = 1, sample_valid = 0;
    reg gamepad_mode = 1, video_ready = 1;
    reg signed [15:0] tilt_x = 0, tilt_y = 0;
    wire signed [7:0] stick_x, stick_y;
    reg [4:0] buttons = 5'b10000;
    wire hsync, vsync;
    wire [11:0] rgb;

    stick_shape u_shape (
        .clk(clk), .rst(rst), .ready(ready), .sample_valid(sample_valid),
        .tilt_x(tilt_x), .tilt_y(tilt_y), .stick_x(stick_x), .stick_y(stick_y)
    );

    gamepad_vga u_video (
        .clk(clk), .rst(rst), .gamepad_mode(gamepad_mode),
        .sensor_valid(1'b1), .cal_ready(video_ready), .stick_x(stick_x), .stick_y(stick_y),
        .buttons(buttons), .game_state(2'd1), .cursor_pos(4'd8), .target_pos(4'd11),
        .score(8'd12), .rem_sec(8'd23), .hsync(hsync), .vsync(vsync), .rgb(rgb)
    );

    task check_axis;
        input signed [15:0] x, y;
        input signed [7:0] expected_x, expected_y;
        begin
            @(negedge clk);
            tilt_x = x;
            tilt_y = y;
            sample_valid = 1;
            @(negedge clk); sample_valid = 0;
            repeat (30) @(negedge clk);
            if (stick_x !== expected_x || stick_y !== expected_y)
                $fatal(1, "Tilt (%d,%d): got (%d,%d), expected (%d,%d)",
                       x, y, stick_x, stick_y, expected_x, expected_y);
        end
    endtask

    task capture_frame;
        input [8*32-1:0] path;
        input integer chase;
        integer file_id, px, py;
        integer hs_pixels, vs_pixels;
        begin
            @(negedge clk);
            while (!(u_video.x == 0 && u_video.y == 0 && u_video.pixel_div == 3))
                @(negedge clk);
            hs_pixels = 0;
            vs_pixels = 0;
            file_id = $fopen(path, "w");
            if (!file_id) $fatal(1,"Could not open %0s", path);
            $fdisplay(file_id, "P3\n640 480\n15");
            for (py = 0; py < 525; py = py + 1) begin
                for (px = 0; px < 800; px = px + 1) begin
                    @(negedge clk);
                    if (hsync !== (!(px >= 656 && px < 752)) ||
                        vsync !== (!(py >= 490 && py < 492)))
                        $fatal(1,"Invalid VGA sync at (%d,%d)",px,py);
                    if (!hsync) hs_pixels = hs_pixels + 1;
                    if (!vsync) vs_pixels = vs_pixels + 1;
                    if (px >= 640 || py >= 480) begin
                        if (rgb !== 0) $fatal(1,"Nonblack blanking at (%d,%d)",px,py);
                    end else begin
                        if ((^rgb) === 1'bx) $fatal(1,"Unknown RGB value at (%d,%d)",px,py);
                        $fdisplay(file_id, "%d %d %d", rgb[11:8],rgb[7:4],rgb[3:0]);
                        if (!chase && px == 545 && py == 237 && rgb !== 12'hf66)
                            $fatal(1,"B button did not highlight");
                        if (!chase && px == u_video.dot_x && py == u_video.dot_y && rgb !== 12'h3ed)
                            $fatal(1,"Stick dot not rendered at the mapped position");
                        if (chase && px == 328 && py == 325 && rgb !== 12'h3ed)
                            $fatal(1,"Chase cursor not rendered");
                        if (chase && px == 424 && py == 325 && rgb !== 12'hfc5)
                            $fatal(1,"Chase target not rendered");
                    end
                    repeat (3) @(negedge clk);
                end
            end
            $fclose(file_id);
            if (hs_pixels != 96*525 || vs_pixels != 2*800)
                $fatal(1,"VGA sync pulse count mismatch");
        end
    endtask

    initial begin
        repeat (4) @(negedge clk);
        rst = 0;
        check_axis(16'sd200, -16'sd150, 8'sd0, 8'sd0);
        check_axis(16'sd1375, 16'sd0, 8'sd63, 8'sd0);
        check_axis(16'sd2500, 16'sd0, 8'sd127, 8'sd0);
        check_axis(-16'sd2500, 16'sd0, -8'sd127, 8'sd0);
        check_axis(16'sd0, 16'sd2500, 8'sd0, 8'sd127);
        check_axis(16'sd2500, -16'sd2500, 8'sd89, -8'sd89);
        check_axis(16'sh8000, 16'sh8000, -8'sd89, -8'sd89);
        ready = 0;
        @(negedge clk);
        if (stick_x !== 0 || stick_y !== 0) $fatal(1,"Stick not cleared during invalid state");
        ready = 1;
        check_axis(16'sd1600, 16'sd1200, 8'sd78, 8'sd58);
        capture_frame("vga_gamepad.ppm", 0);
        if (u_video.dot_x !== 261 || u_video.dot_y !== 210)
            $fatal(1,"Positive axes don't move the cursor right and up");

        gamepad_mode = 0;
        video_ready = 0;
        capture_frame("vga_chase.ppm", 1);
        if (u_video.dot_x !== 193 || u_video.dot_y !== 260)
            $fatal(1,"VGA cursor not centered during calibration");
        $display("VGA_AND_STICK_TESTS_PASSED");
        $finish;
    end
endmodule
