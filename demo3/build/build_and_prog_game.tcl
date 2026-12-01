set_param general.maxThreads 8
set part xc7a100tcsg324-1
set proj_dir [file normalize [file join [file dirname [info script]] ..]]
set out_dir  [file join $proj_dir build game_out]
set build_only [expr {$argc > 0 && [lindex $argv 0] eq "build-only"}]
if {$build_only && $argc > 1} {
    set out_dir [file normalize [lindex $argv 1]]
}
file mkdir $out_dir

read_verilog [list \
    [file join $proj_dir rtl spi_master.v] \
    [file join $proj_dir rtl adxl362_driver.v] \
    [file join $proj_dir rtl i2c_master.v] \
    [file join $proj_dir rtl hygro_driver.v] \
    [file join $proj_dir rtl uart_tx.v] \
    [file join $proj_dir rtl uart_rx.v] \
    [file join $proj_dir rtl btn_debounce.v] \
    [file join $proj_dir rtl cordic_atan2.v] \
    [file join $proj_dir rtl neutral_cal.v] \
    [file join $proj_dir rtl tilt_filter.v] \
    [file join $proj_dir rtl gesture_fsm.v] \
    [file join $proj_dir rtl game_core.v] \
    [file join $proj_dir rtl local_ui.v] \
    [file join $proj_dir rtl stick_shape.v] \
    [file join $proj_dir rtl gamepad_vga.v] \
    [file join $proj_dir rtl ble_frame.v] \
    [file join $proj_dir rtl game_top.v] \
]
read_xdc [list [file join $proj_dir constraints nexys_a7_100t_game.xdc]]

synth_design -top game_top -part $part
opt_design
place_design
route_design
report_timing_summary -file [file join $out_dir timing.rpt]
report_utilization    -file [file join $out_dir utilization.rpt]
report_drc            -file [file join $out_dir drc.rpt]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set bit_file [file join $out_dir game_top.bit]
write_bitstream -force $bit_file
set build_cwd [pwd]
try {
    cd $out_dir
    write_cfgmem -force -format mcs -interface SPIx4 -size 16 \
        -loadbit {up 0x00000000 game_top.bit} -file game_top.mcs
} finally {
    cd $build_cwd
}
puts "BITSTREAM_READY"

if {$build_only} { return }

if {[catch {
    open_hw_manager
    connect_hw_server -allow_non_jtag
    open_hw_target
    set dev [lindex [get_hw_devices xc7a100t*] 0]
    current_hw_device $dev
    set_property PROGRAM.FILE [file join $out_dir game_top.bit] $dev
    program_hw_devices $dev
    puts "GAME_PROGRAMMING_DONE"
    close_hw_target
    disconnect_hw_server
    close_hw_manager
} err]} {
    puts "AUTO_PROGRAM_SKIPPED: $err"
}
