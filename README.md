# Nexys A7 体感虚拟摇杆

用 Nexys A7-100T 的板载 ADXL362 和五向键模拟双轴摇杆与五个按钮。FPGA 负责采样、校准和滤波，`SW4=OFF` 进入摇杆模式。

- **脱机 VGA**。接独立电源和 VGA，保持 `SW14`、`SW15` 为 OFF，静置归中后倾斜板子。FPGA 直接显示摇杆和按键，无需运行电脑程序。
- **Windows 虚拟 Xbox 360 手柄**。Pmod BLE 插在 JB，启动 Windows 端桥接。USB 串口可用来联调。
- **可选 ESP32-S3 蓝牙 HID**。ESP32-S3 将 FPGA 算好的轴值与按键上报为通用 BLE 手柄，Windows 配对和目标游戏兼容性仍待实测。

## 使用与构建

1. 在 [Releases](https://github.com/hajiujiu174/nexys-a7-virtual-gamepad/releases/latest) 下载固件包，解压到仓库根目录。`.bit` 用于 JTAG 临时加载，`.mcs` 用于板载 QSPI 启动。接线和开关见 [脱机验收与蓝牙直连](demo3/脱机验收与蓝牙直连.md)。
2. Windows 桥接依赖 Python、ViGEmBus 和 `demo3/host/requirements.txt` 中的库。安装所需依赖后，从仓库根目录运行 `python demo3/host/ble_gamepad_bridge.py --mode ble`。USB 联调用 `--mode serial --port COM11`，端口号按设备管理器修改。
3. 从仓库根目录用 Vivado 2024.2 构建。`vivado -mode batch -source demo3/build/build_and_prog_game.tcl -tclargs build-only demo3/build/gamepad_vga/final`。ESP32-S3 工程在 `demo3/esp32s3_hid`，所用工具链为 ESP-IDF 6.1。

## 验证记录

Nexys A7-100T 已通过 JTAG 加载并用 USB 读取摇杆，约 50 Hz，CRC 错误为零。VGA、摇杆算法和 FPGA 到 ESP32-S3 的 UART 通路已通过仿真，100 MHz 布线时序已通过。实际 VGA 屏幕显示、板载 QSPI 冷启动和 ESP32-S3 与 Windows 的直接配对仍待实测。
