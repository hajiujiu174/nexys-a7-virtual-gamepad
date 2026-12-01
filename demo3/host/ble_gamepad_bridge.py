import argparse
import asyncio
import math
import os
import struct
import sys
import threading
import time
from dataclasses import dataclass, field

# Load bundled pure-Python vgamepad + ViGEmClient.dll
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
VENDOR_DIR = os.path.join(SCRIPT_DIR, "vendor")
if os.path.isdir(VENDOR_DIR) and VENDOR_DIR not in sys.path:
    sys.path.insert(0, VENDOR_DIR)

import pygame
import serial
from bleak import BleakClient, BleakScanner
import vgamepad as vg

# Microchip RN4871 Transparent UART GATT UUIDs
BLE_NOTIFY_UUID = "49535343-1e4d-4bd9-ba61-23c647249616"
BLE_WRITE_UUID = "49535343-8841-43f4-a8d4-ecbe34729bb3"
BLE_TARGET_NAME_PREFIX = "PmodBLE"
BLE_DEFAULT_MAC = "44:B7:D0:2C:D4:9B"
STICK_TIMEOUT = 0.25
DEADZONE_DEG = 2.5
CENTER_SAMPLES = 12
CENTER_WINDOW_DEG = 2.0


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) & 0xFFFF) if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def build_cmd_frame(seq: int, cmd: int, param: int = 0) -> bytes:
    body = bytes([0x01, 0x40, seq & 0xFF, 0x02, cmd & 0xFF, param & 0xFF])
    crc = crc16_ccitt_false(body)
    return b"\xA5\x5A" + body + struct.pack("<H", crc)


def shape_axis(deg: float, full_deg: float, deadzone_deg: float = DEADZONE_DEG, gamma: float = 1.2) -> float:
    ad = abs(deg)
    if ad <= deadzone_deg:
        return 0.0
    span = max(5.0, full_deg - deadzone_deg)
    norm = min(1.0, (ad - deadzone_deg) / span)
    curved = norm ** gamma
    return curved if deg >= 0.0 else -curved


def shape_stick(x_deg: float, y_deg: float, full_deg: float) -> tuple[float, float]:
    magnitude = math.hypot(x_deg, y_deg)
    if magnitude <= DEADZONE_DEG:
        return 0.0, 0.0
    strength = shape_axis(magnitude, full_deg)
    return strength * (x_deg / magnitude), strength * (y_deg / magnitude)


@dataclass
class GamepadTelemetry:
    lock: threading.Lock = field(default_factory=threading.Lock)
    link_mode: str = "CONNECTING"
    link_detail: str = "正在搜索 PmodBLE-D49B..."
    connected: bool = False
    last_rx_time: float = 0.0
    # 0x31 Dual-axis Gamepad Frame
    gp_t_ms: int = 0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    lx_raw: int = 0
    ly_raw: int = 0
    btn_mask: int = 0
    event_id: int = 0
    # 0x50 HYGRO
    temp_c: float = 0.0
    rh_pct: float = 0.0
    hygro_valid: bool = False
    # Stats
    pkt_31_cnt: int = 0
    crc_err_cnt: int = 0
    rx_timestamps: list = field(default_factory=list)
    hz_est: float = 0.0


class FrameParser:
    def __init__(self, state: GamepadTelemetry):
        self.buf = bytearray()
        self.state = state

    def reset_session(self):
        self.buf.clear()

    def feed(self, data: bytes):
        self.buf.extend(data)
        now = time.monotonic()
        while True:
            idx = self.buf.find(b"\xA5\x5A")
            if idx < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < 6:
                break
            ver, ftype, seq, flen = self.buf[2], self.buf[3], self.buf[4], self.buf[5]
            if ver != 0x01 or flen > 12:
                del self.buf[:2]
                continue
            total = 6 + flen + 2
            if len(self.buf) < total:
                break
            raw = bytes(self.buf[:total])
            if crc16_ccitt_false(raw[2:-2]) != struct.unpack("<H", raw[-2:])[0]:
                with self.state.lock:
                    self.state.crc_err_cnt += 1
                del self.buf[:2]
                continue
            pay = raw[6:-2]
            del self.buf[:total]
            self._handle(ftype, pay, now)

    def _handle(self, ftype: int, pay: bytes, now: float):
        with self.state.lock:
            if ftype == 0x31 and len(pay) == 12:
                gp_t, roll_cd, pitch_cd, lx, ly, _aux, bmask, ev_id = struct.unpack("<HhhbbbBH", pay)
                self.state.last_rx_time = now
                self.state.pkt_31_cnt += 1
                self.state.gp_t_ms = gp_t
                self.state.roll_deg = roll_cd / 100.0
                self.state.pitch_deg = pitch_cd / 100.0
                self.state.lx_raw = lx
                self.state.ly_raw = ly
                self.state.btn_mask = bmask
                self.state.event_id = ev_id

                self.state.rx_timestamps.append(now)
                cutoff = now - 1.0
                while self.state.rx_timestamps and self.state.rx_timestamps[0] < cutoff:
                    self.state.rx_timestamps.pop(0)
                self.state.hz_est = float(len(self.state.rx_timestamps))

            elif ftype == 0x50 and len(pay) == 5:
                t_c100, rh_c100, valid = struct.unpack("<hHB", pay)
                self.state.temp_c = t_c100 / 100.0
                self.state.rh_pct = rh_c100 / 100.0
                self.state.hygro_valid = bool(valid)


class CommWorker:
    def __init__(self, state: GamepadTelemetry, initial_mode: str, com_port: str):
        self.state = state
        self.parser = FrameParser(state)
        self.requested_mode = initial_mode
        self.com_port = com_port
        self.stop_event = threading.Event()
        self.switch_event = threading.Event()
        self.thread = threading.Thread(target=self._run_loop, daemon=True)

    def start(self):
        self.thread.start()

    def request_mode(self, mode: str):
        self.requested_mode = mode
        self.switch_event.set()

    def stop(self):
        self.stop_event.set()
        self.switch_event.set()

    def _set_link(self, mode: str, detail: str, connected: bool):
        with self.state.lock:
            self.state.link_mode = mode
            self.state.link_detail = detail
            self.state.connected = connected
            if not connected:
                self.state.last_rx_time = 0.0
                self.state.rx_timestamps.clear()
                self.state.hz_est = 0.0

    def _run_loop(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        while not self.stop_event.is_set():
            self.switch_event.clear()
            mode = self.requested_mode
            if mode in ("ble", "auto"):
                ok = loop.run_until_complete(self._try_ble())
                if self.stop_event.is_set():
                    break
                if self.switch_event.is_set():
                    continue
                if not ok and mode == "auto":
                    self._run_serial()
                elif not ok:
                    time.sleep(1.5)
            else:
                self._run_serial()
        loop.close()

    async def _try_ble(self) -> bool:
        self._set_link("CONNECTING", f"正在扫描/连接 {BLE_TARGET_NAME_PREFIX} ({BLE_DEFAULT_MAC})...", False)
        print(f"[BLE] Scanning for {BLE_TARGET_NAME_PREFIX}...", flush=True)
        target_addr = None
        target_name = f"PmodBLE-D49B ({BLE_DEFAULT_MAC})"
        try:
            devices = await BleakScanner.discover(timeout=3.5)
            for d in devices:
                name = d.name or ""
                if d.address.upper() == BLE_DEFAULT_MAC.upper() or name.startswith(BLE_TARGET_NAME_PREFIX):
                    target_addr = d.address
                    target_name = name or d.address
                    break
        except Exception as e:
            msg = str(e)
            print(f"[BLE] Scan error: {msg}", flush=True)
            if "POWERED_OFF" in msg or "not powered on" in msg.lower():
                self._set_link("DISCONNECTED", "电脑蓝牙未开启，请打开蓝牙或按 U 切串口", False)
                return False

        if target_addr is None:
            target_addr = BLE_DEFAULT_MAC
            print(f"[BLE] Direct connect fallback -> {target_addr}", flush=True)

        self._set_link("CONNECTING", f"正在连接 {target_name}...", False)
        self.parser.reset_session()
        disconnected = asyncio.Event()

        def on_disc(_c):
            disconnected.set()

        def on_notify(_s, data: bytearray):
            self.parser.feed(bytes(data))

        try:
            async with BleakClient(target_addr, disconnected_callback=on_disc, timeout=10.0) as client:
                await client.start_notify(BLE_NOTIFY_UUID, on_notify)
                self._set_link("BLE", f"BLE 已连接: {target_name}", True)
                print(f"[BLE] CONNECTED OK -> {target_name}", flush=True)
                seq = 1
                last_ka = 0.0
                logged_rx = False
                while not self.stop_event.is_set() and not self.switch_event.is_set() and not disconnected.is_set():
                    now = time.time()
                    if not logged_rx and self.state.pkt_31_cnt > 0:
                        logged_rx = True
                        print(f"[BLE] LIVE 0x31 STREAM OK (pkt_31={self.state.pkt_31_cnt})", flush=True)
                    if now - last_ka >= 1.0:
                        last_ka = now
                        try:
                            await client.write_gatt_char(BLE_WRITE_UUID, build_cmd_frame(seq, 0x01, 0x00), response=False)
                            seq = (seq + 1) & 0xFF
                        except Exception:
                            break
                    await asyncio.sleep(0.03)
                try:
                    await client.stop_notify(BLE_NOTIFY_UUID)
                except Exception:
                    pass
                self._set_link("DISCONNECTED", "BLE 连接已断开", False)
                return True
        except Exception as e:
            print(f"[BLE] Connect error: {e}", flush=True)
            self._set_link("DISCONNECTED", f"BLE 连接异常: {str(e)[:38]}", False)
            return False

    def _run_serial(self):
        self._set_link("CONNECTING", f"正在打开串口 {self.com_port} @ 115200...", False)
        try:
            with serial.Serial(self.com_port, 115200, timeout=0.05) as ser:
                self.parser.reset_session()
                ser.reset_input_buffer()
                self._set_link("UART", f"USB 串口镜像已连接 ({self.com_port})", True)
                print(f"[UART] Connected {self.com_port}", flush=True)
                seq = 1
                last_ka = 0.0
                while not self.stop_event.is_set() and not self.switch_event.is_set():
                    now = time.time()
                    if now - last_ka >= 1.0:
                        last_ka = now
                        try:
                            ser.write(build_cmd_frame(seq, 0x01, 0x00))
                            seq = (seq + 1) & 0xFF
                        except Exception:
                            break
                    chunk = ser.read(ser.in_waiting or 1)
                    if chunk:
                        self.parser.feed(chunk)
        except Exception as e:
            self._set_link("DISCONNECTED", f"串口打开失败 ({self.com_port}): {str(e)[:34]}", False)
            time.sleep(1.5)


def get_font(size: int, bold: bool = False):
    win_fonts = os.path.join(os.environ.get("WINDIR", r"C:\Windows"), "Fonts")
    candidates = (
        ["msyhbd.ttc", "msyh.ttc", "simhei.ttf", "arialbd.ttf", "segoeui.ttf"]
        if bold
        else ["msyh.ttc", "simhei.ttf", "segoeui.ttf", "arial.ttf"]
    )
    for fname in candidates:
        fpath = os.path.join(win_fonts, fname)
        if os.path.exists(fpath):
            try:
                return pygame.font.Font(fpath, size)
            except Exception:
                pass
    return pygame.font.Font(None, size)


PRESETS = [
    {
        "name": "1 · 标准双轴手柄 (默认)",
        "desc": "板载 ADXL362 → 左摇杆(LX, LY)  |  右侧方位键: 上=Y · 下=A · 左=X · 右=B · 中=START(长按归中)",
    },
    {
        "name": "2 · 赛车方向盘模式",
        "desc": "左右倾 → 转向(LX) · 前倾=油门(RT) · 后仰=刹车(LT)  |  右侧方位键: 上=Y · 下=A · 左=X · 右=B · 中=START",
    },
    {
        "name": "3 · 动作游戏快响模式",
        "desc": "板载 ADXL362 → 高敏左摇杆(LX, LY)  |  右侧方位键: 上=Y · 下=A · 左=X · 右=B · 中=RB(冲刺/闪避)",
    },
]


def apply_virtual_gamepad(
    gp,
    preset_idx: int,
    stale: bool,
    roll_deg: float,
    pitch_deg: float,
    full_deg: float,
    bmask: int,
    inv_x: bool,
    inv_y: bool,
    swap_xy: bool,
    tilt_ready: bool = True,
):
    out = {
        "lx": 0.0,
        "ly": 0.0,
        "lt": 0.0,
        "rt": 0.0,
        "btns": {"A": False, "B": False, "X": False, "Y": False, "START": False, "RB": False},
    }
    if stale:
        if gp is not None:
            gp.reset()
            gp.update()
        return out

    r_in = pitch_deg if swap_xy else roll_deg
    p_in = roll_deg if swap_xy else pitch_deg
    r_eff = -r_in if inv_x else r_in
    p_eff = -p_in if inv_y else p_in

    if not tilt_ready:
        r_eff = p_eff = 0.0
    eff_full = min(full_deg, 18.0) if preset_idx == 2 else full_deg
    if preset_idx == 1:
        sx = shape_axis(r_eff, eff_full)
        sy = shape_axis(p_eff, eff_full)
    else:
        sx, sy = shape_stick(r_eff, p_eff, eff_full)

    # Strict physical directional mapping on Nexys A7 right 5-way cluster:
    #   BTNU (bit1) = Y (Top)
    #   BTND (bit2) = A (Bottom)
    #   BTNL (bit3) = X (Left)
    #   BTNR (bit4) = B (Right)
    #   BTNC (bit0) = START (Center; or RB in preset 3)
    btnc = bool(bmask & 0x01)
    btnu = bool(bmask & 0x02)
    btnd = bool(bmask & 0x04)
    btnl = bool(bmask & 0x08)
    btnr = bool(bmask & 0x10)

    out["btns"]["Y"] = btnu
    out["btns"]["A"] = btnd
    out["btns"]["X"] = btnl
    out["btns"]["B"] = btnr

    if preset_idx == 0:
        out["lx"] = sx
        out["ly"] = sy
        out["btns"]["START"] = btnc
    elif preset_idx == 1:
        out["lx"] = sx
        out["ly"] = 0.0
        out["rt"] = max(0.0, sy)
        out["lt"] = max(0.0, -sy)
        out["btns"]["START"] = btnc
    else:
        out["lx"] = sx
        out["ly"] = sy
        out["btns"]["RB"] = btnc

    if gp is not None:
        gp.reset()
        gp.left_joystick_float(x_value_float=out["lx"], y_value_float=out["ly"])
        gp.left_trigger_float(value_float=out["lt"])
        gp.right_trigger_float(value_float=out["rt"])
        bmap = {
            "A": vg.XUSB_BUTTON.XUSB_GAMEPAD_A,
            "B": vg.XUSB_BUTTON.XUSB_GAMEPAD_B,
            "X": vg.XUSB_BUTTON.XUSB_GAMEPAD_X,
            "Y": vg.XUSB_BUTTON.XUSB_GAMEPAD_Y,
            "START": vg.XUSB_BUTTON.XUSB_GAMEPAD_START,
            "RB": vg.XUSB_BUTTON.XUSB_GAMEPAD_RIGHT_SHOULDER,
        }
        for k, pressed in out["btns"].items():
            if pressed:
                gp.press_button(bmap[k])
        gp.update()

    return out


def main():
    ap = argparse.ArgumentParser(description="Nexys A7 Pure On-Board ADXL362 + XYAB Virtual Xbox 360 Gamepad")
    ap.add_argument("--mode", choices=["auto", "ble", "serial"], default="ble")
    ap.add_argument("--port", default="COM11")
    args = ap.parse_args()

    gp = None
    gp_status = "未初始化"
    try:
        gp = vg.VX360Gamepad()
        gp_status = "ViGEmBus 系统级虚拟 Xbox 360 手柄已就绪"
        print("[VGAMEPAD] Virtual Xbox 360 Controller created successfully!", flush=True)
    except Exception as e:
        gp_status = f"虚拟手柄异常: {str(e)[:40]}"
        print(f"[VGAMEPAD] Init error: {e}", flush=True)

    state = GamepadTelemetry()
    worker = CommWorker(state, args.mode, args.port)
    worker.start()

    pygame.init()
    W, H = 1140, 720
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("Nexys A7 无线体感 Xbox 360 虚拟手柄（纯板载 ADXL362 + 方位 XYAB）")
    clock = pygame.time.Clock()

    f_title = get_font(24, bold=True)
    f_med = get_font(19, bold=True)
    f_sm = get_font(15, bold=False)
    f_xs = get_font(13, bold=False)
    f_btn = get_font(24, bold=True)

    BG = (13, 17, 27)
    CARD = (22, 29, 45)
    BORDER = (45, 60, 88)
    TXT = (236, 243, 255)
    SUB = (146, 163, 194)
    CYAN = (56, 217, 255)
    BLUE = (72, 149, 255)
    GREEN = (52, 232, 148)
    AMBER = (255, 196, 54)
    RED = (255, 84, 108)
    WHITE = (245, 248, 255)

    preset_idx = 0
    full_deg = 25.0
    inv_x = False
    inv_y = False
    swap_xy = False
    zero_roll = 0.0
    zero_pitch = 0.0
    center_samples = None
    last_center_frame = 0

    running = True
    while running:
        clock.tick(60)
        now = time.monotonic()

        with state.lock:
            stale = (not state.connected or state.last_rx_time == 0.0 or
                     now - state.last_rx_time > STICK_TIMEOUT)
            snap = {
                "link_mode": state.link_mode,
                "link_detail": state.link_detail,
                "stale": stale,
                "roll_raw": state.roll_deg,
                "pitch_raw": state.pitch_deg,
                "btn_mask": state.btn_mask,
                "temp_c": state.temp_c,
                "rh_pct": state.rh_pct,
                "hygro_valid": state.hygro_valid,
                "hz": state.hz_est,
                "p31": state.pkt_31_cnt,
                "crc_err": state.crc_err_cnt,
            }

        fpga_gp_mode = bool(snap["btn_mask"] & 0x20)
        fpga_cal_ok = bool(snap["btn_mask"] & 0x40)
        fpga_sens_ok = bool(snap["btn_mask"] & 0x80)
        tilt_ready = not stale and fpga_cal_ok and fpga_sens_ok
        if not tilt_ready:
            zero_roll = zero_pitch = 0.0
            center_samples = None

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_1:
                    preset_idx = 0
                elif event.key == pygame.K_2:
                    preset_idx = 1
                elif event.key == pygame.K_3:
                    preset_idx = 2
                elif event.key == pygame.K_r and tilt_ready:
                    center_samples = []
                    last_center_frame = snap["p31"]
                elif event.key == pygame.K_LEFTBRACKET:
                    full_deg = max(15.0, full_deg - 5.0)
                elif event.key == pygame.K_RIGHTBRACKET:
                    full_deg = min(45.0, full_deg + 5.0)
                elif event.key == pygame.K_x:
                    inv_x = not inv_x
                elif event.key == pygame.K_y:
                    inv_y = not inv_y
                elif event.key == pygame.K_s:
                    swap_xy = not swap_xy
                elif event.key == pygame.K_b:
                    worker.request_mode("ble")
                elif event.key == pygame.K_u:
                    worker.request_mode("serial")

        if center_samples is not None and snap["p31"] != last_center_frame:
            last_center_frame = snap["p31"]
            sample = (snap["roll_raw"], snap["pitch_raw"])
            if center_samples and math.dist(sample, center_samples[0]) > CENTER_WINDOW_DEG:
                center_samples.clear()
            center_samples.append(sample)
            if len(center_samples) == CENTER_SAMPLES:
                zero_roll, zero_pitch = (sum(axis) / CENTER_SAMPLES for axis in zip(*center_samples))
                center_samples = None

        roll_rel = snap["roll_raw"] - zero_roll
        pitch_rel = snap["pitch_raw"] - zero_pitch

        gp_out = apply_virtual_gamepad(
            gp=gp,
            preset_idx=preset_idx,
            stale=snap["stale"],
            roll_deg=roll_rel,
            pitch_deg=pitch_rel,
            full_deg=full_deg,
            bmask=snap["btn_mask"],
            inv_x=inv_x,
            inv_y=inv_y,
            swap_xy=swap_xy,
            tilt_ready=tilt_ready and center_samples is None,
        )

        # ---- Render HUD ----
        screen.fill(BG)

        # Header
        pygame.draw.rect(screen, CARD, (24, 18, W - 48, 72), border_radius=12)
        pygame.draw.rect(screen, BORDER, (24, 18, W - 48, 72), 1, border_radius=12)
        screen.blit(f_title.render("Nexys A7 体感 Xbox 360 虚拟手柄", True, TXT), (42, 27))
        screen.blit(f_xs.render(gp_status, True, GREEN if gp else RED), (44, 61))

        lcol = GREEN if (snap["link_mode"] == "BLE" and not snap["stale"]) else (
            CYAN if (snap["link_mode"] == "UART" and not snap["stale"]) else (AMBER if snap["link_mode"] == "CONNECTING" else RED)
        )
        pygame.draw.circle(screen, lcol, (W - 469, 42), 7)
        screen.blit(f_xs.render(snap["link_detail"], True, lcol), (W - 454, 33))
        mode_note = "板端状态: 50Hz 纯手柄模式" if fpga_gp_mode else "提示: 将板载 SW[4] 拨下(0) 进入 50Hz 纯手柄模式"
        screen.blit(f_xs.render(mode_note, True, GREEN if fpga_gp_mode else AMBER), (W - 340, 58))

        # Preset Bar
        pygame.draw.rect(screen, CARD, (24, 106, W - 48, 66), border_radius=12)
        pygame.draw.rect(screen, BORDER, (24, 106, W - 48, 66), 1, border_radius=12)
        for i, p in enumerate(PRESETS):
            rx = 40 + i * 250
            active = (i == preset_idx)
            pygame.draw.rect(screen, (36, 62, 102) if active else (28, 36, 54), (rx, 116, 236, 30), border_radius=8)
            pygame.draw.rect(screen, CYAN if active else BORDER, (rx, 116, 236, 30), 2 if active else 1, border_radius=8)
            screen.blit(f_sm.render(p["name"], True, TXT if active else SUB), (rx + 12, 121))
        screen.blit(f_xs.render(PRESETS[preset_idx]["desc"], True, CYAN), (42, 151))
        shown_full = min(full_deg, 18.0) if preset_idx == 2 else full_deg
        cfg_txt = f"满幅: {shown_full:.0f}°  反X:{'开' if inv_x else '关'} 反Y:{'开' if inv_y else '关'} 换轴:{'开' if swap_xy else '关'}"
        screen.blit(f_sm.render(cfg_txt, True, AMBER), (796, 121))

        # Left Panel: Virtual Left Joystick (ADXL362)
        pygame.draw.rect(screen, CARD, (24, 188, 360, 365), border_radius=14)
        pygame.draw.rect(screen, BORDER, (24, 188, 360, 365), 1, border_radius=14)
        screen.blit(f_med.render("左摇杆 Left Stick (板载 ADXL362)", True, TXT), (44, 204))

        cx, cy, rad = 204, 360, 120
        pygame.draw.circle(screen, (18, 24, 38), (cx, cy), rad)
        pygame.draw.circle(screen, BORDER, (cx, cy), rad, 2)
        pygame.draw.line(screen, BORDER, (cx - rad, cy), (cx + rad, cy), 1)
        pygame.draw.line(screen, BORDER, (cx, cy - rad), (cx, cy + rad), 1)

        sx_px = int(cx + gp_out["lx"] * (rad - 15))
        sy_px = int(cy - gp_out["ly"] * (rad - 15))
        pygame.draw.line(screen, CYAN, (cx, cy), (sx_px, sy_px), 3)
        stick_color = GREEN if tilt_ready and center_samples is None else AMBER if not stale else RED
        pygame.draw.circle(screen, stick_color, (sx_px, sy_px), 17)
        pygame.draw.circle(screen, WHITE, (sx_px, sy_px), 17, 2)

        screen.blit(f_sm.render(f"LX = {gp_out['lx']:+.2f}     LY = {gp_out['ly']:+.2f}", True, CYAN), (104, 496))
        center_hint = (f"保持开发板平稳，归中 {len(center_samples)}/{CENTER_SAMPLES}"
                       if center_samples is not None else "按 [R] 软件归中  |  开发板长按 [BTNC] 硬件归中")
        screen.blit(f_xs.render(center_hint, True, SUB), (64, 524))

        # Middle Panel: Directional Right Cluster -> Xbox Y / A / X / B + START
        pygame.draw.rect(screen, CARD, (404, 188, 380, 365), border_radius=14)
        pygame.draw.rect(screen, BORDER, (404, 188, 380, 365), 1, border_radius=14)
        screen.blit(f_med.render("右侧方位按键 → Xbox XYAB", True, TXT), (464, 204))

        # LT / RT bars (active in preset 2 racing mode)
        for lbl_t, val_t, col_t, tx in [("LT 刹车", gp_out["lt"], RED, 434), ("RT 油门", gp_out["rt"], GREEN, 616)]:
            screen.blit(f_xs.render(f"{lbl_t}: {int(val_t*100):3d}%", True, col_t if val_t > 0.05 else SUB), (tx, 238))
            pygame.draw.rect(screen, (30, 38, 56), (tx, 258, 138, 16), border_radius=5)
            pygame.draw.rect(screen, col_t, (tx, 258, int(138 * val_t), 16), border_radius=5)

        # Diamond layout matching physical Nexys A7 right-side 5-way buttons
        dcx, dcy = 594, 412
        diamond = [
            ("Y", "BTNU · 上", 0, -82, AMBER, gp_out["btns"]["Y"]),
            ("A", "BTND · 下", 0,  82, GREEN, gp_out["btns"]["A"]),
            ("X", "BTNL · 左", -92, 0, BLUE,  gp_out["btns"]["X"]),
            ("B", "BTNR · 右",  92, 0, RED,   gp_out["btns"]["B"]),
        ]
        # Connecting cross lines
        pygame.draw.line(screen, (38, 50, 74), (dcx - 92, dcy), (dcx + 92, dcy), 2)
        pygame.draw.line(screen, (38, 50, 74), (dcx, dcy - 82), (dcx, dcy + 82), 2)

        for lbl, hw_lbl, dx, dy, col, on in diamond:
            px, py = dcx + dx, dcy + dy
            pygame.draw.circle(screen, col if on else (30, 40, 60), (px, py), 31)
            pygame.draw.circle(screen, WHITE if on else col, (px, py), 31, 3 if on else 2)
            t = f_btn.render(lbl, True, (14, 18, 28) if on else col)
            screen.blit(t, (px - t.get_width() // 2, py - t.get_height() // 2))
            ht = f_xs.render(hw_lbl, True, WHITE if on else SUB)
            screen.blit(ht, (px - ht.get_width() // 2, py + 34))

        # Center BTNC (START / RB)
        c_on = gp_out["btns"]["START"] or gp_out["btns"]["RB"]
        c_lbl = "RB" if preset_idx == 2 else "START"
        pygame.draw.circle(screen, WHITE if c_on else (32, 42, 62), (dcx, dcy), 25)
        pygame.draw.circle(screen, CYAN if c_on else BORDER, (dcx, dcy), 25, 2)
        ct = f_xs.render(c_lbl, True, (14, 18, 28) if c_on else TXT)
        screen.blit(ct, (dcx - ct.get_width() // 2, dcy - ct.get_height() // 2))

        # Right Panel: Live Telemetry
        pygame.draw.rect(screen, CARD, (804, 188, 312, 365), border_radius=14)
        pygame.draw.rect(screen, BORDER, (804, 188, 312, 365), 1, border_radius=14)
        screen.blit(f_med.render("实时姿态与无线状态", True, TXT), (824, 204))

        rows = [
            ("姿态传感器", "板载 ADXL362", CYAN),
            ("左右倾角 Roll", f"{roll_rel:+6.2f} °", CYAN),
            ("前后俯仰 Pitch", f"{pitch_rel:+6.2f} °", GREEN),
            ("0x31 帧率", f"{snap['hz']:4.0f} Hz (共 {snap['p31']})", GREEN if snap["hz"] >= 35 else AMBER),
            ("CRC 校验错", f"{snap['crc_err']}", GREEN if snap["crc_err"] == 0 else RED),
            ("传感器 / 归中", f"{'正常' if fpga_sens_ok else '等待'} / {'已归中' if fpga_cal_ok else '校准中'}", GREEN if (fpga_sens_ok and fpga_cal_ok) else AMBER),
            ("蓝牙状态", "已连接" if (snap["link_mode"] == "BLE" and not snap["stale"]) else snap["link_mode"], lcol),
            ("环境温湿度", f"{snap['temp_c']:.1f}°C / {snap['rh_pct']:.1f}%" if snap["hygro_valid"] else "未接/等待", SUB),
        ]
        for idx_r, (k, v, c) in enumerate(rows):
            ry = 248 + idx_r * 36
            screen.blit(f_sm.render(k, True, SUB), (824, ry))
            vt = f_sm.render(v, True, c)
            screen.blit(vt, (1096 - vt.get_width(), ry))

        # Bottom Guide Strip
        pygame.draw.rect(screen, CARD, (24, 570, W - 48, 86), border_radius=12)
        pygame.draw.rect(screen, BORDER, (24, 570, W - 48, 86), 1, border_radius=12)
        screen.blit(f_sm.render("握持与操作提示：双手横握开发板（LED/拨码在下，五向键在右手边），倾斜控制左摇杆，右手按上/下/左/右 = Y/A/X/B。", True, TXT), (42, 584))
        screen.blit(f_xs.render("板端反馈: 16 LED = 左右偏转条 | 数码管 = H±xx y±xx 实时倾角 | 左侧 RGB 随 Y(黄)/A(绿)/X(蓝)/B(红)/START(白) 同步变色", True, SUB), (42, 618))

        footer = "快捷键: [1/2/3]切换预设  [R]软件归中  [ [ / ] ]满幅角  [X/Y]轴反转  [S]互换XY  [B]BLE重连  [U]USB串口  [ESC]退出  |  Win+R 输入 joy.cpl 可验证"
        screen.blit(f_xs.render(footer, True, SUB), (26, H - 34))

        pygame.display.flip()

    if gp is not None:
        gp.reset()
        gp.update()
    worker.stop()
    pygame.quit()


if __name__ == "__main__":
    main()
