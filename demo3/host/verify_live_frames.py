import serial
import struct
import time
import sys

def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) & 0xFFFF) if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc

def build_cmd_frame(seq: int, cmd: int, param: int) -> bytes:
    body = bytes([0x01, 0x40, seq & 0xFF, 0x02, cmd & 0xFF, param & 0xFF])
    crc = crc16_ccitt_false(body)
    return b"\xA5\x5A" + body + struct.pack("<H", crc)

def parse_stream(buf: bytearray):
    frames = []
    while True:
        idx = buf.find(b"\xA5\x5A")
        if idx < 0:
            if len(buf) > 1:
                del buf[:-1]
            break
        if idx > 0:
            del buf[:idx]
        if len(buf) < 6:
            break
        ver, ftype, seq, flen = buf[2], buf[3], buf[4], buf[5]
        if ver != 0x01 or flen > 12:
            del buf[:2]
            continue
        total = 6 + flen + 2
        if len(buf) < total:
            break
        raw = bytes(buf[:total])
        calc = crc16_ccitt_false(raw[2:-2])
        got = struct.unpack("<H", raw[-2:])[0]
        if calc == got:
            frames.append((ftype, seq, raw[6:-2]))
            del buf[:total]
        else:
            del buf[:2]
    return frames

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM11"
    print(f"=== Verifying Live Scheme-3 Binary Frames on {port} ===")
    buf = bytearray()
    c30 = c50 = c41 = 0
    with serial.Serial(port, 115200, timeout=0.2) as ser:
        ser.reset_input_buffer()
        # Send Query Status command (TYPE=0x40, cmd=0x01, param=0x00)
        ser.write(build_cmd_frame(seq=7, cmd=0x01, param=0x00))
        t0 = time.time()
        while time.time() - t0 < 4.5:
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
                for ftype, seq, pay in parse_stream(buf):
                    if ftype == 0x30 and len(pay) == 12:
                        c30 += 1
                        t_ms, roll_cd, axis, ev_id, st, cur, tgt, sc, rsec = struct.unpack("<HhbHBBBBB", pay)
                        if c30 <= 8 or c30 % 25 == 0:
                            gstate = ["IDLE", "PLAY", "PAUS", "END "][st & 0x03]
                            s_ok = (st >> 2) & 1
                            cal_ok = (st >> 3) & 1
                            dbg = (st >> 4) & 1
                            ble = (st >> 5) & 1
                            print(
                                f"[0x30 seq={seq:3d}] {gstate} t={t_ms:5d}ms roll={roll_cd/100:+6.2f}deg "
                                f"axis={axis:+4d} ev={ev_id:3d} cur={cur:2d} tgt={tgt:2d} sc={sc:2d} rem={rsec:2d}s "
                                f"(sens={s_ok} cal={cal_ok} dbg={dbg} ble={ble})"
                            )
                    elif ftype == 0x50 and len(pay) == 5:
                        c50 += 1
                        t_c100, rh_c100, valid = struct.unpack("<hHB", pay)
                        print(f"[0x50 seq={seq:3d}] HYGRO T={t_c100/100:.2f}C RH={rh_c100/100:.2f}% valid={valid}")
                    elif ftype == 0x41 and len(pay) == 2:
                        c41 += 1
                        req_seq, ack_st = struct.unpack("<BB", pay)
                        print(f"[0x41 seq={seq:3d}] CMD ACK req_seq={req_seq} status={ack_st}")

    print(f"\nSummary over 4.5s: 0x30={c30} ({c30/4.5:.1f} Hz), 0x50={c50}, 0x41={c41}")

if __name__ == "__main__":
    main()
