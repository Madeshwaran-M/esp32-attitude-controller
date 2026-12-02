#!/usr/bin/env python3
"""Bench ground station for the ESP32 attitude controller.

Logs telemetry (CSV or binary) and sends HB, or a fixed setpoint, at 10 Hz
so the link-loss failsafe stays quiet. --decode reads a raw binary capture.

Examples:
    python3 tools/ground_station.py --port /dev/ttyUSB0 --log run1.csv
    python3 tools/ground_station.py --port COM5 --binary --sp 0 0 0 0
    python3 tools/ground_station.py --decode capture.bin --log out.csv

PROPS OFF. This is a bench tool, not a flight GCS.
"""
import argparse
import struct
import sys
import time

SYNC = b"\xA5\x5A"
PAYLOAD_LEN = 76
FRAME_LEN = PAYLOAD_LEN + 6
FIELDS = ("t_ms,state,fs,rej,sat,roll,pitch,yaw,roll_sp,pitch_sp,yaw_sp,"
          "p,q,r,p_sp,q_sp,r_sp,m1,m2,m3,m4,loop_max_us,imu_err").split(",")
PAYLOAD_FMT = "<I4B3f3f3f3f4fHH"  # matches attcore::encode_binary
assert struct.calcsize(PAYLOAD_FMT) == PAYLOAD_LEN


def crc16_ccitt(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class FrameDecoder:
    """Byte-stream resynchronising decoder for the binary telemetry frames."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                return out
            del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                return out
            frame = bytes(self.buf[:FRAME_LEN])
            if frame[2] != PAYLOAD_LEN or frame[3] != 0x01:
                del self.buf[:1]
                continue
            crc = frame[-2] | (frame[-1] << 8)
            if crc16_ccitt(frame[2:-2]) != crc:
                self.bad_crc += 1
                del self.buf[:1]
                continue
            del self.buf[:FRAME_LEN]
            out.append(struct.unpack(PAYLOAD_FMT, frame[4:-2]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. /dev/ttyUSB0 or COM5")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--binary", action="store_true", help="firmware built with binary telemetry")
    ap.add_argument("--log", help="write decoded telemetry to this CSV")
    ap.add_argument("--sp", nargs=4, type=float, metavar=("ROLL", "PITCH", "YAWRATE", "THR"),
                    help="send this setpoint (deg, deg, deg/s, 0..1) instead of HB")
    ap.add_argument("--decode", help="decode a raw binary capture file and exit")
    args = ap.parse_args()

    log = open(args.log, "w") if args.log else None
    if log:
        log.write(",".join(FIELDS) + "\n")

    if args.decode:
        dec = FrameDecoder()
        with open(args.decode, "rb") as f:
            rows = dec.feed(f.read())
        for r in rows:
            line = ",".join(f"{v:.4g}" if isinstance(v, float) else str(v) for v in r)
            (log.write(line + "\n") if log else print(line))
        print(f"{len(rows)} frames, {dec.bad_crc} CRC errors", file=sys.stderr)
        return

    if not args.port:
        ap.error("--port is required unless --decode is used")
    import serial  # pyserial, only needed for live mode

    ser = serial.Serial(args.port, args.baud, timeout=0.02)
    dec = FrameDecoder()
    text = bytearray()
    next_tx = 0.0
    print("Ctrl-C to stop. Type nothing here; use --sp to command.", file=sys.stderr)
    try:
        while True:
            now = time.monotonic()
            if now >= next_tx:
                msg = "SP {} {} {} {}\n".format(*args.sp) if args.sp else "HB\n"
                ser.write(msg.encode())
                next_tx = now + 0.1
            data = ser.read(512)
            if not data:
                continue
            if args.binary:
                for r in dec.feed(data):
                    line = ",".join(f"{v:.4g}" if isinstance(v, float) else str(v) for v in r)
                    print(line)
                    if log:
                        log.write(line + "\n")
            else:
                text += data
                while b"\n" in text:
                    line, _, rest = text.partition(b"\n")
                    text = bytearray(rest)
                    s = line.decode(errors="replace").strip()
                    print(s)
                    if log and s and s[0].isdigit():
                        log.write(s + "\n")
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b"DISARM\n")
        ser.close()
        if log:
            log.close()


if __name__ == "__main__":
    main()
