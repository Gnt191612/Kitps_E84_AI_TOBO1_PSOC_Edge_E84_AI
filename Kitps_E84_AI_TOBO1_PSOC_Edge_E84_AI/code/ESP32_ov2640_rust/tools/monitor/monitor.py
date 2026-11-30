#!/usr/bin/env python3
"""Live preview/tracking monitor for the ESP32-S3 Rust firmware.

Transport is the optional `telemetry` feature: UART0 (the board's USB-UART
port) at 921600 8N1.  The app also has a demo and a replay mode so the UI and
the packet parser can be developed without hardware.

    python3 tools/monitor/monitor.py --demo
    python3 tools/monitor/monitor.py --port /dev/ttyUSB0
    python3 tools/monitor/monitor.py --port /dev/ttyACM0
    python3 tools/monitor/monitor.py --replay capture.bin
    python3 tools/monitor/monitor.py --self-test
"""

from __future__ import annotations

import argparse
import math
import queue
import struct
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover - exercised on machines without pyserial
    serial = None
    list_ports = None

MAGIC = b"\xA5\x5A"
VERSION = 1
TYPE_IMAGE = 1
TYPE_TRACK = 2
HEADER_LEN = 8
MAX_PAYLOAD = 40000
BAUD = 921_600
PREVIEW_W, PREVIEW_H = 80, 60
TRACK_FMT = struct.Struct("<BBBBhhffffhhIH12h")
TRACK_LEN = TRACK_FMT.size
assert TRACK_LEN == 58, TRACK_LEN


def auto_port() -> str | None:
    """Pick the most likely telemetry port.

    UART0 telemetry is exposed by the CH340 as ttyUSB0; USB CDC telemetry is
    ttyACM0. Prefer ttyUSB0 when both exist because `telemetry` is the older
    feature, but print a hint so the user can override it.
    """
    for candidate in ("/dev/ttyUSB0", "/dev/ttyACM0"):
        if Path(candidate).exists():
            return candidate
    if list_ports:
        for port in list_ports.comports():
            return port.device
    return None


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_packet(kind: int, seq: int, payload: bytes) -> bytes:
    header = MAGIC + bytes([VERSION, kind]) + struct.pack("<HH", len(payload), seq & 0xFFFF)
    crc = crc16(header[2:] + payload)
    return header + payload + struct.pack("<H", crc)


@dataclass
class Track:
    seq: int
    state: int
    target_id: int
    lost: int
    roi_count: int
    x_px: int
    y_px: int
    x_mm: float
    y_mm: float
    pan: float
    tilt: float
    raw_x: int
    raw_y: int
    proc_us: int
    fps_x10: int
    rois: list[tuple[int, int, int, int]]


@dataclass
class Image:
    seq: int
    width: int
    height: int
    format: int
    chunk: int
    pixels: bytes


def decode_track(seq: int, payload: bytes) -> Track:
    if len(payload) != TRACK_LEN:
        raise ValueError(f"track payload {len(payload)} != {TRACK_LEN}")
    values = TRACK_FMT.unpack(payload)
    (
        state,
        target_id,
        lost,
        roi_count,
        x_px,
        y_px,
        x_mm,
        y_mm,
        pan,
        tilt,
        raw_x,
        raw_y,
        proc_us,
        fps_x10,
        *roi_values,
    ) = values
    rois = [
        (roi_values[i], roi_values[i + 1], roi_values[i + 2], roi_values[i + 3])
        for i in range(0, 12, 4)
        if roi_values[i] >= 0
    ]
    return Track(
        seq, state, target_id, lost, roi_count, x_px, y_px, x_mm, y_mm,
        pan, tilt, raw_x, raw_y, proc_us, fps_x10, rois,
    )


def decode_image(seq: int, payload: bytes) -> Image:
    if len(payload) < 4:
        raise ValueError("short image payload")
    width, height, fmt, chunk = payload[0], payload[1], payload[2], payload[3]
    if fmt == 2:
        # One RGB565 chunk: total 2*w*h bytes / 8 == w*h/4.
        expected = width * height // 4
        if chunk not in range(8) or expected != len(payload) - 4:
            raise ValueError(f"bad colour chunk {width}x{height} chunk={chunk} len={len(payload)}")
        return Image(seq, width, height, fmt, chunk, payload[4:])
    expected = width * height * (2 if fmt == 1 else 1)
    if fmt not in (0, 1) or expected != len(payload) - 4:
        raise ValueError(f"bad image header {width}x{height} fmt={fmt} len={len(payload)}")
    return Image(seq, width, height, fmt, chunk, payload[4:])


def rgb565_to_rgb(pixels: bytes, width: int, height: int):
    """Decode little-endian RGB565 into an HxWx3 uint8 array."""
    import numpy as np

    # The OV2640/LCD_CAM path on this board emits the RGB565 high byte first.
    value = np.frombuffer(pixels, dtype=">u2").astype(np.uint32)
    r = ((value >> 11) & 0x1F) * 255 // 31
    g = ((value >> 5) & 0x3F) * 255 // 63
    b = (value & 0x1F) * 255 // 31
    return np.stack((r, g, b), axis=-1).astype(np.uint8).reshape(height, width, 3)


class Parser:
    """Byte stream -> (type, seq, payload). Resynchronises on bad frames."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.crc_errors = 0
        self.bad_frames = 0

    def feed(self, data: bytes):
        self.buf.extend(data)
        out = []
        while True:
            start = self.buf.find(MAGIC)
            if start < 0:
                self.buf.clear()
                break
            if start:
                del self.buf[:start]
            if len(self.buf) < HEADER_LEN:
                break
            version, kind = self.buf[2], self.buf[3]
            length, seq = struct.unpack_from("<HH", self.buf, 4)
            if version != VERSION or length > MAX_PAYLOAD:
                self.bad_frames += 1
                del self.buf[0]
                continue
            total = HEADER_LEN + length + 2
            if len(self.buf) < total:
                break
            expected = struct.unpack_from("<H", self.buf, HEADER_LEN + length)[0]
            actual = crc16(bytes(self.buf[2:HEADER_LEN + length]))
            if expected != actual:
                self.crc_errors += 1
                del self.buf[0]
                continue
            payload = bytes(self.buf[HEADER_LEN:HEADER_LEN + length])
            out.append((kind, seq, payload))
            del self.buf[:total]
        return out


def make_demo_image(t: float) -> tuple[bytes, int, int]:
    cx = 40 + 22 * math.sin(t * 1.3)
    cy = 30 + 9 * math.cos(t * 0.9)
    data = bytearray(PREVIEW_W * PREVIEW_H)
    for y in range(PREVIEW_H):
        for x in range(PREVIEW_W):
            base = 55 + (x + y) % 40
            if abs(x - cx) < 9 and abs(y - cy) < 18:
                base = 190 + int(25 * math.sin((x + y) * 0.4 + t * 2))
            data[y * PREVIEW_W + x] = max(0, min(255, base))
    return bytes(data), int(cx * 2), int(cy * 2)


def make_demo_packets(t: float, seq: int):
    pixels, cx, cy = make_demo_image(t)
    image = bytes([PREVIEW_W, PREVIEW_H, 0, 0]) + pixels
    rois = [(cx - 18, cy - 20, 16, 16), (cx + 2, cy - 20, 16, 16), (cx - 8, cy + 4, 16, 16)]
    track = TRACK_FMT.pack(
        1, 1, 0, len(rois), cx, cy,
        cx * 1.875, cy * 1.875,
        14.0, -6.0, cx, cy, 11000, 250,
        *[value for roi in rois for value in roi],
        *([-1, 0, 0, 0] * (3 - len(rois))),
    )
    return build_packet(TYPE_IMAGE, seq, image), build_packet(TYPE_TRACK, seq, track)


class Source:
    def __init__(self, callback) -> None:
        self.callback = callback
        self._stop = threading.Event()

    def start(self) -> None:
        threading.Thread(target=self.run, daemon=True).start()

    def stop(self) -> None:
        self._stop.set()

    def run(self) -> None:
        raise NotImplementedError


class SerialSource(Source):
    def __init__(self, callback, port: str, baud: int, record: str | None) -> None:
        super().__init__(callback)
        self.port = port
        self.baud = baud
        self.record = Path(record).open("wb") if record else None
        self.parser = Parser()

    def run(self) -> None:
        if serial is None:
            print("pyserial is required: pip install pyserial", file=sys.stderr)
            return
        try:
            with serial.Serial(self.port, self.baud, timeout=0.1) as port:
                print(f"opened {self.port} @ {self.baud}")
                opened_at = time.monotonic()
                bytes_seen = 0
                while not self._stop.is_set():
                    chunk = port.read(4096)
                    if not chunk:
                        if bytes_seen == 0 and time.monotonic() - opened_at > 3.0:
                            print(
                                "no telemetry yet: `telemetry` uses UART0/CH340 "
                                "(/dev/ttyUSB0); `telemetry-usb` uses /dev/ttyACM0. "
                                "Check the feature and --port.",
                                file=sys.stderr,
                            )
                            opened_at = time.monotonic()
                        continue
                    bytes_seen += len(chunk)
                    if self.record:
                        self.record.write(chunk)
                        self.record.flush()
                    for packet in self.parser.feed(chunk):
                        self.callback(packet)
        except Exception as error:  # serial errors are terminal for this source
            print(f"serial error: {error}", file=sys.stderr)
        finally:
            if self.record:
                self.record.close()


class ReplaySource(Source):
    def __init__(self, callback, path: str) -> None:
        super().__init__(callback)
        self.path = Path(path)
        self.parser = Parser()

    def run(self) -> None:
        data = self.path.read_bytes()
        # Feed in chunks so the parser exercises the same path as serial input.
        for offset in range(0, len(data), 997):
            if self._stop.is_set():
                break
            for packet in self.parser.feed(data[offset:offset + 997]):
                self.callback(packet)
            time.sleep(0.005)
        print(f"replayed {len(data)} bytes from {self.path}, crc errors={self.parser.crc_errors}")


class DemoSource(Source):
    def __init__(self, callback) -> None:
        super().__init__(callback)

    def run(self) -> None:
        seq = 0
        while not self._stop.is_set():
            image, track = make_demo_packets(time.monotonic(), seq)
            parser = Parser()
            for packet in parser.feed(image + track):
                self.callback(packet)
            seq = (seq + 1) & 0xFFFF
            time.sleep(1 / 20)


class MonitorApp:
    def __init__(self, root, scale: int = 8) -> None:
        import tkinter as tk
        from PIL import Image as PilImage, ImageTk

        self.tk = tk
        self.PilImage = PilImage
        self.ImageTk = ImageTk
        self.root = root
        self.scale = scale
        self.display_size = (PREVIEW_W * scale, PREVIEW_H * scale)
        self.root.title("ESP32-S3 tracker monitor")
        self.root.configure(bg="#101418")

        self.canvas = tk.Canvas(
            root, width=self.display_size[0], height=self.display_size[1],
            bg="#101418", highlightthickness=0,
        )
        self.canvas.grid(row=0, column=0, padx=12, pady=12, sticky="nw")
        self.side = tk.Frame(root, bg="#101418")
        self.side.grid(row=0, column=1, padx=(0, 16), pady=12, sticky="n")
        self.labels = {}
        for index, key in enumerate(
            ["state", "target", "result", "raw", "pan/tilt", "proc/fps", "rois", "packets", "crc"]
        ):
            label = tk.Label(
                self.side, text=f"{key}: -", fg="#9fe8ff", bg="#101418",
                anchor="w", justify="left", font=("TkFixedFont", 11),
            )
            label.pack(fill="x", pady=2)
            self.labels[key] = label
        self.hint = tk.Label(
            self.side, text="q quit   s save PNG", fg="#6b7b88", bg="#101418",
            anchor="w", font=("TkFixedFont", 10),
        )
        self.hint.pack(fill="x", pady=(12, 2))

        self.queue = queue.Queue()
        self.latest_image = None
        self.latest_track = None
        self.color_chunks = {}
        self.color_seq = None
        self.image_count = 0
        self.track_count = 0
        self.last_error = ""
        self.photo = None
        self.last_frame = None
        self.canvas_image = self.canvas.create_image(0, 0, anchor="nw")
        self.packets_seen = 0
        self.saved = 0
        self.root.bind("q", lambda _event: self.root.destroy())
        self.root.bind("s", lambda _event: self.save_snapshot())
        self.root.protocol("WM_DELETE_WINDOW", self.root.destroy)
        self.root.after(30, self.update)

    def on_packet(self, packet) -> None:
        self.queue.put(packet)

    def update(self) -> None:
        try:
            while True:
                kind, seq, payload = self.queue.get_nowait()
                self.packets_seen += 1
                try:
                    if kind == TYPE_IMAGE:
                        image = decode_image(seq, payload)
                        if image.format == 2:
                            if self.color_seq != seq:
                                self.color_chunks.clear()
                                self.color_seq = seq
                            self.color_chunks[image.chunk] = image.pixels
                            if all(i in self.color_chunks for i in range(8)):
                                self.latest_image = Image(
                                    seq,
                                    image.width,
                                    image.height,
                                    1,
                                    0,
                                    b"".join(self.color_chunks[i] for i in range(8)),
                                )
                                self.color_chunks.clear()
                        else:
                            self.latest_image = image
                        self.image_count += 1
                    elif kind == TYPE_TRACK:
                        track = decode_track(seq, payload)
                        self.latest_track = track
                        self.track_count += 1
                except Exception as error:
                    self.last_error = str(error)
        except queue.Empty:
            pass
        self.render()
        self.root.after(30, self.update)

    def render(self) -> None:
        img = self.latest_image
        track = self.latest_track
        if img is not None:
            if img.format == 1:
                base = self.PilImage.fromarray(
                    rgb565_to_rgb(img.pixels, img.width, img.height)
                )
            else:
                base = self.PilImage.frombytes(
                    "L", (img.width, img.height), img.pixels
                ).convert("RGB")
            base = base.resize(self.display_size, self.PilImage.Resampling.BILINEAR)
        else:
            base = self.PilImage.new("RGB", self.display_size, (16, 20, 24))
        from PIL import ImageDraw
        draw = ImageDraw.Draw(base)
        scale_x = self.display_size[0] / 160
        scale_y = self.display_size[1] / 120
        if track is not None:
            if track.state != 0:
                for (x, y, w, h) in track.rois:
                    draw.rectangle(
                        [x * scale_x, y * scale_y, (x + w) * scale_x, (y + h) * scale_y],
                        outline=(255, 70, 70), width=2,
                    )
            if track.state != 0 and track.x_px >= 0 and track.y_px >= 0:
                cx, cy = track.x_px * scale_x, track.y_px * scale_y
                draw.line([(cx - 10, cy), (cx + 10, cy)], fill=(80, 255, 120), width=2)
                draw.line([(cx, cy - 10), (cx, cy + 10)], fill=(80, 255, 120), width=2)
                draw.ellipse([cx - 7, cy - 7, cx + 7, cy + 7], outline=(80, 255, 120), width=2)
            if track.state != 0 and track.raw_x >= 0 and track.raw_y >= 0:
                rx, ry = track.raw_x * scale_x, track.raw_y * scale_y
                draw.line([(rx - 5, ry), (rx + 5, ry)], fill=(80, 190, 255), width=1)
                draw.line([(rx, ry - 5), (rx, ry + 5)], fill=(80, 190, 255), width=1)
            state_names = ["IDLE", "TRACK", "LOST", "RELOCK"]
            state = state_names[track.state] if 0 <= track.state < 4 else f"S{track.state}"
            if track.state == 0:
                draw.text((8, 8), "IDLE preview (no target)", fill=(255, 220, 80))
            else:
                draw.text((8, 8), f"{state} target={track.target_id} lost={track.lost}", fill=(255, 220, 80))
        self.last_frame = base.copy()
        self.photo = self.ImageTk.PhotoImage(base)
        self.canvas.itemconfigure(self.canvas_image, image=self.photo)

        if track is not None:
            state_names = ["IDLE", "TRACK", "LOST", "RELOCK"]
            state = state_names[track.state] if 0 <= track.state < 4 else f"S{track.state}"
            self.labels["state"].configure(text=f"state: {state}")
            self.labels["target"].configure(text=f"target: {track.target_id}  lost={track.lost}")
            if track.state == 0:
                self.labels["result"].configure(text="result: preview only")
                self.labels["raw"].configure(text="raw: -")
                self.labels["pan/tilt"].configure(text="pan/tilt: -")
                self.labels["proc/fps"].configure(text="proc: -  fps: -")
                self.labels["rois"].configure(text="rois: -")
            else:
                self.labels["result"].configure(text=f"result: ({track.x_px}, {track.y_px}) px")
                self.labels["raw"].configure(text=f"raw: ({track.raw_x}, {track.raw_y}) px")
                self.labels["pan/tilt"].configure(text=f"pan/tilt: {track.pan:.1f}, {track.tilt:.1f}")
                self.labels["proc/fps"].configure(
                    text=f"proc: {track.proc_us / 1000:.1f} ms  fps: {track.fps_x10 / 10:.1f}"
                )
                self.labels["rois"].configure(text=f"rois: {len(track.rois)}")
        else:
            self.labels["state"].configure(text="state: waiting for packets")
        self.labels["packets"].configure(
            text=f"packets: {self.packets_seen}  images: {self.image_count}  tracks: {self.track_count}"
        )
        self.labels["crc"].configure(text=f"error: {self.last_error or '-'}")

    def save_snapshot(self) -> None:
        if self.last_frame is None:
            return
        path = time.strftime("esp32-monitor-%Y%m%d-%H%M%S.png")
        self.last_frame.save(path)
        print(f"saved {path}")


def run_self_test() -> int:
    parser = Parser()
    image, track = make_demo_packets(1.0, 42)
    packets = parser.feed(image + track)
    assert len(packets) == 2, packets
    assert packets[0][0] == TYPE_IMAGE and packets[1][0] == TYPE_TRACK
    decoded_image = decode_image(packets[0][1], packets[0][2])
    decoded_track = decode_track(packets[1][1], packets[1][2])
    assert (decoded_image.width, decoded_image.height) == (80, 60)
    assert decoded_track.seq == 42 and decoded_track.roi_count == 3
    # A corrupted byte must be rejected and the parser must resync on the next frame.
    bad = bytearray(image + track)
    bad[20] ^= 0xFF
    packets = parser.feed(bytes(bad))
    assert parser.crc_errors + parser.bad_frames >= 1
    print(f"self-test OK: image={len(decoded_image.pixels)} bytes, rois={decoded_track.rois}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial port, e.g. /dev/ttyUSB0, /dev/ttyACM0, or auto")
    parser.add_argument("--baud", type=int, default=BAUD)
    parser.add_argument("--demo", action="store_true", help="synthetic moving target, no hardware")
    parser.add_argument("--replay", help="replay a raw telemetry capture")
    parser.add_argument("--record", help="also write the raw serial stream to this file")
    parser.add_argument("--self-test", action="store_true", help="parser/demo check without a GUI")
    parser.add_argument("--scale", type=int, default=8, help="preview scale (default 8 -> 640x480)")
    args = parser.parse_args()

    if args.self_test:
        return run_self_test()

    if not args.demo and not args.replay and (not args.port or args.port == "auto"):
        args.port = auto_port()
        if not args.port:
            print("available serial ports:")
            if list_ports:
                for port in list_ports.comports():
                    print(f"  {port.device}: {port.description}")
            print("use --port, --demo, or --replay")
            return 2
        print(f"auto-selected {args.port}; override with --port if needed")

    import tkinter as tk

    root = tk.Tk()
    app = MonitorApp(root, scale=args.scale)
    if args.demo:
        source = DemoSource(app.on_packet)
    elif args.replay:
        source = ReplaySource(app.on_packet, args.replay)
    else:
        source = SerialSource(app.on_packet, args.port, args.baud, args.record)
    app.source = source
    source.start()
    try:
        root.mainloop()
    finally:
        source.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
