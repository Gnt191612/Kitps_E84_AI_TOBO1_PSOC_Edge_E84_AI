# ESP32-S3 tracker monitor

PC-side preview for the optional `telemetry` feature. The firmware sends an
80×60 grayscale preview at about 5 fps and a 58-byte tracking packet for every
processed frame over UART0 (GPIO43, the board's USB-UART port) at 921600 8N1.

## Install

```bash
python3 -m pip install -r tools/monitor/requirements.txt
```

Tkinter is part of the standard Python installation on Windows/macOS; on Linux
install `python3-tk` if missing. Linux serial permissions usually require
`sudo usermod -aG dialout $USER` and a re-login.

## Run

```bash
# synthetic moving target, no hardware
python3 tools/monitor/monitor.py --demo

# live board (USB-UART port, not the native USB/JTAG port)
python3 tools/monitor/monitor.py --port /dev/ttyUSB0
python3 tools/monitor/monitor.py --port COM5

# save raw stream and replay it later
python3 tools/monitor/monitor.py --port /dev/ttyUSB0 --record capture.bin
python3 tools/monitor/monitor.py --replay capture.bin

# protocol/UI parser check without opening a window
python3 tools/monitor/monitor.py --self-test
```

Keys: `s` saves the current annotated frame as PNG, `q` quits.

## Firmware

```bash
source ~/export-esp.sh

# Idle preview: real camera, no H7 required
cargo run --release --features idle-preview

# Higher quality: full 160x120 grayscale (~2.5 fps over 921600)
cargo run --release --features 'idle-preview preview-hires'

# Recommended: USB Serial/JTAG CDC, 160x120 at ~12.5 fps
cargo run --release --features 'idle-preview preview-hires telemetry-usb'
# PC: --port /dev/ttyACM0 (baud is ignored by USB CDC)

# RGB565 colour + automatic TRACK after 3 s (real camera, full-frame scan)
cargo run --release --features 'idle-preview preview-color preview-track'

# Guaranteed tracking demo: colour bar + TRACK
cargo run --release --features 'idle-preview preview-color preview-track self-test'

# ZNCC P2 prototype
cargo run --release --features 'idle-preview preview-color preview-track roi-gray zncc'

# Colour bar + injected TRACK for link/tracker testing
cargo run --release --features 'idle-preview self-test'
```

## 串口选择

| 固件 feature | 传输 | monitor 端口 |
|---|---|---|
| `telemetry` | UART0 / CH340 | `/dev/ttyUSB0`（Windows `COMx`） |
| `telemetry-usb` | 原生 USB CDC | `/dev/ttyACM0` |

`preview-track,telemetry` 必须用 CH340 的 `/dev/ttyUSB0`；如果只接了原生 USB，
改用 `preview-track,telemetry-usb` 并指定 `/dev/ttyACM0`。monitor 不传 `--port`
时会自动选一个存在的端口，并在 3 秒没有数据时打印提示。

`idle-preview` implies `telemetry`. It keeps sending an 80x60 preview while the
tracker is Idle, with a `state=0` status packet so the UI hides ROI/result
overlays. For an H7-driven run use `--features telemetry`; production builds
keep the feature off.

## Notes

- The preview is intentionally low resolution/rate so UART0 never competes with
  the H7 UART1 link.
- The overlay shows the three 16×16 ROIs (red), filtered result (green),
  unfiltered match (cyan), state, target id, pan/tilt and processing time.
- The packet format is documented in `docs/MONITORING.md`; the Python parser and
  the Rust encoder share the CRC-16/CCITT-FALSE definition.
