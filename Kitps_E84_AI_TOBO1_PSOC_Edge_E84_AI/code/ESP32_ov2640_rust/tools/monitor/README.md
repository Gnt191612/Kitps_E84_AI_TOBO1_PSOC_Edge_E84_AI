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
cargo run --release --features 'telemetry self-test'
```

`self-test` enables the OV2640 colour bar and injects a TRACK command. For a
real H7-driven run use only `--features telemetry`. The feature is off in the
production build.

## Notes

- The preview is intentionally low resolution/rate so UART0 never competes with
  the H7 UART1 link.
- The overlay shows the three 16×16 ROIs (red), filtered result (green),
  unfiltered match (cyan), state, target id, pan/tilt and processing time.
- The packet format is documented in `docs/MONITORING.md`; the Python parser and
  the Rust encoder share the CRC-16/CCITT-FALSE definition.
