# CANAnalyzer Studio — Vector CANalyzer-Style CAN / CAN FD Analyzer

Multi-channel **Classic CAN & CAN FD** desktop Web Studio inspired by **Vector CANalyzer**, featuring **native `gs_usb` / `candleLight` USB support** (plug-and-play with **DSD TECH SH-C31A** / CANable 2.0 adapters via `libusb-1.0`, zero mandatory pip installs), true **1 µs hardware RX timestamps**, **Vector `.dbc` decoding**, **live multi-signal Graphics oscilloscope**, **Interactive Generator (periodic & manual TX)**, and **Vector `.asc` logging & replay**.

## Supported Hardware Interfaces

- **DSD TECH SH-C31A / CANable 2.0 / `candleLight` (`VID 0x1D50 : PID 0x606F`)** — Native `ctypes → libusb-1.0` `gs_usb` driver:
  - Open **as many connected USB adapters simultaneously** as plugged in (`CAN 1`, `CAN 2`, `CAN 3`…).
  - Supports **Classic CAN (0..8 B)** and **CAN FD (0..64 B + BRS)** with automatic bit-timing calculation from device `fclk_can`.
  - Extracts true **1 µs hardware SOF timestamps** (`GS_CAN_MODE_HW_TIMESTAMP`) unwrapped to monotonic 64-bit seconds.
- **Optional `python-can` Backends** (`candle`, `socketcan`, `pcan`, `vector`, `slcan`) when installed.
- **Multi-Channel Virtual CAN / CAN FD Bus (`vcan:0..2`)** + **Demo Bus** generator for offline bench testing.

## Vector CANalyzer-Style Windows

1. **Measurement Setup (Multi-Channel Sidebar)**: Scan & configure N CAN interfaces independently (Arb Bitrate, FD Data Bitrate, CAN FD, Listen-Only, per-channel `.dbc`).
2. **Trace Window**: **Chronological** & **Fixed (Overwrite)** modes, hardware timestamp (`HW` badge) + `Δt (ms)`, live filters, expandable DBC signal tree per row, export to Vector `.asc` & `.csv`.
3. **Graphics Window (Live Oscilloscope)**: High-DPI multi-signal waveform plotter with auto/manual Y scaling, `5s..120s` rolling window, interactive crosshair readout, and min/max/current legend.
4. **Interactive Generator (IG Block)**: Add frames from any loaded `.dbc` or raw hex; edit DBC physical values / ENUMs live; trigger manually or cyclically (`Cycle ms`) on any channel.
5. **Data Watch & Bus Statistics**: Per-channel Bus Load %, frames/s, Rx/Tx/Error counts, HW timestamp indicator, and live decoded signal watch table.

## Quick Start

```bash
# Launch CANAnalyzer Studio (opens automatically in browser)
bash launch_canalyzer.sh

# Or launch with a specific Vector .dbc file
bash launch_canalyzer.sh --dbc ../CANDatabaseEditor/examples/esp32_vehicle_example.dbc

# Run automated test suite
pytest -v tests/test_canalyzer.py
```

> **SH-C31A Hardware Tip**: Remember to switch the onboard `120Ω` termination switch ON when your SH-C31A sits at an end of the physical CAN bus. On macOS, `libusb` (`brew install libusb`) is used directly without kernel extensions.
