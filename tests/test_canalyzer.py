"""Automated test suite for CANAnalyzer Studio (gs_usb HW timestamps, CAN FD, DBC, IG & HTTP API)."""

from __future__ import annotations

import json
from pathlib import Path
import struct
import sys
import threading
import time
import urllib.request

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from canalyzer.dbc_engine import parse_dbc  # noqa: E402
from canalyzer.frame import CanFrame, format_asc_line, parse_asc_file, write_asc_header  # noqa: E402
from canalyzer.gs_usb_native import (  # noqa: E402
    GS_CAN_FLAG_BRS,
    GS_CAN_FLAG_FD,
    GS_USB_ECHO_ID_RX,
    BitTimingBounds,
    HwTimestampUnwrapper,
    pack_gs_host_frame,
    solve_bittiming,
    unpack_gs_host_frame,
)
from canalyzer.server import create_server  # noqa: E402
from canalyzer.session import MeasurementSession  # noqa: E402

SAMPLE_DBC = """VERSION "1.0"
BU_: ESP32_ECU Gateway BMS

BO_ 288 ECU_Status: 8 ESP32_ECU
 SG_ EcuOpMode : 0|4@1+ (1,0) [0|15] ""  Gateway
 SG_ VehicleSpeed : 8|16@1+ (0.01,0) [0|350] "km/h"  Gateway
 SG_ MotorTemp : 24|8@1+ (1,-40) [-40|215] "degC"  Gateway

BO_ 528 BMS_Telemetry_FD: 16 BMS
 SG_ PackVoltage : 7|16@0+ (0.1,0) [0|1000] "V"  ESP32_ECU,Gateway
 SG_ PackCurrent : 23|16@0- (0.1,0) [-1000|1000] "A"  ESP32_ECU,Gateway

BA_ "BusType" "CAN FD";
BA_ "VFrameFormat" BO_ 528 14;
BA_ "CANFD_BRS" BO_ 528 1;
BA_ "GenMsgCycleTime" BO_ 288 20;
BA_ "GenMsgCycleTime" BO_ 528 50;
VAL_ 288 EcuOpMode 3 "BOOTLOADER" 1 "RUN" 0 "INIT" ;
"""


def test_gs_usb_bittiming_solver_for_sh_c31a_stm32g4_and_f0() -> None:
    # STM32G431 (CANable 2.0 / DSD TECH SH-C31A): fclk_can = 160 MHz (FDCAN)
    nom_bounds = BitTimingBounds(tseg1_min=2, tseg1_max=256, tseg2_min=2, tseg2_max=128, sjw_max=128, brp_min=1, brp_max=512, brp_inc=1)
    data_bounds = BitTimingBounds(tseg1_min=1, tseg1_max=32, tseg2_min=1, tseg2_max=16, sjw_max=16, brp_min=1, brp_max=32, brp_inc=1)

    bt_500k = solve_bittiming(160_000_000, 500_000, nom_bounds, target_sample_point=0.875)
    tq = 1 + bt_500k.prop_seg + bt_500k.phase_seg1 + bt_500k.phase_seg2
    actual_500k = 160_000_000 / (bt_500k.brp * tq)
    assert abs(actual_500k - 500_000) < 500

    bt_2m = solve_bittiming(160_000_000, 2_000_000, data_bounds, target_sample_point=0.75)
    tq2 = 1 + bt_2m.prop_seg + bt_2m.phase_seg1 + bt_2m.phase_seg2
    actual_2m = 160_000_000 / (bt_2m.brp * tq2)
    assert abs(actual_2m - 2_000_000) < 2000

    bt_5m = solve_bittiming(160_000_000, 5_000_000, data_bounds, target_sample_point=0.75)
    tq5 = 1 + bt_5m.prop_seg + bt_5m.phase_seg1 + bt_5m.phase_seg2
    actual_5m = 160_000_000 / (bt_5m.brp * tq5)
    assert abs(actual_5m - 5_000_000) < 5000

    # Classic STM32F072 (48 MHz) at 500 kbps
    f0_bounds = BitTimingBounds(tseg1_min=1, tseg1_max=16, tseg2_min=1, tseg2_max=8, sjw_max=4, brp_min=1, brp_max=1024, brp_inc=1)
    bt_f0 = solve_bittiming(48_000_000, 500_000, f0_bounds)
    tqf = 1 + bt_f0.prop_seg + bt_f0.phase_seg1 + bt_f0.phase_seg2
    assert 48_000_000 // (bt_f0.brp * tqf) == 500_000


def test_gs_usb_pack_unpack_classic_fd_and_hw_timestamp_rollover() -> None:
    unwrapper = HwTimestampUnwrapper()
    # Anchor near 32-bit unsigned wrap boundary (~4294.967s)
    unwrapper.reset(0xFFFFFF00)
    assert unwrapper.unwrap(0xFFFFFF64) == pytest.approx(100e-6, abs=1e-9)
    # Rollover past 0xFFFFFFFF -> 0x00000100 (total delta = 0x200 = 512 µs)
    assert unwrapper.unwrap(0x00000100) == pytest.approx(512e-6, abs=1e-9)

    # 1. Pack & unpack Classic CAN with 1 µs HW timestamp (24 bytes)
    tx_classic = pack_gs_host_frame(0x120, bytes([1, 2, 3, 4]), echo_id=GS_USB_ECHO_ID_RX, fd_mode_active=False)
    assert len(tx_classic) == 20
    rx_classic_wire = tx_classic + struct.pack("<I", 0x00000200)
    f_cl = unpack_gs_host_frame(rx_classic_wire, channel_num=1, hw_ts_enabled=True, unwrapper=unwrapper)
    assert f_cl is not None
    assert f_cl.arb_id == 0x120 and f_cl.data == bytes([1, 2, 3, 4])
    assert f_cl.direction == "Rx" and f_cl.ts_source == "HW" and f_cl.is_fd is False
    assert f_cl.timestamp == pytest.approx(768e-6, abs=1e-9)

    # 2. Pack & unpack CAN FD 29-bit EXT + BRS + 16-byte payload + HW timestamp (80 bytes)
    payload16 = bytes(range(16))
    tx_fd = pack_gs_host_frame(
        0x18DA10F1,
        payload16,
        is_extended=True,
        is_fd=True,
        brs=True,
        echo_id=GS_USB_ECHO_ID_RX,
        fd_mode_active=True,
    )
    assert len(tx_fd) == 76
    rx_fd_wire = tx_fd + struct.pack("<I", 0x00000300)
    f_fd = unpack_gs_host_frame(rx_fd_wire, channel_num=2, hw_ts_enabled=True, unwrapper=unwrapper)
    assert f_fd is not None
    assert f_fd.channel == 2
    assert f_fd.arb_id == 0x18DA10F1 and f_fd.is_extended is True
    assert f_fd.is_fd is True and f_fd.brs is True
    assert f_fd.data == payload16
    assert f_fd.ts_source == "HW"
    assert f_fd.timestamp == pytest.approx(1024e-6, abs=1e-9)


def test_vector_asc_classic_and_canfd_roundtrip() -> None:
    f1 = CanFrame(channel=1, timestamp=0.012345, arb_id=0x120, data=bytes([0x01, 0x39, 0x30, 0x69, 0, 0, 0, 0]), direction="Rx")
    f2 = CanFrame(
        channel=2,
        timestamp=0.025000,
        arb_id=0x18DA10F1,
        data=bytes(range(16)),
        is_extended=True,
        is_fd=True,
        brs=True,
        direction="Tx",
        msg_name="Diag_Req",
    )
    asc_text = write_asc_header() + format_asc_line(f1) + format_asc_line(f2) + "End TriggerBlock\n"
    parsed = parse_asc_file(asc_text)
    assert len(parsed) == 2
    assert parsed[0].channel == 1 and parsed[0].arb_id == 0x120 and parsed[0].is_fd is False
    assert parsed[0].data == f1.data
    assert parsed[1].channel == 2 and parsed[1].arb_id == 0x18DA10F1 and parsed[1].is_extended is True
    assert parsed[1].is_fd is True and parsed[1].brs is True and parsed[1].direction == "Tx"
    assert parsed[1].data == f2.data


def test_multi_channel_session_ig_periodic_tx_dbc_decode_and_graphics() -> None:
    sess = MeasurementSession()
    sess.load_dbc_text(SAMPLE_DBC, name="TestVehicle")

    # Configure TWO simultaneous CAN channels connected to the same virtual bus (CAN 1 TX -> CAN 2 RX)
    sess.set_channels([
        {"channel_num": 1, "hardware_id": "vcan:0", "name": "CAN 1", "fd": True, "enabled": True},
        {"channel_num": 2, "hardware_id": "vcan:0", "name": "CAN 2", "fd": True, "enabled": True},
    ])
    sess.start()
    try:
        # Configure periodic CAN FD message on CAN 1 (every 20 ms)
        items = sess.add_or_update_ig({
            "name": "BMS_Telemetry_FD",
            "enabled": True,
            "channel": 1,
            "arb_id": 0x210,
            "is_fd": True,
            "brs": True,
            "dbc_name": "TestVehicle",
            "dbc_msg_name": "BMS_Telemetry_FD",
            "signal_values": {"PackVoltage": 405.5, "PackCurrent": -82.5},
            "encode_from_signals": True,
            "mode": "periodic",
            "cycle_ms": 20,
        })
        assert any(i["enabled"] and i["mode"] == "periodic" for i in items)

        time.sleep(0.18)

        st = sess.get_status()
        assert st["running"] is True
        ch1 = next(s for s in st["channel_stats"] if s["channel_num"] == 1)
        ch2 = next(s for s in st["channel_stats"] if s["channel_num"] == 2)
        assert ch1["hw_ts"] is True and ch2["hw_ts"] is True
        assert ch1["tx_count"] >= 3
        assert ch2["rx_count"] >= 3

        # Verify decoded signals & graphics time-series captured on CAN 2 RX
        series = sess.get_plot_series(["CAN2:BMS_Telemetry_FD.PackVoltage", "CAN2:BMS_Telemetry_FD.PackCurrent"], window_s=10.0)
        assert len(series["CAN2:BMS_Telemetry_FD.PackVoltage"]) >= 3
        assert abs(series["CAN2:BMS_Telemetry_FD.PackVoltage"][-1][1] - 405.5) < 0.05
        assert abs(series["CAN2:BMS_Telemetry_FD.PackCurrent"][-1][1] - (-82.5)) < 0.05
    finally:
        sess.stop()


def test_http_server_e2e_trace_ig_plot_and_exports(tmp_path: Path) -> None:
    dbc_file = tmp_path / "veh.dbc"
    dbc_file.write_text(SAMPLE_DBC, encoding="utf-8")

    srv = create_server(host="127.0.0.1", port=0, initial_dbc=dbc_file)
    port = srv.server_address[1]
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()

    def _get(path: str) -> bytes:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=3.0) as r:
            assert r.status == 200
            return r.read()

    def _post(path: str, payload: dict) -> dict:
        req = urllib.request.Request(
            f"http://127.0.0.1:{port}{path}",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=3.0) as r:
            assert r.status == 200
            return json.loads(r.read().decode("utf-8"))

    try:
        html = _get("/").decode("utf-8")
        assert "CANAnalyzer Studio" in html and "gfxCanvas" in html

        st = json.loads(_get("/api/state").decode("utf-8"))
        assert len(st["dbcs"]) == 1
        assert len(st["devices"]) >= 3  # at least vcan:0..2

        _post("/api/channels", {
            "channels": [{"channel_num": 1, "hardware_id": "vcan:0", "name": "CAN 1", "fd": True, "enabled": True}]
        })
        _post("/api/start", {})
        ig_res = _post("/api/ig/save", {
            "name": "ECU_Status",
            "channel": 1,
            "arb_id": 0x120,
            "dbc_name": "veh",
            "dbc_msg_name": "ECU_Status",
            "signal_values": {"EcuOpMode": 3, "VehicleSpeed": 92.5, "MotorTemp": 55.0},
            "encode_from_signals": True,
            "mode": "manual",
        })
        iid = ig_res["ig_items"][-1]["item_id"]
        _post("/api/ig/send", {"item_id": iid})
        time.sleep(0.08)

        asc_bytes = _get("/api/export-asc").decode("utf-8")
        assert "120" in asc_bytes and "Start of measurement" in asc_bytes

        csv_bytes = _get("/api/export-csv").decode("utf-8")
        assert "ECU_Status" in csv_bytes and "BOOTLOADER" in csv_bytes

        plot = _post("/api/plot", {"keys": ["CAN1:ECU_Status.VehicleSpeed"], "window_s": 30.0})
        assert len(plot["series"]["CAN1:ECU_Status.VehicleSpeed"]) >= 1
        assert abs(plot["series"]["CAN1:ECU_Status.VehicleSpeed"][-1][1] - 92.5) < 0.05

        _post("/api/stop", {})
    finally:
        srv.canalyzer_session.stop()  # type: ignore[attr-defined]
        srv.shutdown()
        srv.server_close()
        th.join(timeout=2.0)
