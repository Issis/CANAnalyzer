"""Vector CANalyzer Measurement Session Engine: multi-ch RX/TX, DBC decode, IG scheduler, Graphics & .asc."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path
import queue
import threading
import time
from typing import Any, Deque, Dict, List, Optional, TextIO, Tuple

from .backends import (
    BaseCanChannel,
    ChannelConfig,
    VirtualCanChannel,
    discover_all_interfaces,
    open_channel,
)
from .dbc_engine import DbcDatabase, DbcMessage, parse_dbc
from .frame import CanFrame, format_asc_line, parse_asc_file, write_asc_header


@dataclass
class IgMessageItem:
    item_id: str
    name: str = "TX_Frame"
    enabled: bool = True
    channel: int = 1
    arb_id: int = 0x100
    is_extended: bool = False
    is_fd: bool = False
    brs: bool = False
    is_rtr: bool = False
    data_hex: str = "00 00 00 00 00 00 00 00"
    dbc_name: str = ""
    dbc_msg_name: str = ""
    signal_values: Dict[str, Any] = field(default_factory=dict)
    mode: str = "periodic"       # "periodic" | "manual"
    cycle_ms: int = 100
    tx_count: int = 0
    _next_due: float = field(default=0.0, repr=False)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "item_id": self.item_id,
            "name": self.name,
            "enabled": self.enabled,
            "channel": self.channel,
            "arb_id": self.arb_id,
            "id_hex": f"0x{self.arb_id:08X}" if self.is_extended else f"0x{self.arb_id:03X}",
            "is_extended": self.is_extended,
            "is_fd": self.is_fd,
            "brs": self.brs,
            "is_rtr": self.is_rtr,
            "data_hex": self.data_hex,
            "dbc_name": self.dbc_name,
            "dbc_msg_name": self.dbc_msg_name,
            "signal_values": dict(self.signal_values),
            "mode": self.mode,
            "cycle_ms": self.cycle_ms,
            "tx_count": self.tx_count,
        }


class _LiveChannelRunner:
    def __init__(self, cfg: ChannelConfig) -> None:
        self.cfg = cfg
        self.driver: Optional[BaseCanChannel] = None
        self.thread: Optional[threading.Thread] = None
        self.status: str = "OFFLINE"
        self.error_msg: str = ""
        self.rx_count: int = 0
        self.tx_count: int = 0
        self.err_count: int = 0
        self.hw_ts_active: bool = False
        self.fd_active: bool = False
        self._recent_frames: Deque[Tuple[float, int, bool, bool]] = deque(maxlen=4000)


class MeasurementSession:
    """Central Vector CANalyzer-style engine driving Trace, Graphics, IG Block, Stats & Logging."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.running: bool = False
        self._stop_evt = threading.Event()
        self._seq: int = 0

        # Channels (default: CAN 1 on first physical gs_usb adapter if plugged in, else vcan:0)
        self.channel_configs: List[ChannelConfig] = []
        self._runners: Dict[int, _LiveChannelRunner] = {}

        # Loaded DBC databases (by name)
        self.dbcs: Dict[str, DbcDatabase] = {}

        # Trace buffers
        self.trace_ring: Deque[Dict[str, Any]] = deque(maxlen=15000)
        self.fixed_table: Dict[Tuple[int, int, bool, str], Dict[str, Any]] = {}
        self._last_ts_by_key: Dict[Tuple[int, int, bool, str], float] = {}

        # Signal watch & Graphics time-series ring buffers (key = "ch:Msg.Signal")
        self.signal_stats: Dict[str, Dict[str, Any]] = {}
        self.signal_series: Dict[str, Deque[Tuple[float, float]]] = {}

        # Interactive Generator (IG Block)
        self.ig_items: List[IgMessageItem] = []
        self._ig_seq: int = 1
        self._ig_thread: Optional[threading.Thread] = None

        # Built-in Demo traffic generator (for Virtual CAN offline testing)
        self.demo_enabled: bool = False
        self._demo_thread: Optional[threading.Thread] = None

        # Vector .asc Logger
        self.recording: bool = False
        self.record_path: str = ""
        self._record_fh: Optional[TextIO] = None

        # SSE real-time subscribers
        self._sse_subs: List["queue.Queue[Dict[str, Any]]"] = []
        self._sse_batch: List[Dict[str, Any]] = []
        self._sse_thread: Optional[threading.Thread] = None

        self._init_default_channels()

    def _init_default_channels(self) -> None:
        detected = discover_all_interfaces()
        phys = [d for d in detected if d["backend"] == "gs_usb" or str(d["backend"]).startswith("python-can")]
        if phys:
            for idx, dev in enumerate(phys, start=1):
                self.channel_configs.append(
                    ChannelConfig(
                        channel_num=idx,
                        hardware_id=str(dev["id"]),
                        name=f"CAN {idx} ({dev['name']})",
                        bitrate=500000,
                        fd=bool(dev.get("supports_fd", True)),
                        data_bitrate=2000000,
                    )
                )
        else:
            self.channel_configs.append(
                ChannelConfig(
                    channel_num=1,
                    hardware_id="vcan:0",
                    name="CAN 1 (Virtual Bus 0)",
                    bitrate=500000,
                    fd=True,
                    data_bitrate=2000000,
                )
            )

    # --- DBC Management ---
    def load_dbc_text(self, text: str, name: str, path: str = "") -> Dict[str, Any]:
        db = parse_dbc(text, name=name, path=path)
        with self._lock:
            self.dbcs[db.name] = db
            # Auto-seed example IG items if IG list is empty
            if not self.ig_items and db.messages:
                for m in db.messages[:3]:
                    vals = {s.name: s.start_value for s in m.signals}
                    raw = m.encode(vals)
                    self.ig_items.append(
                        IgMessageItem(
                            item_id=f"ig_{self._ig_seq}",
                            name=m.name,
                            enabled=False,
                            channel=self.channel_configs[0].channel_num if self.channel_configs else 1,
                            arb_id=m.frame_id,
                            is_extended=m.is_extended,
                            is_fd=m.is_fd,
                            brs=m.brs,
                            data_hex=" ".join(f"{b:02X}" for b in raw),
                            dbc_name=db.name,
                            dbc_msg_name=m.name,
                            signal_values=vals,
                            mode="periodic" if m.cycle_time_ms > 0 else "manual",
                            cycle_ms=m.cycle_time_ms if m.cycle_time_ms > 0 else 100,
                        )
                    )
                    self._ig_seq += 1
        return db.to_dict()

    def remove_dbc(self, name: str) -> None:
        with self._lock:
            self.dbcs.pop(name, None)
            for cfg in self.channel_configs:
                if cfg.dbc_name == name:
                    cfg.dbc_name = ""

    def _lookup_dbc_msg(self, channel_num: int, arb_id: int, is_extended: bool) -> Optional[DbcMessage]:
        runner = self._runners.get(channel_num)
        preferred = runner.cfg.dbc_name if runner else ""
        if preferred and preferred in self.dbcs:
            hit = self.dbcs[preferred].lookup(arb_id, is_extended)
            if hit is not None:
                return hit
        for db in self.dbcs.values():
            hit = db.lookup(arb_id, is_extended)
            if hit is not None:
                return hit
        return None

    # --- Channel Configuration ---
    def set_channels(self, cfg_dicts: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        was_running = self.running
        if was_running:
            self.stop()
        with self._lock:
            self.channel_configs = [ChannelConfig.from_dict(c) for c in cfg_dicts]
            for i, c in enumerate(self.channel_configs, start=1):
                if c.channel_num <= 0:
                    c.channel_num = i
        if was_running:
            self.start()
        return [c.to_dict() for c in self.channel_configs]

    # --- Measurement Start / Stop ---
    def start(self) -> Dict[str, Any]:
        with self._lock:
            if self.running:
                return self.get_status()
            self._stop_evt.clear()
            self._runners.clear()

            for cfg in self.channel_configs:
                if not cfg.enabled:
                    continue
                runner = _LiveChannelRunner(cfg)
                try:
                    drv = open_channel(cfg)
                    runner.driver = drv
                    runner.status = "ONLINE"
                    runner.hw_ts_active = drv.hw_ts_active
                    runner.fd_active = drv.fd_active
                except Exception as exc:
                    runner.status = "ERROR"
                    runner.error_msg = str(exc)
                self._runners[cfg.channel_num] = runner

            self.running = True
            for runner in self._runners.values():
                if runner.driver is not None:
                    t = threading.Thread(target=self._rx_loop, args=(runner,), daemon=True)
                    runner.thread = t
                    t.start()

            self._ig_thread = threading.Thread(target=self._ig_scheduler_loop, daemon=True)
            self._ig_thread.start()

            self._sse_thread = threading.Thread(target=self._sse_flush_loop, daemon=True)
            self._sse_thread.start()

            if self.demo_enabled:
                self._start_demo_thread()

            return self.get_status()

    def stop(self) -> Dict[str, Any]:
        self._stop_evt.set()
        with self._lock:
            self.running = False
            runners = list(self._runners.values())
        # Join RX/IG/Demo/SSE threads BEFORE closing USB drivers so no libusb_bulk_transfer
        # is in flight when libusb_release_interface() runs (otherwise macOS keeps USB claimed!).
        for r in runners:
            if r.thread is not None:
                r.thread.join(timeout=1.0)
        if self._ig_thread is not None:
            self._ig_thread.join(timeout=1.0)
        if self._demo_thread is not None:
            self._demo_thread.join(timeout=1.0)
            self._demo_thread = None
        if self._sse_thread is not None:
            self._sse_thread.join(timeout=1.0)
        for r in runners:
            if r.driver is not None:
                try:
                    r.driver.close()
                except Exception:
                    pass
                r.driver = None
                r.status = "OFFLINE"
        self.stop_recording()
        return self.get_status()

    def clear_trace(self) -> None:
        with self._lock:
            self.trace_ring.clear()
            self.fixed_table.clear()
            self._last_ts_by_key.clear()
            self.signal_stats.clear()
            self.signal_series.clear()
            self._seq = 0
            for r in self._runners.values():
                r.rx_count = 0
                r.tx_count = 0
                r.err_count = 0
                r._recent_frames.clear()
        self._broadcast_event({"type": "cleared"})

    # --- Frame Ingestion (Hardware RX / TX Echo / Replay) ---
    def _ingest_frame(self, frame: CanFrame, runner: Optional[_LiveChannelRunner] = None) -> None:
        with self._lock:
            self._seq += 1
            frame.seq = self._seq
            key = (frame.channel, frame.arb_id, frame.is_extended, frame.direction)
            prev_ts = self._last_ts_by_key.get(key)
            frame.delta_ms = ((frame.timestamp - prev_ts) * 1000.0) if prev_ts is not None else 0.0
            self._last_ts_by_key[key] = frame.timestamp

            # Decode with DBC if matched
            dbc_msg = self._lookup_dbc_msg(frame.channel, frame.arb_id, frame.is_extended)
            if dbc_msg is not None and not frame.is_error and not frame.is_rtr:
                frame.msg_name = dbc_msg.name
                frame.decoded = dbc_msg.decode(frame.data)

            # Update channel statistics
            if runner is not None:
                if frame.is_error:
                    runner.err_count += 1
                elif frame.direction == "Tx":
                    runner.tx_count += 1
                else:
                    runner.rx_count += 1
                runner._recent_frames.append((time.monotonic(), len(frame.data), frame.is_fd, frame.brs))

            fdict = frame.to_dict()
            self.trace_ring.append(fdict)
            self.fixed_table[key] = fdict

            # Update signal watch stats & graphics time-series buffers
            if frame.decoded:
                for sname, sdata in frame.decoded.items():
                    sig_key = f"CAN{frame.channel}:{frame.msg_name}.{sname}"
                    phys = sdata["phys"]
                    if isinstance(phys, (int, float)):
                        st = self.signal_stats.get(sig_key)
                        if st is None:
                            self.signal_stats[sig_key] = {
                                "key": sig_key,
                                "channel": frame.channel,
                                "message": frame.msg_name,
                                "signal": sname,
                                "unit": sdata.get("unit", ""),
                                "cur": phys,
                                "raw": sdata["raw"],
                                "enum": sdata.get("enum"),
                                "min": phys,
                                "max": phys,
                                "count": 1,
                                "last_ts": frame.timestamp,
                                "hz": 0.0,
                            }
                        else:
                            dt = frame.timestamp - st["last_ts"]
                            if dt > 0.0001:
                                inst_hz = 1.0 / dt
                                st["hz"] = round((st["hz"] * 0.7 + inst_hz * 0.3) if st["hz"] > 0 else inst_hz, 1)
                            st["cur"] = phys
                            st["raw"] = sdata["raw"]
                            st["enum"] = sdata.get("enum")
                            st["min"] = min(st["min"], phys)
                            st["max"] = max(st["max"], phys)
                            st["count"] += 1
                            st["last_ts"] = frame.timestamp

                        series = self.signal_series.get(sig_key)
                        if series is None:
                            series = deque(maxlen=25000)
                            self.signal_series[sig_key] = series
                        elif series and frame.timestamp < series[-1][0] - 1.0:
                            series.clear()
                        series.append((frame.timestamp, float(phys)))

            # Write to .asc log if recording
            if self.recording and self._record_fh is not None:
                try:
                    self._record_fh.write(format_asc_line(frame))
                except Exception:
                    pass

            self._sse_batch.append(fdict)

    def _rx_loop(self, runner: _LiveChannelRunner) -> None:
        while not self._stop_evt.is_set() and runner.driver is not None:
            try:
                frame = runner.driver.recv(timeout_ms=50)
                if frame is not None:
                    self._ingest_frame(frame, runner=runner)
            except Exception as exc:
                runner.error_msg = str(exc)
                time.sleep(0.05)

    # --- TX & Interactive Generator (IG Block) ---
    def send_frame(
        self,
        channel: int,
        arb_id: int,
        data: bytes,
        is_extended: bool = False,
        is_fd: bool = False,
        brs: bool = False,
        is_rtr: bool = False,
    ) -> None:
        with self._lock:
            runner = self._runners.get(channel)
            if runner is None or runner.driver is None:
                raise RuntimeError(f"CAN channel {channel} is not online")
            drv = runner.driver
        drv.send(arb_id=arb_id, data=data, is_extended=is_extended, is_fd=is_fd, brs=brs, is_rtr=is_rtr)

    def _resolve_ig_payload(self, item: IgMessageItem) -> bytes:
        if item.dbc_msg_name:
            for db in self.dbcs.values():
                for m in db.messages:
                    if m.name == item.dbc_msg_name and (not item.dbc_name or db.name == item.dbc_name):
                        raw = m.encode(item.signal_values)
                        item.data_hex = " ".join(f"{b:02X}" for b in raw)
                        return raw
        clean = "".join(ch for ch in item.data_hex if ch in "0123456789abcdefABCDEF")
        if len(clean) % 2 != 0:
            clean += "0"
        return bytes.fromhex(clean) if clean else b""

    def add_or_update_ig(self, payload: Dict[str, Any]) -> List[Dict[str, Any]]:
        with self._lock:
            iid = str(payload.get("item_id", "")).strip()
            existing = next((x for x in self.ig_items if x.item_id == iid), None) if iid else None
            if existing is None:
                iid = f"ig_{self._ig_seq}"
                self._ig_seq += 1
                existing = IgMessageItem(item_id=iid)
                self.ig_items.append(existing)

            if "name" in payload:
                existing.name = str(payload["name"]).strip() or existing.name
            if "enabled" in payload:
                existing.enabled = bool(payload["enabled"])
            if "channel" in payload:
                existing.channel = int(payload["channel"])
            if "arb_id" in payload:
                raw_id = payload["arb_id"]
                existing.arb_id = int(raw_id, 0) if isinstance(raw_id, str) else int(raw_id)
            if "is_extended" in payload:
                existing.is_extended = bool(payload["is_extended"])
            if "is_fd" in payload:
                existing.is_fd = bool(payload["is_fd"])
            if "brs" in payload:
                existing.brs = bool(payload["brs"])
            if "is_rtr" in payload:
                existing.is_rtr = bool(payload["is_rtr"])
            if "dbc_name" in payload:
                existing.dbc_name = str(payload["dbc_name"])
            if "dbc_msg_name" in payload:
                existing.dbc_msg_name = str(payload["dbc_msg_name"])
            if "signal_values" in payload and isinstance(payload["signal_values"], dict):
                existing.signal_values = dict(payload["signal_values"])
            if "data_hex" in payload and not payload.get("encode_from_signals"):
                existing.data_hex = str(payload["data_hex"])
            if payload.get("encode_from_signals") or (existing.dbc_msg_name and "signal_values" in payload):
                self._resolve_ig_payload(existing)
            if "mode" in payload:
                existing.mode = "periodic" if payload["mode"] == "periodic" else "manual"
            if "cycle_ms" in payload:
                existing.cycle_ms = max(1, int(payload["cycle_ms"]))
            existing._next_due = 0.0
            return [x.to_dict() for x in self.ig_items]

    def delete_ig(self, item_id: str) -> List[Dict[str, Any]]:
        with self._lock:
            self.ig_items = [x for x in self.ig_items if x.item_id != item_id]
            return [x.to_dict() for x in self.ig_items]

    def send_ig_once(self, item_id: str) -> Dict[str, Any]:
        with self._lock:
            item = next((x for x in self.ig_items if x.item_id == item_id), None)
            if item is None:
                raise ValueError(f"Unknown IG item: {item_id}")
            raw = self._resolve_ig_payload(item)
        self.send_frame(
            channel=item.channel,
            arb_id=item.arb_id,
            data=raw,
            is_extended=item.is_extended,
            is_fd=item.is_fd,
            brs=item.brs,
            is_rtr=item.is_rtr,
        )
        with self._lock:
            item.tx_count += 1
            return item.to_dict()

    def _ig_scheduler_loop(self) -> None:
        while not self._stop_evt.is_set():
            now = time.monotonic()
            due: List[Tuple[IgMessageItem, bytes]] = []
            with self._lock:
                for item in self.ig_items:
                    if not item.enabled or item.mode != "periodic":
                        continue
                    if item._next_due <= 0.0:
                        item._next_due = now
                    if now >= item._next_due:
                        raw = self._resolve_ig_payload(item)
                        due.append((item, raw))
                        step = max(0.001, item.cycle_ms / 1000.0)
                        item._next_due = now + step
            for item, raw in due:
                try:
                    self.send_frame(
                        channel=item.channel,
                        arb_id=item.arb_id,
                        data=raw,
                        is_extended=item.is_extended,
                        is_fd=item.is_fd,
                        brs=item.brs,
                        is_rtr=item.is_rtr,
                    )
                    with self._lock:
                        item.tx_count += 1
                except Exception:
                    pass
            time.sleep(0.002)

    # --- Built-In Virtual Bus Demo Traffic (for immediate offline testing of Trace & Graphics) ---
    def set_demo_enabled(self, enabled: bool) -> bool:
        with self._lock:
            self.demo_enabled = bool(enabled)
            if self.running and self.demo_enabled and (self._demo_thread is None or not self._demo_thread.is_alive()):
                self._start_demo_thread()
            return self.demo_enabled

    def _start_demo_thread(self) -> None:
        self._demo_thread = threading.Thread(target=self._demo_traffic_loop, daemon=True)
        self._demo_thread.start()

    def _demo_traffic_loop(self) -> None:
        t0 = time.monotonic()
        alive = 0
        tick = 0
        while not self._stop_evt.is_set() and self.demo_enabled:
            t = time.monotonic() - t0
            with self._lock:
                v_runners = [r for r in self._runners.values() if isinstance(r.driver, VirtualCanChannel)]
                ecu_msg = self._lookup_dbc_msg(v_runners[0].cfg.channel_num, 0x120, False) if v_runners else None
                bms_msg = self._lookup_dbc_msg(v_runners[0].cfg.channel_num, 0x210, False) if v_runners else None
            if v_runners:
                vdrv = v_runners[0].driver
                assert isinstance(vdrv, VirtualCanChannel)
                speed = max(0.0, 65.0 + 55.0 * math.sin(t * 0.45) + 12.0 * math.sin(t * 1.7))
                temp = 48.0 + 18.0 * math.sin(t * 0.15)
                gear = 3 if speed > 10 else 0
                alive = (alive + 1) & 0x0F
                if ecu_msg is not None:
                    p1 = ecu_msg.encode({
                        "EcuOpMode": 1,
                        "AliveCounter": alive,
                        "VehicleSpeed": speed,
                        "MotorTemp": temp,
                        "GearPosition": gear,
                        "BrakePressed": 1 if math.cos(t * 0.45) < -0.5 else 0,
                    })
                    vdrv.inject_rx(0x120, p1, is_fd=False)
                if tick % 2 == 0 and bms_msg is not None:
                    pack_v = 398.0 + 8.5 * math.cos(t * 0.3)
                    pack_i = 120.0 * math.sin(t * 0.6) - 20.0
                    soc = max(10.0, 82.0 - t * 0.05)
                    p2 = bms_msg.encode({
                        "PackVoltage": pack_v,
                        "PackCurrent": pack_i,
                        "StateOfCharge": soc,
                        "ContactorState": 2,
                        "CellMaxTemp": 32.0 + 4.0 * math.sin(t * 0.2),
                        "CellMinVoltage": 3.72 + 0.08 * math.cos(t * 0.3),
                    })
                    vdrv.inject_rx(0x210, p2, is_fd=True, brs=True)
            tick += 1
            time.sleep(0.025)

    # --- Vector .asc Recording & Replay ---
    def start_recording(self, path: Path) -> str:
        with self._lock:
            self.stop_recording()
            path.parent.mkdir(parents=True, exist_ok=True)
            fh = path.open("w", encoding="utf-8")
            fh.write(write_asc_header())
            fh.flush()
            self._record_fh = fh
            self.record_path = str(path.resolve())
            self.recording = True
            return self.record_path

    def stop_recording(self) -> None:
        with self._lock:
            if self._record_fh is not None:
                try:
                    self._record_fh.write("End TriggerBlock\n")
                    self._record_fh.close()
                except Exception:
                    pass
                self._record_fh = None
            self.recording = False

    def replay_asc_text(self, text: str) -> int:
        """Load & decode all frames from a Vector .asc trace into Trace & Graphics immediately."""
        frames = parse_asc_file(text)
        for f in frames:
            self._ingest_frame(f, runner=self._runners.get(f.channel))
        return len(frames)

    # --- Statistics & Snapshots ---
    def _compute_channel_stats(self, runner: _LiveChannelRunner) -> Dict[str, Any]:
        now = time.monotonic()
        cutoff = now - 1.0
        while runner._recent_frames and runner._recent_frames[0][0] < cutoff:
            runner._recent_frames.popleft()
        fps = len(runner._recent_frames)
        r_arb = max(1, runner.cfg.bitrate)
        r_data = max(1, runner.cfg.data_bitrate)
        total_us = 0.0
        for _, dlen, is_fd, brs in runner._recent_frames:
            if is_fd:
                rd = r_data if brs else r_arb
                total_us += ((42.0 / r_arb) + ((dlen * 8 + 31) / rd)) * 1e6
            else:
                total_us += ((55.0 + dlen * 8) / r_arb) * 1e6
        bus_load = min(100.0, total_us / 1e4)
        return {
            "channel_num": runner.cfg.channel_num,
            "name": runner.cfg.name or f"CAN {runner.cfg.channel_num}",
            "hardware_id": runner.cfg.hardware_id,
            "status": runner.status,
            "error_msg": runner.error_msg,
            "bitrate": runner.cfg.bitrate,
            "fd": runner.fd_active,
            "data_bitrate": runner.cfg.data_bitrate,
            "hw_ts": runner.hw_ts_active,
            "rx_count": runner.rx_count,
            "tx_count": runner.tx_count,
            "err_count": runner.err_count,
            "fps": fps,
            "bus_load_pct": round(bus_load, 2),
        }

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            ch_stats = [self._compute_channel_stats(r) for r in self._runners.values()]
            return {
                "running": self.running,
                "demo_enabled": self.demo_enabled,
                "recording": self.recording,
                "record_path": self.record_path,
                "channels": [c.to_dict() for c in self.channel_configs],
                "channel_stats": ch_stats,
                "dbcs": [d.to_dict() for d in self.dbcs.values()],
                "ig_items": [i.to_dict() for i in self.ig_items],
                "trace_count": len(self.trace_ring),
                "signal_stats": list(self.signal_stats.values()),
            }

    def get_plot_series(self, keys: List[str], window_s: float = 30.0) -> Dict[str, List[List[float]]]:
        with self._lock:
            out: Dict[str, List[List[float]]] = {}
            for k in keys:
                dq = self.signal_series.get(k)
                if not dq:
                    out[k] = []
                    continue
                if window_s <= 0:
                    out[k] = [[round(t, 6), v] for t, v in dq]
                else:
                    t_max = dq[-1][0]
                    t_min = t_max - window_s
                    out[k] = [[round(t, 6), v] for t, v in dq if t >= t_min]
            return out

    # --- SSE Streaming ---
    def subscribe_sse(self) -> "queue.Queue[Dict[str, Any]]":
        q: "queue.Queue[Dict[str, Any]]" = queue.Queue(maxsize=200)
        with self._lock:
            self._sse_subs.append(q)
        return q

    def unsubscribe_sse(self, q: "queue.Queue[Dict[str, Any]]") -> None:
        with self._lock:
            if q in self._sse_subs:
                self._sse_subs.remove(q)

    def _broadcast_event(self, evt: Dict[str, Any]) -> None:
        with self._lock:
            subs = list(self._sse_subs)
        for q in subs:
            try:
                q.put_nowait(evt)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(evt)
                except queue.Empty:
                    pass

    def _sse_flush_loop(self) -> None:
        last_stats = 0.0
        while not self._stop_evt.is_set():
            time.sleep(0.035)  # ~28 FPS smooth live batching
            batch: List[Dict[str, Any]] = []
            with self._lock:
                if self._sse_batch:
                    batch = self._sse_batch
                    self._sse_batch = []
            if batch:
                self._broadcast_event({"type": "frames", "frames": batch[-250:]})
            now = time.monotonic()
            if now - last_stats >= 0.4:
                last_stats = now
                with self._lock:
                    stats = [self._compute_channel_stats(r) for r in self._runners.values()]
                    sig_stats = list(self.signal_stats.values())
                    ig_counts = {x.item_id: x.tx_count for x in self.ig_items}
                self._broadcast_event({
                    "type": "stats",
                    "channel_stats": stats,
                    "signal_stats": sig_stats,
                    "ig_counts": ig_counts,
                })
