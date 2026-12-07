"""Unified multi-channel CAN / CAN FD hardware backend registry (gs_usb, python-can, Virtual Bus)."""

from __future__ import annotations

from dataclasses import dataclass
import glob
import queue
import threading
import time
from typing import Any, Dict, List, Optional

from .frame import CanFrame, pad_fd_payload
from .gs_usb_native import (
    HwTimestampUnwrapper,
    NativeGsUsbChannel,
    discover_gs_usb_devices,
)


@dataclass
class ChannelConfig:
    channel_num: int          # 1-based CANalyzer channel (CAN 1, CAN 2, ...)
    hardware_id: str          # e.g. "gs_usb:20:5:0", "vcan:0", "pycan:candle:0", "pycan:socketcan:can0"
    name: str = ""
    bitrate: int = 500000
    fd: bool = True
    data_bitrate: int = 2000000
    listen_only: bool = False
    one_shot: bool = False
    loopback: bool = False
    dbc_name: str = ""        # Optional per-channel DBC assignment (empty = use global/all)
    enabled: bool = True

    def to_dict(self) -> Dict[str, Any]:
        return {
            "channel_num": self.channel_num,
            "hardware_id": self.hardware_id,
            "name": self.name or f"CAN {self.channel_num}",
            "bitrate": self.bitrate,
            "fd": self.fd,
            "data_bitrate": self.data_bitrate,
            "listen_only": self.listen_only,
            "one_shot": self.one_shot,
            "loopback": self.loopback,
            "dbc_name": self.dbc_name,
            "enabled": self.enabled,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "ChannelConfig":
        return cls(
            channel_num=int(data.get("channel_num", 1)),
            hardware_id=str(data.get("hardware_id", "vcan:0")),
            name=str(data.get("name", "")),
            bitrate=int(data.get("bitrate", 500000)),
            fd=bool(data.get("fd", True)),
            data_bitrate=int(data.get("data_bitrate", 2000000)),
            listen_only=bool(data.get("listen_only", False)),
            one_shot=bool(data.get("one_shot", False)),
            loopback=bool(data.get("loopback", False)),
            dbc_name=str(data.get("dbc_name", "")),
            enabled=bool(data.get("enabled", True)),
        )


class BaseCanChannel:
    """Common interface for all live hardware & virtual CAN channels."""

    channel_num: int = 1
    fd_active: bool = False
    hw_ts_active: bool = False

    def send(
        self,
        arb_id: int,
        data: bytes,
        is_extended: bool = False,
        is_fd: bool = False,
        brs: bool = False,
        is_rtr: bool = False,
    ) -> None:
        raise NotImplementedError

    def recv(self, timeout_ms: int = 100) -> Optional[CanFrame]:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError


# --- In-Process Virtual CAN / CAN FD Bus Hub (for multi-channel loopback & offline demo) ---

class _VirtualBusHub:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._peers: Dict[str, List["VirtualCanChannel"]] = {}
        self._t0_ns = time.monotonic_ns()

    def register(self, bus_key: str, ch: "VirtualCanChannel") -> None:
        with self._lock:
            self._peers.setdefault(bus_key, []).append(ch)

    def unregister(self, bus_key: str, ch: "VirtualCanChannel") -> None:
        with self._lock:
            lst = self._peers.get(bus_key, [])
            if ch in lst:
                lst.remove(ch)

    def hw_us_now(self) -> int:
        return ((time.monotonic_ns() - self._t0_ns) // 1000) & 0xFFFFFFFF

    def publish(self, bus_key: str, sender: Optional["VirtualCanChannel"], frame_kwargs: Dict[str, Any]) -> None:
        raw_us = self.hw_us_now()
        with self._lock:
            targets = list(self._peers.get(bus_key, []))
        for ch in targets:
            is_tx_echo = sender is ch
            if is_tx_echo and not ch.echo_tx:
                continue
            ts = ch._unwrapper.unwrap(raw_us)
            f = CanFrame(
                channel=ch.channel_num,
                timestamp=ts,
                direction="Tx" if is_tx_echo else "Rx",
                ts_source="HW",
                hw_raw_us=raw_us,
                **frame_kwargs,
            )
            ch._enqueue(f)


VIRTUAL_HUB = _VirtualBusHub()


class VirtualCanChannel(BaseCanChannel):
    """Virtual CAN / CAN FD channel with simulated 1 µs hardware timer and multi-channel bus sharing."""

    def __init__(self, channel_num: int, bus_key: str = "vcan:0", fd: bool = True, echo_tx: bool = True) -> None:
        self.channel_num = channel_num
        self.bus_key = bus_key
        self.fd_active = fd
        self.hw_ts_active = True
        self.echo_tx = echo_tx
        self._q: "queue.Queue[CanFrame]" = queue.Queue(maxsize=4096)
        self._unwrapper = HwTimestampUnwrapper()
        self._unwrapper.reset(VIRTUAL_HUB.hw_us_now())
        self._closed = False
        VIRTUAL_HUB.register(bus_key, self)

    def _enqueue(self, frame: CanFrame) -> None:
        if self._closed:
            return
        try:
            self._q.put_nowait(frame)
        except queue.Full:
            try:
                self._q.get_nowait()
                self._q.put_nowait(frame)
            except queue.Empty:
                pass

    def inject_rx(
        self,
        arb_id: int,
        data: bytes,
        is_extended: bool = False,
        is_fd: bool = False,
        brs: bool = False,
    ) -> None:
        raw_us = VIRTUAL_HUB.hw_us_now()
        ts = self._unwrapper.unwrap(raw_us)
        padded = pad_fd_payload(data, is_fd=(is_fd and self.fd_active))
        self._enqueue(
            CanFrame(
                channel=self.channel_num,
                timestamp=ts,
                arb_id=arb_id,
                data=padded,
                is_extended=is_extended,
                is_fd=(is_fd and self.fd_active),
                brs=(brs and self.fd_active),
                direction="Rx",
                ts_source="HW",
                hw_raw_us=raw_us,
            )
        )

    def send(
        self,
        arb_id: int,
        data: bytes,
        is_extended: bool = False,
        is_fd: bool = False,
        brs: bool = False,
        is_rtr: bool = False,
    ) -> None:
        if self._closed:
            raise RuntimeError("Virtual CAN channel closed")
        padded = pad_fd_payload(data, is_fd=(is_fd and self.fd_active))
        VIRTUAL_HUB.publish(
            self.bus_key,
            sender=self,
            frame_kwargs={
                "arb_id": arb_id,
                "data": padded,
                "is_extended": is_extended,
                "is_fd": (is_fd and self.fd_active),
                "brs": (brs and self.fd_active),
                "is_rtr": is_rtr,
            },
        )

    def recv(self, timeout_ms: int = 100) -> Optional[CanFrame]:
        if self._closed:
            return None
        try:
            return self._q.get(timeout=max(0.001, timeout_ms / 1000.0))
        except queue.Empty:
            return None

    def close(self) -> None:
        self._closed = True
        VIRTUAL_HUB.unregister(self.bus_key, self)


class PythonCanChannel(BaseCanChannel):
    """Bridge to optional `python-can` backends (candle, gs_usb, socketcan, pcan, slcan, vector)."""

    def __init__(
        self,
        channel_num: int,
        interface: str,
        channel: Any,
        bitrate: int = 500000,
        fd: bool = True,
        data_bitrate: int = 2000000,
        listen_only: bool = False,
    ) -> None:
        import can  # type: ignore

        self._can = can
        self.channel_num = channel_num
        self.fd_active = fd
        self.hw_ts_active = True
        self._t0_hw: Optional[float] = None
        kwargs: Dict[str, Any] = {
            "interface": interface,
            "channel": channel,
            "bitrate": bitrate,
        }
        if fd:
            kwargs["fd"] = True
            kwargs["data_bitrate"] = data_bitrate
        if listen_only and interface in ("candle", "gs_usb", "socketcan", "pcan"):
            kwargs["listen_only"] = True
        self._bus = can.Bus(**kwargs)

    def send(
        self,
        arb_id: int,
        data: bytes,
        is_extended: bool = False,
        is_fd: bool = False,
        brs: bool = False,
        is_rtr: bool = False,
    ) -> None:
        padded = pad_fd_payload(data, is_fd=(is_fd and self.fd_active))
        msg = self._can.Message(
            arbitration_id=arb_id,
            data=padded,
            is_extended_id=is_extended,
            is_fd=(is_fd and self.fd_active),
            bitrate_switch=(brs and self.fd_active),
            is_remote_frame=is_rtr,
        )
        self._bus.send(msg)

    def recv(self, timeout_ms: int = 100) -> Optional[CanFrame]:
        msg = self._bus.recv(timeout=max(0.001, timeout_ms / 1000.0))
        if msg is None:
            return None
        raw_ts = float(msg.timestamp or 0.0)
        if self._t0_hw is None:
            self._t0_hw = raw_ts
        return CanFrame(
            channel=self.channel_num,
            timestamp=max(0.0, raw_ts - self._t0_hw),
            arb_id=int(msg.arbitration_id),
            data=bytes(msg.data),
            is_extended=bool(msg.is_extended_id),
            is_fd=bool(getattr(msg, "is_fd", False)),
            brs=bool(getattr(msg, "bitrate_switch", False)),
            esi=bool(getattr(msg, "error_state_indicator", False)),
            is_rtr=bool(msg.is_remote_frame),
            is_error=bool(msg.is_error_frame),
            direction="Tx" if getattr(msg, "is_rx", True) is False else "Rx",
            ts_source="HW" if raw_ts > 0 else "SW",
        )

    def close(self) -> None:
        try:
            self._bus.shutdown()
        except Exception:
            pass


def discover_all_interfaces() -> List[Dict[str, Any]]:
    """Auto-discover ALL connected physical CAN adapters + virtual test channels."""
    devices: List[Dict[str, Any]] = []

    # 1. Native libusb-1.0 gs_usb / DSD TECH SH-C31A / CANable 2.0 adapters
    for dev in discover_gs_usb_devices():
        devices.append(dev.to_dict())

    # 2. Optional python-can hardware discovery (candle, socketcan, pcan, vector, slcan)
    try:
        import can  # type: ignore

        for cfg in can.detect_available_configs(interfaces=["candle", "socketcan", "pcan", "vector"]):
            iface = str(cfg.get("interface", ""))
            ch = cfg.get("channel", "")
            devices.append({
                "id": f"pycan:{iface}:{ch}",
                "backend": f"python-can ({iface})",
                "name": f"{iface.upper()} — {ch}",
                "serial": "",
                "vid_pid": "",
                "supports_fd": True,
                "supports_hw_ts": True,
            })
    except Exception:
        pass

    # 3. Serial USB ports (for SH-C31A/SH-C31B flashed with slcan firmware — only when python-can+pyserial exist)
    try:
        import can  # type: ignore  # noqa: F401
        import serial  # type: ignore  # noqa: F401
        for pattern in ("/dev/cu.usbmodem*", "/dev/ttyACM*"):
            for port in sorted(glob.glob(pattern)):
                devices.append({
                    "id": f"pycan:slcan:{port}",
                    "backend": "slcan (serial)",
                    "name": f"SLCAN Serial — {port}",
                    "serial": "",
                    "vid_pid": "",
                    "supports_fd": False,
                    "supports_hw_ts": True,
                })
    except Exception:
        pass

    # 4. Built-in Multi-Channel Virtual CAN / CAN FD Buses (zero hardware needed for bench/demo)
    for vidx in range(3):
        devices.append({
            "id": f"vcan:{vidx}",
            "backend": "virtual",
            "name": f"Virtual CAN/FD Bus {vidx} (Loopback / Demo)",
            "serial": f"VCAN-{vidx}",
            "vid_pid": "VIRTUAL",
            "supports_fd": True,
            "supports_hw_ts": True,
        })

    return devices


def open_channel(cfg: ChannelConfig) -> BaseCanChannel:
    """Instantiate and open a live CAN / CAN FD channel from a ChannelConfig."""
    hid = cfg.hardware_id.strip()
    if hid.startswith("gs_usb:"):
        parts = hid.split(":")
        bus = int(parts[1])
        addr = int(parts[2])
        ch_idx = int(parts[3]) if len(parts) > 3 else 0
        return NativeGsUsbChannel(
            channel_num=cfg.channel_num,
            bus=bus,
            address=addr,
            channel_idx=ch_idx,
            bitrate=cfg.bitrate,
            fd=cfg.fd,
            data_bitrate=cfg.data_bitrate,
            listen_only=cfg.listen_only,
            one_shot=cfg.one_shot,
            loopback=cfg.loopback,
        )
    if hid.startswith("pycan:"):
        _, iface, ch_raw = hid.split(":", 2)
        ch_arg: Any = int(ch_raw) if ch_raw.isdigit() else ch_raw
        return PythonCanChannel(
            channel_num=cfg.channel_num,
            interface=iface,
            channel=ch_arg,
            bitrate=cfg.bitrate,
            fd=cfg.fd,
            data_bitrate=cfg.data_bitrate,
            listen_only=cfg.listen_only,
        )
    if hid.startswith("vcan:"):
        return VirtualCanChannel(channel_num=cfg.channel_num, bus_key=hid, fd=cfg.fd)
    raise ValueError(f"Unsupported CAN hardware id: {hid}")
