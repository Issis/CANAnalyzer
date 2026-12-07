"""Core CAN / CAN FD frame model, DLC helpers, and Vector .asc trace logger/reader."""

from __future__ import annotations

from dataclasses import dataclass, field
import datetime
import re
from typing import Any, Dict, List, Optional, Tuple

DLC_TO_LEN: Tuple[int, ...] = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


def dlc_to_len(dlc_code: int) -> int:
    if 0 <= dlc_code < len(DLC_TO_LEN):
        return DLC_TO_LEN[dlc_code]
    return 64 if dlc_code >= 15 else 0


def len_to_dlc(byte_len: int, is_fd: bool = False) -> int:
    if byte_len <= 8:
        return max(0, byte_len)
    if not is_fd:
        return 8
    for code, sz in enumerate(DLC_TO_LEN):
        if sz >= byte_len:
            return code
    return 15


def pad_fd_payload(data: bytes, is_fd: bool) -> bytes:
    if not is_fd:
        return data[:8]
    target = dlc_to_len(len_to_dlc(len(data), is_fd=True))
    if len(data) < target:
        return data + bytes(target - len(data))
    return data[:target]


@dataclass
class CanFrame:
    channel: int                  # 1-based CANalyzer channel number (CAN 1, CAN 2, ...)
    timestamp: float              # Seconds relative to measurement start (HW timestamp when available)
    arb_id: int
    data: bytes = b""
    is_extended: bool = False
    is_fd: bool = False
    brs: bool = False
    esi: bool = False
    is_rtr: bool = False
    is_error: bool = False
    direction: str = "Rx"         # "Rx" | "Tx"
    ts_source: str = "HW"         # "HW" (hardware timer) | "SW" (host fallback)
    hw_raw_us: Optional[int] = None
    delta_ms: float = 0.0
    seq: int = 0
    msg_name: str = ""
    decoded: Dict[str, Dict[str, Any]] = field(default_factory=dict)

    @property
    def dlc_code(self) -> int:
        return len_to_dlc(len(self.data), is_fd=self.is_fd)

    @property
    def id_hex(self) -> str:
        return f"0x{self.arb_id:08X}" if self.is_extended else f"0x{self.arb_id:03X}"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "seq": self.seq,
            "channel": self.channel,
            "timestamp": round(self.timestamp, 6),
            "delta_ms": round(self.delta_ms, 3),
            "ts_source": self.ts_source,
            "arb_id": self.arb_id,
            "id_hex": self.id_hex,
            "is_extended": self.is_extended,
            "is_fd": self.is_fd,
            "brs": self.brs,
            "esi": self.esi,
            "is_rtr": self.is_rtr,
            "is_error": self.is_error,
            "direction": self.direction,
            "dlc": len(self.data),
            "dlc_code": self.dlc_code,
            "data_hex": " ".join(f"{b:02X}" for b in self.data),
            "msg_name": self.msg_name,
            "decoded": self.decoded,
        }


# --- Vector CANalyzer .asc ASCII Log Format (Classic CAN + CAN FD) ---

def write_asc_header(start_dt: Optional[datetime.datetime] = None) -> str:
    dt = start_dt or datetime.datetime.now()
    date_str = dt.strftime("%a %b %d %I:%M:%S.%f %p %Y")
    return (
        f"date {date_str}\n"
        "base hex  timestamps absolute\n"
        "internal events logged\n"
        "// version 11.0.0\n"
        "Begin Triggerblock " + date_str + "\n"
        "   0.000000 Start of measurement\n"
    )


def format_asc_line(frame: CanFrame) -> str:
    """Format a CanFrame as a Vector CANalyzer .asc line (Classic CAN or CANFD)."""
    id_str = f"{frame.arb_id:X}x" if frame.is_extended else f"{frame.arb_id:X}"
    hex_bytes = " ".join(f"{b:02X}" for b in frame.data)
    if frame.is_fd:
        brs_i = 1 if frame.brs else 0
        esi_i = 1 if frame.esi else 0
        flags_hex = (0x1000 if frame.is_fd else 0) | (0x2000 if frame.brs else 0)
        name_tok = frame.msg_name if frame.msg_name else ""
        return (
            f"{frame.timestamp:11.6f} CANFD {frame.channel:2d} {frame.direction:<2s} "
            f"{id_str:<10s} {name_tok:<16s} {brs_i} {esi_i} "
            f"{frame.dlc_code:x} {len(frame.data):2d} {hex_bytes} "
            f"0 0 {flags_hex:x} 0 0 0 0 0\n"
        )
    if frame.is_error:
        return f"{frame.timestamp:11.6f} {frame.channel:2d}  ErrorFrame\n"
    if frame.is_rtr:
        return f"{frame.timestamp:11.6f} {frame.channel:2d}  {id_str:<15s} {frame.direction:<2s}   r {len(frame.data)}\n"
    return (
        f"{frame.timestamp:11.6f} {frame.channel:2d}  {id_str:<15s} {frame.direction:<2s}   "
        f"d {len(frame.data)} {hex_bytes}\n"
    )


_RE_ASC_CLASSIC = re.compile(
    r"^\s*(\d+\.\d+)\s+(\d+)\s+([0-9A-Fa-f]+)(x?)\s+(Rx|Tx)\s+d\s+(\d+)\s*(.*)$"
)
_RE_ASC_FD = re.compile(
    r"^\s*(\d+\.\d+)\s+CANFD\s+(\d+)\s+(Rx|Tx)\s+([0-9A-Fa-f]+)(x?)\s+(?:\S+\s+)?([01])\s+([01])\s+([0-9A-Fa-f])\s+(\d+)\s*(.*)$"
)


def parse_asc_file(text: str) -> List[CanFrame]:
    """Parse Vector CANalyzer .asc log text (Classic CAN & CANFD lines) into CanFrame list."""
    frames: List[CanFrame] = []
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith(("//", "date ", "base ", "internal ", "Begin ", "End ")):
            continue
        m_fd = _RE_ASC_FD.match(line)
        if m_fd:
            ts = float(m_fd.group(1))
            ch = int(m_fd.group(2))
            direction = m_fd.group(3)
            arb_id = int(m_fd.group(4), 16)
            is_ext = m_fd.group(5).lower() == "x"
            brs = m_fd.group(6) == "1"
            esi = m_fd.group(7) == "1"
            dlen = int(m_fd.group(9))
            rest = m_fd.group(10).split()
            data = bytes(int(tok, 16) for tok in rest[:dlen])
            frames.append(
                CanFrame(
                    channel=ch,
                    timestamp=ts,
                    arb_id=arb_id,
                    data=data,
                    is_extended=is_ext,
                    is_fd=True,
                    brs=brs,
                    esi=esi,
                    direction=direction,
                    ts_source="HW",
                )
            )
            continue

        m_cl = _RE_ASC_CLASSIC.match(line)
        if m_cl:
            ts = float(m_cl.group(1))
            ch = int(m_cl.group(2))
            arb_id = int(m_cl.group(3), 16)
            is_ext = m_cl.group(4).lower() == "x"
            direction = m_cl.group(5)
            dlen = int(m_cl.group(6))
            rest = m_cl.group(7).split()
            data = bytes(int(tok, 16) for tok in rest[:dlen])
            frames.append(
                CanFrame(
                    channel=ch,
                    timestamp=ts,
                    arb_id=arb_id,
                    data=data,
                    is_extended=is_ext,
                    is_fd=False,
                    direction=direction,
                    ts_source="HW",
                )
            )
    return frames
