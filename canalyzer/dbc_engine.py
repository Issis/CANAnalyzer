"""Fast Vector .dbc parser, real-time CAN/CAN-FD signal decoder & encoder for CANAnalyzer."""

from __future__ import annotations

from dataclasses import dataclass, field
import re
import struct
from typing import Any, Dict, List, Optional, Tuple

EXTENDED_ID_FLAG = 0x80000000

_RE_BU = re.compile(r"^\s*BU_\s*:(.*)$")
_RE_BO = re.compile(r"^\s*BO_\s+(\d+)\s+(\S+)\s*:\s*(\d+)\s+(\S+)\s*$")
_RE_SG = re.compile(
    r'^\s*SG_\s+(\S+)(?:\s+(M|m\d+M?))?\s*:\s*'
    r'(\d+)\|(\d+)@([01])([+-])\s*'
    r'\(\s*([^,]+)\s*,\s*([^)]+)\s*\)\s*'
    r'\[\s*([^|]+)\s*\|\s*([^\]]+)\s*\]\s*'
    r'"([^"]*)"\s*(.*)$'
)
_RE_VAL = re.compile(r"^\s*VAL_\s+(\d+)\s+(\S+)\s+(.*?);\s*$")
_RE_VAL_TABLE = re.compile(r"^\s*VAL_TABLE_\s+(\S+)\s+(.*?);\s*$")
_RE_VAL_PAIR = re.compile(r'(-?\d+)\s+"((?:\\.|[^"\\])*)"')
_RE_SIG_VALTYPE = re.compile(r"^\s*SIG_VALTYPE_\s+(\d+)\s+(\S+)\s*:\s*(\d+)\s*;\s*$")
_RE_BA_BO = re.compile(r'^\s*BA_\s+"([^"]+)"\s+BO_\s+(\d+)\s+(.*?);\s*$')
_RE_BA_SG = re.compile(r'^\s*BA_\s+"([^"]+)"\s+SG_\s+(\d+)\s+(\S+)\s+(.*?);\s*$')
_RE_BA_NET = re.compile(r'^\s*BA_\s+"([^"]+)"\s+(.*?);\s*$')


def _unesc(s: str) -> str:
    return s.replace('\\"', '"').replace("\\\\", "\\")


def signal_bit_positions(start_bit: int, length: int, byte_order: str) -> List[int]:
    """Return DBC bit indices ordered from LSB (index 0) to MSB (index length-1)."""
    if length <= 0 or start_bit < 0:
        return []
    if byte_order == "intel":
        return [start_bit + k for k in range(length)]
    msb_to_lsb: List[int] = []
    byte_idx = start_bit // 8
    bit_in_byte = start_bit % 8
    for _ in range(length):
        msb_to_lsb.append(byte_idx * 8 + bit_in_byte)
        if bit_in_byte > 0:
            bit_in_byte -= 1
        else:
            byte_idx += 1
            bit_in_byte = 7
    msb_to_lsb.reverse()
    return msb_to_lsb


@dataclass
class DbcSignal:
    name: str
    start_bit: int
    length: int
    byte_order: str = "intel"  # "intel" (@1) | "motorola" (@0)
    is_signed: bool = False
    value_type: str = "int"    # "int" | "float" | "double"
    factor: float = 1.0
    offset: float = 0.0
    minimum: float = 0.0
    maximum: float = 0.0
    unit: str = ""
    receivers: List[str] = field(default_factory=list)
    multiplexer: str = ""      # "", "M", "m0", ...
    start_value: float = 0.0
    choices: Dict[int, str] = field(default_factory=dict)
    _bit_positions: List[int] = field(default_factory=list, repr=False)

    def __post_init__(self) -> None:
        self._bit_positions = signal_bit_positions(self.start_bit, self.length, self.byte_order)

    def raw_bounds(self) -> Tuple[int, int]:
        if self.is_signed:
            half = 1 << (self.length - 1)
            return -half, half - 1
        return 0, (1 << self.length) - 1

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "start_bit": self.start_bit,
            "length": self.length,
            "byte_order": self.byte_order,
            "is_signed": self.is_signed,
            "value_type": self.value_type,
            "factor": self.factor,
            "offset": self.offset,
            "minimum": self.minimum,
            "maximum": self.maximum,
            "unit": self.unit,
            "multiplexer": self.multiplexer,
            "start_value": self.start_value,
            "choices": [
                {"value": k, "label": v}
                for k, v in sorted(self.choices.items(), key=lambda kv: kv[0])
            ],
        }


@dataclass
class DbcMessage:
    frame_id: int
    name: str
    dlc: int
    transmitter: str = "Vector__XXX"
    is_extended: bool = False
    is_fd: bool = False
    brs: bool = False
    cycle_time_ms: int = 0
    signals: List[DbcSignal] = field(default_factory=list)

    def decode(self, payload: bytes) -> Dict[str, Dict[str, Any]]:
        """Decode CAN/CAN-FD payload bytes (supporting Intel, Motorola, signed, float/double, mux, ENUMs)."""
        padded = payload if len(payload) >= self.dlc else (payload + bytes(self.dlc - len(payload)))
        max_bits = len(padded) * 8

        def _extract_raw(sig: DbcSignal) -> int:
            raw_u = 0
            for weight, bit_pos in enumerate(sig._bit_positions):
                if 0 <= bit_pos < max_bits and ((padded[bit_pos // 8] >> (bit_pos % 8)) & 1):
                    raw_u |= 1 << weight
            return raw_u

        # Resolve multiplexor selector value if present
        active_mux_val: Optional[int] = None
        for sig in self.signals:
            if sig.multiplexer == "M":
                active_mux_val = _extract_raw(sig)
                break

        result: Dict[str, Dict[str, Any]] = {}
        for sig in self.signals:
            if sig.multiplexer.startswith("m") and len(sig.multiplexer) > 1:
                branch_str = sig.multiplexer[1:].rstrip("M")
                if active_mux_val is not None and branch_str.isdigit() and int(branch_str) != active_mux_val:
                    continue
            raw_u = _extract_raw(sig)
            if sig.value_type == "float" and sig.length == 32:
                phys = float(struct.unpack("<f", struct.pack("<I", raw_u))[0])
                raw_out: Any = raw_u
                enum_lbl = None
            elif sig.value_type == "double" and sig.length == 64:
                phys = float(struct.unpack("<d", struct.pack("<Q", raw_u))[0])
                raw_out = raw_u
                enum_lbl = None
            else:
                if sig.is_signed and sig.length > 0 and (raw_u & (1 << (sig.length - 1))):
                    raw_i = raw_u - (1 << sig.length)
                else:
                    raw_i = raw_u
                phys = raw_i * sig.factor + sig.offset
                if abs(phys - round(phys)) < 1e-9:
                    phys = round(phys, 6)
                raw_out = raw_i
                enum_lbl = sig.choices.get(raw_i)

            result[sig.name] = {
                "raw": raw_out,
                "phys": round(phys, 6) if isinstance(phys, float) else phys,
                "unit": sig.unit,
                "enum": enum_lbl,
            }
        return result

    def encode(self, values: Dict[str, Any]) -> bytes:
        """Encode physical signal values into a `dlc`-byte payload."""
        buf = bytearray(self.dlc)
        max_bits = self.dlc * 8
        for sig in self.signals:
            if sig.name not in values and sig.multiplexer.startswith("m"):
                continue
            val = values.get(sig.name, sig.start_value)
            if sig.value_type == "float" and sig.length == 32:
                raw_u = struct.unpack("<I", struct.pack("<f", float(val)))[0]
            elif sig.value_type == "double" and sig.length == 64:
                raw_u = struct.unpack("<Q", struct.pack("<d", float(val)))[0]
            else:
                factor = sig.factor if sig.factor != 0 else 1.0
                raw_i = int(round((float(val) - sig.offset) / factor))
                lo, hi = sig.raw_bounds()
                raw_i = max(lo, min(hi, raw_i))
                raw_u = raw_i & ((1 << sig.length) - 1)

            for weight, bit_pos in enumerate(sig._bit_positions):
                if 0 <= bit_pos < max_bits:
                    if (raw_u >> weight) & 1:
                        buf[bit_pos // 8] |= 1 << (bit_pos % 8)
                    else:
                        buf[bit_pos // 8] &= ~(1 << (bit_pos % 8))
        return bytes(buf)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "frame_id": self.frame_id,
            "id_hex": f"0x{self.frame_id:08X}" if self.is_extended else f"0x{self.frame_id:03X}",
            "name": self.name,
            "dlc": self.dlc,
            "transmitter": self.transmitter,
            "is_extended": self.is_extended,
            "is_fd": self.is_fd,
            "brs": self.brs,
            "cycle_time_ms": self.cycle_time_ms,
            "signals": [s.to_dict() for s in self.signals],
        }


@dataclass
class DbcDatabase:
    name: str
    path: str = ""
    bus_type: str = "CAN"
    nodes: List[str] = field(default_factory=list)
    messages: List[DbcMessage] = field(default_factory=list)
    _by_key: Dict[Tuple[int, bool], DbcMessage] = field(default_factory=dict, repr=False)

    def rebuild_index(self) -> None:
        self._by_key = {(m.frame_id, m.is_extended): m for m in self.messages}

    def lookup(self, arb_id: int, is_extended: bool) -> Optional[DbcMessage]:
        return self._by_key.get((arb_id, is_extended))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "path": self.path,
            "bus_type": self.bus_type,
            "nodes": list(self.nodes),
            "messages": [m.to_dict() for m in self.messages],
        }


def parse_dbc(text: str, name: str = "ImportedDBC", path: str = "") -> DbcDatabase:
    db = DbcDatabase(name=name, path=path)
    msg_by_raw_id: Dict[int, DbcMessage] = {}
    current_msg: Optional[DbcMessage] = None

    for line in text.splitlines():
        s = line.strip()
        if not s:
            continue

        m = _RE_BU.match(s)
        if m:
            db.nodes = [tok.strip() for tok in m.group(1).split() if tok.strip()]
            continue

        m = _RE_BO.match(s)
        if m:
            raw_id = int(m.group(1))
            is_ext = bool(raw_id & EXTENDED_ID_FLAG)
            fid = raw_id & ~EXTENDED_ID_FLAG
            dlc = int(m.group(3))
            msg = DbcMessage(
                frame_id=fid,
                name=m.group(2),
                dlc=dlc,
                transmitter=m.group(4),
                is_extended=is_ext,
                is_fd=(dlc > 8),
            )
            db.messages.append(msg)
            msg_by_raw_id[raw_id] = msg
            current_msg = msg
            continue

        m = _RE_SG.match(line)
        if m and current_msg is not None:
            rxs = [r.strip() for r in m.group(12).split(",") if r.strip() and r.strip() != "Vector__XXX"]
            current_msg.signals.append(
                DbcSignal(
                    name=m.group(1),
                    start_bit=int(m.group(3)),
                    length=int(m.group(4)),
                    byte_order="intel" if m.group(5) == "1" else "motorola",
                    is_signed=(m.group(6) == "-"),
                    factor=float(m.group(7)),
                    offset=float(m.group(8)),
                    minimum=float(m.group(9)),
                    maximum=float(m.group(10)),
                    unit=_unesc(m.group(11)),
                    receivers=rxs,
                    multiplexer=(m.group(2) or "").strip(),
                )
            )
            continue

        m = _RE_VAL.match(s)
        if m:
            msg = msg_by_raw_id.get(int(m.group(1)))
            if msg is not None:
                entries = {int(v): _unesc(lbl) for v, lbl in _RE_VAL_PAIR.findall(m.group(3))}
                for sig in msg.signals:
                    if sig.name == m.group(2):
                        sig.choices = entries
                        break
            continue

        m = _RE_SIG_VALTYPE.match(s)
        if m:
            msg = msg_by_raw_id.get(int(m.group(1)))
            if msg is not None:
                code = int(m.group(3))
                for sig in msg.signals:
                    if sig.name == m.group(2):
                        sig.value_type = "float" if code == 1 else ("double" if code == 2 else "int")
                        break
            continue

        m = _RE_BA_BO.match(s)
        if m:
            aname, raw_id, aval = m.group(1), int(m.group(2)), m.group(3).strip().strip('"')
            msg = msg_by_raw_id.get(raw_id)
            if msg is not None:
                if aname == "VFrameFormat":
                    if aval.isdigit():
                        msg.is_fd = int(aval) in (14, 15)
                        if int(aval) in (1, 15):
                            msg.is_extended = True
                    elif "FD" in aval.upper():
                        msg.is_fd = True
                elif aname == "CANFD_BRS":
                    msg.brs = aval in ("1", "Yes", "True", "true")
                elif aname == "GenMsgCycleTime":
                    try:
                        msg.cycle_time_ms = int(float(aval))
                    except ValueError:
                        pass
            continue

        m = _RE_BA_SG.match(s)
        if m:
            aname, raw_id, sname, aval = m.group(1), int(m.group(2)), m.group(3), m.group(4).strip().strip('"')
            msg = msg_by_raw_id.get(raw_id)
            if msg is not None and aname == "GenSigStartValue":
                for sig in msg.signals:
                    if sig.name == sname:
                        try:
                            sig.start_value = float(aval)
                        except ValueError:
                            pass
                        break
            continue

        m = _RE_BA_NET.match(s)
        if m and m.group(1) == "BusType":
            aval = m.group(2).strip().strip('"')
            if "FD" in aval.upper():
                db.bus_type = "CAN FD"

    if any(msg.is_fd for msg in db.messages):
        db.bus_type = "CAN FD"
    db.rebuild_index()
    return db
