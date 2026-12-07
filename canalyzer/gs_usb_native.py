"""Native zero-dependency libusb-1.0 (ctypes) gs_usb / candleLight driver for DSD TECH SH-C31A.

Supports:
  - DSD TECH SH-C31A / CANable 2.0 / candleLight (VID 0x1D50 PID 0x606F and clones)
  - Multiple simultaneous USB CAN adapters (enumerated by USB bus:address + serial + channel)
  - Classic CAN (0..8 B) and CAN FD (0..64 B, BRS, ESI, 11-bit & 29-bit IDs)
  - True 1 µs hardware SOF timestamps (GS_CAN_MODE_HW_TIMESTAMP) unwrapped to 64-bit seconds
"""

from __future__ import annotations

import ctypes
import ctypes.util
from dataclasses import dataclass
import os
from pathlib import Path
import struct
import time
from typing import Dict, List, Optional, Tuple

from .frame import CanFrame, dlc_to_len, len_to_dlc, pad_fd_payload

# Known candleLight / gs_usb / CANable 2.0 / DSD TECH SH-C31A USB identifiers
GS_USB_KNOWN_DEVICES: Tuple[Tuple[int, int, str], ...] = (
    (0x1D50, 0x606F, "candleLight / DSD TECH SH-C31A"),
    (0x1209, 0x2323, "Geschwister Schneider candleLight"),
    (0x1CD2, 0x606F, "CES CANext FD"),
    (0x16D0, 0x10B8, "ABE CANdebugger FD"),
)

# USB control request constants (Linux gs_usb ABI)
GS_USB_BREQ_HOST_FORMAT = 0
GS_USB_BREQ_BITTIMING = 1
GS_USB_BREQ_MODE = 2
GS_USB_BREQ_BERR = 3
GS_USB_BREQ_BT_CONST = 4
GS_USB_BREQ_DEVICE_CONFIG = 5
GS_USB_BREQ_TIMESTAMP = 6
GS_USB_BREQ_IDENTIFY = 7
GS_USB_BREQ_DATA_BITTIMING = 10
GS_USB_BREQ_BT_CONST_EXT = 11

GS_CAN_MODE_RESET = 0
GS_CAN_MODE_START = 1

GS_CAN_MODE_NORMAL = 0
GS_CAN_MODE_LISTEN_ONLY = 1 << 0
GS_CAN_MODE_LOOP_BACK = 1 << 1
GS_CAN_MODE_TRIPLE_SAMPLE = 1 << 2
GS_CAN_MODE_ONE_SHOT = 1 << 3
GS_CAN_MODE_HW_TIMESTAMP = 1 << 4
GS_CAN_MODE_PAD_PKTS_TO_MAX_PKT_SIZE = 1 << 7
GS_CAN_MODE_FD = 1 << 8

GS_CAN_FEATURE_LISTEN_ONLY = 1 << 0
GS_CAN_FEATURE_LOOP_BACK = 1 << 1
GS_CAN_FEATURE_ONE_SHOT = 1 << 3
GS_CAN_FEATURE_HW_TIMESTAMP = 1 << 4
GS_CAN_FEATURE_FD = 1 << 8
GS_CAN_FEATURE_BT_CONST_EXT = 1 << 9

GS_CAN_FLAG_OVERFLOW = 1 << 0
GS_CAN_FLAG_FD = 1 << 1
GS_CAN_FLAG_BRS = 1 << 2
GS_CAN_FLAG_ESI = 1 << 3

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
CAN_SFF_MASK = 0x000007FF

GS_USB_ECHO_ID_RX = 0xFFFFFFFF

USB_REQ_TYPE_VENDOR_IF_OUT = 0x41
USB_REQ_TYPE_VENDOR_IF_IN = 0xC1
GS_USB_EP_IN = 0x81
GS_USB_EP_OUT = 0x02

LIBUSB_ERROR_TIMEOUT = -7


@dataclass
class BitTimingBounds:
    tseg1_min: int
    tseg1_max: int
    tseg2_min: int
    tseg2_max: int
    sjw_max: int
    brp_min: int
    brp_max: int
    brp_inc: int


@dataclass
class BitTimingParams:
    prop_seg: int
    phase_seg1: int
    phase_seg2: int
    sjw: int
    brp: int

    def pack(self) -> bytes:
        return struct.pack("<5I", self.prop_seg, self.phase_seg1, self.phase_seg2, self.sjw, self.brp)


@dataclass
class GsUsbDeviceInfo:
    vid: int
    pid: int
    bus: int
    address: int
    channel_idx: int
    serial: str
    product: str
    supports_fd: bool
    supports_hw_ts: bool
    fclk_can: int

    @property
    def hardware_id(self) -> str:
        ser = self.serial or f"b{self.bus}a{self.address}"
        return f"gs_usb:{self.bus}:{self.address}:{self.channel_idx}"

    def to_dict(self) -> Dict[str, object]:
        return {
            "id": self.hardware_id,
            "backend": "gs_usb",
            "name": f"{self.product} (Bus {self.bus}:{self.address} Ch{self.channel_idx})",
            "serial": self.serial,
            "vid_pid": f"{self.vid:04X}:{self.pid:04X}",
            "supports_fd": self.supports_fd,
            "supports_hw_ts": self.supports_hw_ts,
            "fclk_can": self.fclk_can,
        }


def solve_bittiming(
    fclk_can: int,
    bitrate: int,
    bounds: BitTimingBounds,
    target_sample_point: float = 0.875,
) -> BitTimingParams:
    """Solve optimal CAN / CAN FD bit timing parameters within hardware register bounds."""
    if bitrate <= 0 or fclk_can <= 0:
        raise ValueError("Invalid fclk_can or bitrate")

    best: Optional[Tuple[float, float, BitTimingParams]] = None
    brp_inc = max(1, bounds.brp_inc)
    for brp in range(max(1, bounds.brp_min), bounds.brp_max + 1, brp_inc):
        tq_total = round(fclk_can / (brp * bitrate))
        if tq_total < (1 + bounds.tseg1_min + bounds.tseg2_min):
            continue
        if tq_total > (1 + bounds.tseg1_max + bounds.tseg2_max):
            continue
        actual_br = fclk_can / (brp * tq_total)
        br_err = abs(actual_br - bitrate) / bitrate
        if br_err > 0.005:  # 0.5% tolerance
            continue

        tseg1 = round(tq_total * target_sample_point) - 1
        tseg1 = max(bounds.tseg1_min, min(bounds.tseg1_max, tseg1))
        tseg2 = tq_total - 1 - tseg1
        if tseg2 < bounds.tseg2_min or tseg2 > bounds.tseg2_max:
            tseg2 = max(bounds.tseg2_min, min(bounds.tseg2_max, tseg2))
            tseg1 = tq_total - 1 - tseg2
            if tseg1 < bounds.tseg1_min or tseg1 > bounds.tseg1_max:
                continue

        sp = (1 + tseg1) / tq_total
        sp_err = abs(sp - target_sample_point)
        prop_seg = tseg1 // 2
        phase_seg1 = tseg1 - prop_seg
        sjw = min(bounds.sjw_max, max(1, tseg2 // 2))
        score = (br_err * 100.0 + sp_err, -tq_total)
        cand = BitTimingParams(prop_seg=prop_seg, phase_seg1=phase_seg1, phase_seg2=tseg2, sjw=sjw, brp=brp)
        if best is None or score < (best[0], best[1]):
            best = (score[0], score[1], cand)

    if best is None:
        raise ValueError(f"Cannot achieve bitrate={bitrate} bps with fclk={fclk_can} Hz")
    return best[2]


class HwTimestampUnwrapper:
    """Unwraps 32-bit 1 µs hardware CAN SOF timestamps into monotonic 64-bit seconds."""

    def __init__(self) -> None:
        self._t0_us: Optional[int] = None
        self._last_raw: Optional[int] = None
        self._wraps: int = 0

    def reset(self, anchor_raw_us: Optional[int] = None) -> None:
        self._t0_us = anchor_raw_us
        self._last_raw = anchor_raw_us
        self._wraps = 0

    def unwrap(self, raw_us: int) -> float:
        raw_u32 = raw_us & 0xFFFFFFFF
        if self._t0_us is None:
            self._t0_us = raw_u32
            self._last_raw = raw_u32
            self._wraps = 0
            return 0.0
        assert self._last_raw is not None
        # Detect 32-bit unsigned rollover (~4294.967 s)
        if raw_u32 < self._last_raw and (self._last_raw - raw_u32) > 0x80000000:
            self._wraps += 1
        self._last_raw = raw_u32
        abs_us = (self._wraps << 32) + raw_u32
        return (abs_us - self._t0_us) * 1e-6


def pack_gs_host_frame(
    arb_id: int,
    data: bytes,
    channel_idx: int = 0,
    is_extended: bool = False,
    is_fd: bool = False,
    brs: bool = False,
    esi: bool = False,
    is_rtr: bool = False,
    echo_id: int = 0,
    fd_mode_active: bool = False,
) -> bytes:
    """Pack a gs_usb bulk OUT frame (20 B classic or 76 B CAN FD)."""
    can_id = (arb_id & CAN_EFF_MASK) | CAN_EFF_FLAG if is_extended else (arb_id & CAN_SFF_MASK)
    if is_rtr and not is_fd:
        can_id |= CAN_RTR_FLAG

    flags = 0
    if is_fd:
        flags |= GS_CAN_FLAG_FD
        if brs:
            flags |= GS_CAN_FLAG_BRS
        if esi:
            flags |= GS_CAN_FLAG_ESI

    padded = pad_fd_payload(data, is_fd=is_fd)
    dlc_code = len_to_dlc(len(padded), is_fd=is_fd)
    payload_slot = 64 if (fd_mode_active or is_fd) else 8
    wire_data = padded[:payload_slot] + bytes(max(0, payload_slot - len(padded)))
    return struct.pack("<IIBBBB", echo_id & 0xFFFFFFFF, can_id, dlc_code, channel_idx & 0xFF, flags, 0) + wire_data


def unpack_gs_host_frame(
    raw: bytes,
    channel_num: int,
    hw_ts_enabled: bool = True,
    unwrapper: Optional[HwTimestampUnwrapper] = None,
    fallback_ts: float = 0.0,
) -> Optional[CanFrame]:
    """Unpack a gs_usb bulk IN frame (Classic 20/24 B or CAN FD 76/80 B) with HW timestamp."""
    if len(raw) < 20:
        return None
    echo_id, raw_can_id, dlc_code, _ch_idx, flags, _res = struct.unpack_from("<IIBBBB", raw, 0)
    is_fd = bool(flags & GS_CAN_FLAG_FD)
    brs = bool(flags & GS_CAN_FLAG_BRS)
    esi = bool(flags & GS_CAN_FLAG_ESI)
    is_ext = bool(raw_can_id & CAN_EFF_FLAG)
    is_rtr = bool(raw_can_id & CAN_RTR_FLAG)
    is_err = bool(raw_can_id & CAN_ERR_FLAG)
    arb_id = (raw_can_id & CAN_EFF_MASK) if is_ext else (raw_can_id & CAN_SFF_MASK)
    direction = "Rx" if echo_id == GS_USB_ECHO_ID_RX else "Tx"

    # Determine payload field size & trailing 4-byte 1µs hardware timestamp offset
    if len(raw) >= 80:
        payload_slot = 64
        ts_offset: Optional[int] = 76 if hw_ts_enabled else None
    elif len(raw) >= 76:
        payload_slot = 64
        ts_offset = None
    elif len(raw) >= 24:
        payload_slot = 8
        ts_offset = 20 if hw_ts_enabled else None
    else:
        payload_slot = 8
        ts_offset = None

    dlen = min(dlc_to_len(dlc_code), payload_slot)
    data = raw[12 : 12 + dlen]

    hw_raw_us: Optional[int] = None
    if ts_offset is not None and len(raw) >= ts_offset + 4:
        hw_raw_us = struct.unpack_from("<I", raw, ts_offset)[0]
        ts_s = unwrapper.unwrap(hw_raw_us) if unwrapper is not None else (hw_raw_us * 1e-6)
        ts_src = "HW"
    else:
        ts_s = fallback_ts
        ts_src = "SW"

    return CanFrame(
        channel=channel_num,
        timestamp=ts_s,
        arb_id=arb_id,
        data=data,
        is_extended=is_ext,
        is_fd=is_fd,
        brs=brs,
        esi=esi,
        is_rtr=is_rtr,
        is_error=is_err,
        direction=direction,
        ts_source=ts_src,
        hw_raw_us=hw_raw_us,
    )


# --- Direct ctypes binding to libusb-1.0 (macOS Homebrew / Linux / Windows) ---

class _LibUsbDeviceDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bcdUSB", ctypes.c_uint16),
        ("bDeviceClass", ctypes.c_uint8),
        ("bDeviceSubClass", ctypes.c_uint8),
        ("bDeviceProtocol", ctypes.c_uint8),
        ("bMaxPacketSize0", ctypes.c_uint8),
        ("idVendor", ctypes.c_uint16),
        ("idProduct", ctypes.c_uint16),
        ("bcdDevice", ctypes.c_uint16),
        ("iManufacturer", ctypes.c_uint8),
        ("iProduct", ctypes.c_uint8),
        ("iSerialNumber", ctypes.c_uint8),
        ("bNumConfigurations", ctypes.c_uint8),
    ]


_LIBUSB: Optional[ctypes.CDLL] = None
_LIBUSB_CTX = ctypes.c_void_p(0)


def _load_libusb() -> Optional[ctypes.CDLL]:
    global _LIBUSB, _LIBUSB_CTX
    if _LIBUSB is not None:
        return _LIBUSB
    candidates = [
        os.environ.get("CANALYZER_LIBUSB_PATH", ""),
        "/opt/homebrew/lib/libusb-1.0.dylib",
        "/usr/local/lib/libusb-1.0.dylib",
        ctypes.util.find_library("usb-1.0") or "",
        "libusb-1.0.so.0",
        "libusb-1.0.dll",
    ]
    lib = None
    for cand in candidates:
        if not cand:
            continue
        if cand.startswith("/") and not Path(cand).exists():
            continue
        try:
            lib = ctypes.CDLL(cand)
            break
        except OSError:
            continue
    if lib is None:
        return None

    c_vp = ctypes.c_void_p
    lib.libusb_init.argtypes = [ctypes.POINTER(c_vp)]
    lib.libusb_init.restype = ctypes.c_int
    lib.libusb_get_device_list.argtypes = [c_vp, ctypes.POINTER(ctypes.POINTER(c_vp))]
    lib.libusb_get_device_list.restype = ctypes.c_ssize_t
    lib.libusb_free_device_list.argtypes = [ctypes.POINTER(c_vp), ctypes.c_int]
    lib.libusb_free_device_list.restype = None
    lib.libusb_get_device_descriptor.argtypes = [c_vp, ctypes.POINTER(_LibUsbDeviceDescriptor)]
    lib.libusb_get_device_descriptor.restype = ctypes.c_int
    lib.libusb_get_bus_number.argtypes = [c_vp]
    lib.libusb_get_bus_number.restype = ctypes.c_uint8
    lib.libusb_get_device_address.argtypes = [c_vp]
    lib.libusb_get_device_address.restype = ctypes.c_uint8
    lib.libusb_open.argtypes = [c_vp, ctypes.POINTER(c_vp)]
    lib.libusb_open.restype = ctypes.c_int
    lib.libusb_close.argtypes = [c_vp]
    lib.libusb_close.restype = None
    lib.libusb_claim_interface.argtypes = [c_vp, ctypes.c_int]
    lib.libusb_claim_interface.restype = ctypes.c_int
    lib.libusb_release_interface.argtypes = [c_vp, ctypes.c_int]
    lib.libusb_release_interface.restype = ctypes.c_int
    lib.libusb_set_auto_detach_kernel_driver.argtypes = [c_vp, ctypes.c_int]
    lib.libusb_set_auto_detach_kernel_driver.restype = ctypes.c_int
    lib.libusb_get_string_descriptor_ascii.argtypes = [c_vp, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_int]
    lib.libusb_get_string_descriptor_ascii.restype = ctypes.c_int
    lib.libusb_control_transfer.argtypes = [
        c_vp, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint16,
        ctypes.c_char_p, ctypes.c_uint16, ctypes.c_uint,
    ]
    lib.libusb_control_transfer.restype = ctypes.c_int
    lib.libusb_bulk_transfer.argtypes = [
        c_vp, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_int,
        ctypes.POINTER(ctypes.c_int), ctypes.c_uint,
    ]
    lib.libusb_bulk_transfer.restype = ctypes.c_int

    ctx = c_vp(0)
    if lib.libusb_init(ctypes.byref(ctx)) != 0:
        return None
    _LIBUSB = lib
    _LIBUSB_CTX = ctx
    return lib


def _read_usb_str(lib: ctypes.CDLL, handle: ctypes.c_void_p, idx: int) -> str:
    if idx == 0:
        return ""
    buf = ctypes.create_string_buffer(128)
    rc = lib.libusb_get_string_descriptor_ascii(handle, idx, buf, len(buf))
    return buf.value.decode("ascii", errors="ignore").strip() if rc > 0 else ""


def _ctrl_in(lib: ctypes.CDLL, handle: ctypes.c_void_p, breq: int, wval: int, length: int) -> bytes:
    buf = ctypes.create_string_buffer(length)
    rc = lib.libusb_control_transfer(handle, USB_REQ_TYPE_VENDOR_IF_IN, breq, wval, 0, buf, length, 500)
    if rc < 0:
        raise OSError(f"gs_usb control IN breq={breq} failed (libusb rc={rc})")
    return buf.raw[:rc]


def _ctrl_out(lib: ctypes.CDLL, handle: ctypes.c_void_p, breq: int, wval: int, data: bytes) -> None:
    buf = ctypes.create_string_buffer(data, len(data))
    rc = lib.libusb_control_transfer(handle, USB_REQ_TYPE_VENDOR_IF_OUT, breq, wval, 0, buf, len(data), 500)
    if rc < 0:
        raise OSError(f"gs_usb control OUT breq={breq} failed (libusb rc={rc})")


def discover_gs_usb_devices() -> List[GsUsbDeviceInfo]:
    """Enumerate all connected DSD TECH SH-C31A / CANable 2.0 / candleLight USB CAN adapters."""
    lib = _load_libusb()
    if lib is None:
        return []

    known = {(v, p): label for v, p, label in GS_USB_KNOWN_DEVICES}
    dev_list = ctypes.POINTER(ctypes.c_void_p)()
    cnt = lib.libusb_get_device_list(_LIBUSB_CTX, ctypes.byref(dev_list))
    if cnt <= 0:
        return []

    found: List[GsUsbDeviceInfo] = []
    try:
        for i in range(cnt):
            dev = dev_list[i]
            desc = _LibUsbDeviceDescriptor()
            if lib.libusb_get_device_descriptor(dev, ctypes.byref(desc)) != 0:
                continue
            key = (desc.idVendor, desc.idProduct)
            if key not in known:
                continue
            bus = int(lib.libusb_get_bus_number(dev))
            addr = int(lib.libusb_get_device_address(dev))
            serial = ""
            product = known[key]
            icount = 1
            supports_fd = True
            supports_hw_ts = True
            fclk = 160000000

            handle = ctypes.c_void_p(0)
            if lib.libusb_open(dev, ctypes.byref(handle)) == 0:
                try:
                    serial = _read_usb_str(lib, handle, desc.iSerialNumber)
                    prod_s = _read_usb_str(lib, handle, desc.iProduct)
                    if prod_s:
                        product = prod_s
                    try:
                        dcfg = _ctrl_in(lib, handle, GS_USB_BREQ_DEVICE_CONFIG, 0, 12)
                        if len(dcfg) >= 4:
                            icount = max(1, dcfg[3] + 1)
                        btc = _ctrl_in(lib, handle, GS_USB_BREQ_BT_CONST, 0, 40)
                        if len(btc) >= 8:
                            feat, fclk = struct.unpack_from("<II", btc, 0)
                            supports_fd = bool(feat & GS_CAN_FEATURE_FD)
                            supports_hw_ts = bool(feat & GS_CAN_FEATURE_HW_TIMESTAMP)
                    except OSError:
                        pass
                finally:
                    lib.libusb_close(handle)

            for ch_idx in range(icount):
                found.append(
                    GsUsbDeviceInfo(
                        vid=desc.idVendor,
                        pid=desc.idProduct,
                        bus=bus,
                        address=addr,
                        channel_idx=ch_idx,
                        serial=serial,
                        product=product,
                        supports_fd=supports_fd,
                        supports_hw_ts=supports_hw_ts,
                        fclk_can=fclk,
                    )
                )
    finally:
        lib.libusb_free_device_list(dev_list, 1)
    return found


class NativeGsUsbChannel:
    """Live CAN / CAN FD hardware channel over libusb-1.0 for DSD TECH SH-C31A & candleLight."""

    def __init__(
        self,
        channel_num: int,
        bus: int,
        address: int,
        channel_idx: int = 0,
        bitrate: int = 500000,
        fd: bool = True,
        data_bitrate: int = 2000000,
        listen_only: bool = False,
        one_shot: bool = False,
        loopback: bool = False,
    ) -> None:
        lib = _load_libusb()
        if lib is None:
            raise RuntimeError("libusb-1.0 not found (install via `brew install libusb`)")
        self._lib = lib
        self.channel_num = channel_num
        self.channel_idx = channel_idx
        self.fd_active = False
        self.hw_ts_active = False
        self._handle = ctypes.c_void_p(0)
        self._unwrapper = HwTimestampUnwrapper()
        self._t0_host = time.monotonic()
        self._echo_seq = 1

        # Locate exact USB device by bus & address
        dev_list = ctypes.POINTER(ctypes.c_void_p)()
        cnt = lib.libusb_get_device_list(_LIBUSB_CTX, ctypes.byref(dev_list))
        target_dev = None
        try:
            for i in range(max(0, cnt)):
                dev = dev_list[i]
                if int(lib.libusb_get_bus_number(dev)) == bus and int(lib.libusb_get_device_address(dev)) == address:
                    target_dev = dev
                    break
            if target_dev is None:
                raise RuntimeError(f"gs_usb device at USB {bus}:{address} not found")
            rc = lib.libusb_open(target_dev, ctypes.byref(self._handle))
            if rc != 0:
                raise RuntimeError(f"Failed to open gs_usb device {bus}:{address} (libusb rc={rc})")
        finally:
            if cnt > 0:
                lib.libusb_free_device_list(dev_list, 1)

        try:
            lib.libusb_set_auto_detach_kernel_driver(self._handle, 1)
            rc = lib.libusb_claim_interface(self._handle, 0)
            if rc != 0:
                raise RuntimeError(f"Failed to claim USB interface 0 (libusb rc={rc})")

            # 1. Host byte-order handshake
            _ctrl_out(lib, self._handle, GS_USB_BREQ_HOST_FORMAT, 1, struct.pack("<I", 0x0000BEEF))

            # 2. Query bit-timing constants (try extended CAN FD constants first)
            btc = _ctrl_in(lib, self._handle, GS_USB_BREQ_BT_CONST, channel_idx, 40)
            feat, fclk, t1_min, t1_max, t2_min, t2_max, sjw_max, brp_min, brp_max, brp_inc = struct.unpack("<10I", btc)
            nom_bounds = BitTimingBounds(t1_min, t1_max, t2_min, t2_max, sjw_max, brp_min, brp_max, brp_inc)
            nom_bt = solve_bittiming(fclk, bitrate, nom_bounds, target_sample_point=0.875)
            _ctrl_out(lib, self._handle, GS_USB_BREQ_BITTIMING, channel_idx, nom_bt.pack())

            flags = GS_CAN_MODE_NORMAL
            if listen_only and (feat & GS_CAN_FEATURE_LISTEN_ONLY):
                flags |= GS_CAN_MODE_LISTEN_ONLY
            if one_shot and (feat & GS_CAN_FEATURE_ONE_SHOT):
                flags |= GS_CAN_MODE_ONE_SHOT
            if loopback and (feat & GS_CAN_FEATURE_LOOP_BACK):
                flags |= GS_CAN_MODE_LOOP_BACK
            if feat & GS_CAN_FEATURE_HW_TIMESTAMP:
                flags |= GS_CAN_MODE_HW_TIMESTAMP
                self.hw_ts_active = True

            if fd and (feat & GS_CAN_FEATURE_FD) and (feat & GS_CAN_FEATURE_BT_CONST_EXT):
                btce = _ctrl_in(lib, self._handle, GS_USB_BREQ_BT_CONST_EXT, channel_idx, 72)
                vals = struct.unpack("<18I", btce)
                data_bounds = BitTimingBounds(*vals[10:18])
                data_bt = solve_bittiming(fclk, data_bitrate, data_bounds, target_sample_point=0.75)
                _ctrl_out(lib, self._handle, GS_USB_BREQ_DATA_BITTIMING, channel_idx, data_bt.pack())
                flags |= GS_CAN_MODE_FD
                self.fd_active = True

            # Anchor HW timestamp to t=0 at start of measurement
            if self.hw_ts_active:
                try:
                    raw_ts = struct.unpack("<I", _ctrl_in(lib, self._handle, GS_USB_BREQ_TIMESTAMP, 0, 4))[0]
                    self._unwrapper.reset(raw_ts)
                except OSError:
                    self._unwrapper.reset(None)

            self._t0_host = time.monotonic()
            _ctrl_out(lib, self._handle, GS_USB_BREQ_MODE, channel_idx, struct.pack("<2I", GS_CAN_MODE_START, flags))
        except Exception:
            self.close()
            raise

    def send(
        self,
        arb_id: int,
        data: bytes,
        is_extended: bool = False,
        is_fd: bool = False,
        brs: bool = False,
        is_rtr: bool = False,
    ) -> None:
        echo_id = self._echo_seq
        self._echo_seq = (self._echo_seq + 1) & 0x7FFFFFFF
        pkt = pack_gs_host_frame(
            arb_id=arb_id,
            data=data,
            channel_idx=self.channel_idx,
            is_extended=is_extended,
            is_fd=(is_fd and self.fd_active),
            brs=(brs and self.fd_active),
            is_rtr=is_rtr,
            echo_id=echo_id,
            fd_mode_active=self.fd_active,
        )
        buf = ctypes.create_string_buffer(pkt, len(pkt))
        transferred = ctypes.c_int(0)
        rc = self._lib.libusb_bulk_transfer(
            self._handle, GS_USB_EP_OUT, buf, len(pkt), ctypes.byref(transferred), 500
        )
        if rc != 0:
            raise OSError(f"gs_usb TX bulk transfer failed (libusb rc={rc})")

    def recv(self, timeout_ms: int = 100) -> Optional[CanFrame]:
        buf_sz = 80 if self.fd_active else 24
        buf = ctypes.create_string_buffer(buf_sz)
        transferred = ctypes.c_int(0)
        rc = self._lib.libusb_bulk_transfer(
            self._handle, GS_USB_EP_IN, buf, buf_sz, ctypes.byref(transferred), max(1, timeout_ms)
        )
        if rc == LIBUSB_ERROR_TIMEOUT or transferred.value <= 0:
            return None
        if rc != 0:
            raise OSError(f"gs_usb RX bulk transfer failed (libusb rc={rc})")
        return unpack_gs_host_frame(
            buf.raw[: transferred.value],
            channel_num=self.channel_num,
            hw_ts_enabled=self.hw_ts_active,
            unwrapper=self._unwrapper,
            fallback_ts=time.monotonic() - self._t0_host,
        )

    def close(self) -> None:
        if self._handle:
            try:
                _ctrl_out(self._lib, self._handle, GS_USB_BREQ_MODE, self.channel_idx, struct.pack("<2I", GS_CAN_MODE_RESET, 0))
            except Exception:
                pass
            try:
                self._lib.libusb_release_interface(self._handle, 0)
            except Exception:
                pass
            try:
                self._lib.libusb_close(self._handle)
            except Exception:
                pass
            self._handle = ctypes.c_void_p(0)
