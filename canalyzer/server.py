#!/usr/bin/env python3
"""Local HTTP + SSE Real-Time Server for CANAnalyzer Studio (Vector CANalyzer-style)."""

from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import subprocess
import sys
import threading
from typing import Any, Dict, List, Optional
import webbrowser

from .backends import discover_all_interfaces
from .frame import CanFrame, format_asc_line, write_asc_header
from .session import MeasurementSession

ASSETS_DIR = Path(__file__).resolve().parent / "assets"
PROJECT_ROOT = Path(__file__).resolve().parent.parent


def _mac_open_dialog(prompt: str, exts: List[str]) -> Optional[str]:
    if sys.platform != "darwin":
        return None
    ext_list = ", ".join(f'"{e}"' for e in exts)
    script = f'POSIX path of (choose file with prompt "{prompt}" of type {{{ext_list}}})'
    res = subprocess.run(["osascript", "-e", script], capture_output=True, text=True, check=False)
    if res.returncode == 0 and res.stdout.strip():
        return res.stdout.strip()
    return None


def _mac_save_dialog(default_name: str, prompt: str) -> Optional[str]:
    if sys.platform != "darwin":
        return None
    safe = default_name.replace('"', "")
    script = f'POSIX path of (choose file name with prompt "{prompt}" default name "{safe}")'
    res = subprocess.run(["osascript", "-e", script], capture_output=True, text=True, check=False)
    if res.returncode == 0 and res.stdout.strip():
        return res.stdout.strip()
    return None


def _autoload_default_dbc(session: MeasurementSession, initial_dbc: Optional[Path] = None) -> None:
    candidates = []
    if initial_dbc is not None:
        candidates.append(initial_dbc)
    candidates.extend([
        PROJECT_ROOT / "examples" / "esp32_vehicle_example.dbc",
        PROJECT_ROOT.parent / "CANDatabaseEditor" / "examples" / "esp32_vehicle_example.dbc",
    ])
    for cand in candidates:
        if cand.is_file():
            try:
                session.load_dbc_text(cand.read_text(encoding="utf-8", errors="replace"), name=cand.stem, path=str(cand.resolve()))
                return
            except Exception:
                pass


def create_server(
    host: str = "127.0.0.1",
    port: int = 0,
    initial_dbc: Optional[Path] = None,
) -> ThreadingHTTPServer:
    session = MeasurementSession()
    _autoload_default_dbc(session, initial_dbc=initial_dbc)

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, payload: Dict[str, Any], status: int = HTTPStatus.OK) -> None:
            raw = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(body.decode("utf-8"))

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                html = (ASSETS_DIR / "index.html").read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return

            if path == "/api/state":
                st = session.get_status()
                st["devices"] = discover_all_interfaces()
                with session._lock:
                    st["recent_trace"] = list(session.trace_ring)[-400:]
                    st["fixed_table"] = list(session.fixed_table.values())
                self._send_json(st)
                return

            if path == "/api/devices":
                self._send_json({"devices": discover_all_interfaces()})
                return

            if path == "/api/events":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                q = session.subscribe_sse()
                try:
                    self.wfile.write(b": connected\n\n")
                    self.wfile.flush()
                    while True:
                        try:
                            evt = q.get(timeout=5.0)
                            chunk = f"data: {json.dumps(evt)}\n\n".encode("utf-8")
                        except queue.Empty:
                            chunk = b": ping\n\n"
                        self.wfile.write(chunk)
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    session.unsubscribe_sse(q)
                return

            if path == "/api/export-asc":
                with session._lock:
                    rows = list(session.trace_ring)
                lines = [write_asc_header()]
                for r in rows:
                    data_bytes = bytes.fromhex(r["data_hex"].replace(" ", "")) if r["data_hex"] else b""
                    f = CanFrame(
                        channel=r["channel"],
                        timestamp=r["timestamp"],
                        arb_id=r["arb_id"],
                        data=data_bytes,
                        is_extended=r["is_extended"],
                        is_fd=r["is_fd"],
                        brs=r["brs"],
                        esi=r["esi"],
                        is_rtr=r["is_rtr"],
                        is_error=r["is_error"],
                        direction=r["direction"],
                        msg_name=r["msg_name"],
                    )
                    lines.append(format_asc_line(f))
                lines.append("End TriggerBlock\n")
                raw = "".join(lines).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="canalyzer_trace.asc"')
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return

            if path == "/api/export-csv":
                with session._lock:
                    rows = list(session.trace_ring)
                out = ["Timestamp_s,Delta_ms,TS_Source,Channel,Dir,ID_Hex,Name,Type,DLC,Data_Hex,Decoded"]
                for r in rows:
                    ftype = "CANFD+BRS" if (r["is_fd"] and r["brs"]) else ("CANFD" if r["is_fd"] else "CAN")
                    if r["is_extended"]:
                        ftype += "_EXT"
                    dec_str = "; ".join(
                        f"{k}={v['phys']}{(' ' + v['unit']) if v.get('unit') else ''}"
                        + (f" ({v['enum']})" if v.get("enum") else "")
                        for k, v in (r.get("decoded") or {}).items()
                    ).replace('"', "'")
                    out.append(
                        f"{r['timestamp']:.6f},{r['delta_ms']:.3f},{r['ts_source']},"
                        f"{r['channel']},{r['direction']},{r['id_hex']},{r['msg_name']},"
                        f"{ftype},{r['dlc']},\"{r['data_hex']}\",\"{dec_str}\""
                    )
                raw = ("\n".join(out) + "\n").encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="canalyzer_trace.csv"')
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return

            self._send_json({"error": f"Unknown endpoint: {path}"}, HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            try:
                body = self._read_json()
                if path == "/api/start":
                    self._send_json(session.start())
                    return
                if path == "/api/stop":
                    self._send_json(session.stop())
                    return
                if path == "/api/clear":
                    session.clear_trace()
                    self._send_json(session.get_status())
                    return
                if path == "/api/channels":
                    cfgs = session.set_channels(body.get("channels", []))
                    st = session.get_status()
                    st["channels"] = cfgs
                    self._send_json(st)
                    return
                if path == "/api/demo":
                    session.set_demo_enabled(bool(body.get("enabled", False)))
                    self._send_json(session.get_status())
                    return
                if path == "/api/dbc/load":
                    text = str(body.get("dbc_text", ""))
                    name = str(body.get("name", "ImportedDBC"))
                    fpath_str = str(body.get("path", "")).strip()
                    if not text:
                        if body.get("browse"):
                            chosen = _mac_open_dialog("Import Vector .dbc database", ["dbc", "DBC", "txt", "public.text"])
                            if not chosen:
                                self._send_json({"cancelled": True})
                                return
                            fpath_str = chosen
                        if not fpath_str:
                            raise ValueError("No DBC file or content provided")
                        p = Path(fpath_str)
                        if not p.is_file():
                            raise FileNotFoundError(f"DBC file not found: {p}")
                        text = p.read_text(encoding="utf-8", errors="replace")
                        name = p.stem
                    loaded = session.load_dbc_text(text, name=name, path=fpath_str)
                    st = session.get_status()
                    st["loaded_dbc"] = loaded
                    self._send_json(st)
                    return
                if path == "/api/dbc/remove":
                    session.remove_dbc(str(body.get("name", "")))
                    self._send_json(session.get_status())
                    return
                if path == "/api/ig/save":
                    items = session.add_or_update_ig(body)
                    self._send_json({"ig_items": items})
                    return
                if path == "/api/ig/delete":
                    items = session.delete_ig(str(body.get("item_id", "")))
                    self._send_json({"ig_items": items})
                    return
                if path == "/api/ig/send":
                    item = session.send_ig_once(str(body.get("item_id", "")))
                    self._send_json({"item": item})
                    return
                if path == "/api/tx":
                    ch = int(body.get("channel", 1))
                    raw_id = body.get("arb_id", 0)
                    arb_id = int(raw_id, 0) if isinstance(raw_id, str) else int(raw_id)
                    hex_clean = "".join(c for c in str(body.get("data_hex", "")) if c in "0123456789abcdefABCDEF")
                    if len(hex_clean) % 2 != 0:
                        hex_clean += "0"
                    data = bytes.fromhex(hex_clean) if hex_clean else b""
                    session.send_frame(
                        channel=ch,
                        arb_id=arb_id,
                        data=data,
                        is_extended=bool(body.get("is_extended", False)),
                        is_fd=bool(body.get("is_fd", False)),
                        brs=bool(body.get("brs", False)),
                        is_rtr=bool(body.get("is_rtr", False)),
                    )
                    self._send_json({"ok": True})
                    return
                if path == "/api/plot":
                    keys = [str(k) for k in (body.get("keys") or [])]
                    window_s = float(body.get("window_s", 30.0))
                    self._send_json({"series": session.get_plot_series(keys, window_s=window_s)})
                    return
                if path == "/api/record/start":
                    fpath_str = str(body.get("path", "")).strip()
                    if body.get("browse") or not fpath_str:
                        chosen = _mac_save_dialog("trace_log.asc", "Record Vector .asc CAN Log")
                        if not chosen:
                            self._send_json({"cancelled": True})
                            return
                        fpath_str = chosen
                    if not fpath_str.lower().endswith(".asc"):
                        fpath_str += ".asc"
                    saved = session.start_recording(Path(fpath_str))
                    st = session.get_status()
                    st["record_path"] = saved
                    self._send_json(st)
                    return
                if path == "/api/record/stop":
                    session.stop_recording()
                    self._send_json(session.get_status())
                    return
                if path == "/api/replay-asc":
                    text = str(body.get("asc_text", ""))
                    if not text:
                        fpath_str = str(body.get("path", "")).strip()
                        if body.get("browse"):
                            chosen = _mac_open_dialog("Replay Vector .asc CAN Log", ["asc", "ASC", "txt", "public.text"])
                            if not chosen:
                                self._send_json({"cancelled": True})
                                return
                            fpath_str = chosen
                        if not fpath_str:
                            raise ValueError("No .asc file provided")
                        text = Path(fpath_str).read_text(encoding="utf-8", errors="replace")
                    cnt = session.replay_asc_text(text)
                    st = session.get_status()
                    st["replayed_frames"] = cnt
                    with session._lock:
                        st["recent_trace"] = list(session.trace_ring)[-400:]
                        st["fixed_table"] = list(session.fixed_table.values())
                    self._send_json(st)
                    return

                self._send_json({"error": f"Unknown endpoint: {path}"}, HTTPStatus.NOT_FOUND)
            except Exception as exc:
                self._send_json({"error": str(exc)}, HTTPStatus.BAD_REQUEST)

    server = ThreadingHTTPServer((host, port), Handler)
    server.canalyzer_session = session  # type: ignore[attr-defined]
    return server


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="CANAnalyzer Studio — Vector CANalyzer-style CAN/CAN-FD GUI")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8768)
    ap.add_argument("--dbc", default=None, help="Optional .dbc file to load at startup")
    ap.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = ap.parse_args(argv)

    srv = create_server(host=args.host, port=args.port, initial_dbc=Path(args.dbc) if args.dbc else None)
    actual_port = srv.server_address[1]
    url = f"http://{args.host}:{actual_port}/"
    print(f"CANAnalyzer Studio listening on {url}")
    if not args.no_browser:
        threading.Timer(0.35, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping CANAnalyzer Studio...")
    finally:
        try:
            srv.canalyzer_session.stop()  # type: ignore[attr-defined]
        except Exception:
            pass
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
