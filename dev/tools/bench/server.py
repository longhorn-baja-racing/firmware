"""LBR bench tool: build, flash, configure, and watch the boards from a browser.

    python3 dev/tools/lbr_bench.py          # then open http://127.0.0.1:8770/

Everything it does goes through the existing tools, so it behaves exactly like
them: builds, USB flashes, and CAN updates run dev/tools/lbr_deploy.py (with
ESP-IDF activated for each job); the live view decodes the Central's USB link
with dev/tools/lbr_decode.py; settings are the CONFIG_LBR_* symbols of each
target's sdkconfig (settings.py). Needs pyserial (the launcher finds ESP-IDF's
Python, which has it). Listens on 127.0.0.1 only.
"""

import collections
import json
import os
import queue
import re
import shlex
import signal
import struct
import subprocess
import sys
import threading
import time
import urllib.parse
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
ROOT = os.path.abspath(os.path.join(TOOLS, "..", ".."))
OUT = os.path.join(ROOT, "bench-out")
sys.path.insert(0, HERE)
sys.path.insert(0, TOOLS)

import lbr_decode  # noqa: E402
import lbr_deploy  # noqa: E402
import parsing  # noqa: E402
import settings  # noqa: E402

DEPLOY = os.path.join(TOOLS, "lbr_deploy.py")
CATALOG = os.path.join(ROOT, "dev", "tests", "fixtures", "catalog.json")
STAT_PERIOD_S = 2.0
PUSH_PERIOD_S = 0.5


def idf_version():
    try:
        with open(os.path.join(ROOT, ".idf-version")) as f:
            return f.read().strip()
    except OSError:
        return "v6.1"


def activate_script():
    return os.path.expanduser("~/.espressif/tools/activate_idf_%s.sh" % idf_version())


def shell_line(argv):
    """argv as one bash line, with ESP-IDF activated unless it already is.
    The activate script is sourced from a plain `bash -c` line (it must not
    see positional arguments)."""
    def quote(a):  # "$IDF_PATH/..." stays expandable; everything else is literal
        if a.startswith("$IDF_PATH"):
            return '"$IDF_PATH"' + shlex.quote(a[len("$IDF_PATH"):])
        return shlex.quote(a)

    line = " ".join(quote(a) for a in argv)
    if os.environ.get("IDF_PATH"):
        return line
    return ". %s >/dev/null 2>&1 && %s" % (shlex.quote(activate_script()), line)


class Hub:
    """Server-sent events to every open page."""

    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []

    def add(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            self.clients.append(q)
        return q

    def remove(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def send(self, msg):
        data = "data: " + json.dumps(msg) + "\n\n"
        with self.lock:
            for q in self.clients:
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass  # a stalled page misses lines; the next state push catches it up


# --------------------------------------------------------------------------
# Jobs: one tool run at a time, its output streamed line by line


class Jobs:
    def __init__(self, hub, monitor):
        self.hub, self.monitor = hub, monitor
        self.lock = threading.Lock()
        self.current = None
        self.seq = 0
        self.history = collections.deque(maxlen=20)

    def busy(self):
        with self.lock:
            return self.current is not None

    def start(self, title, argv, port=None, on_done=None):
        with self.lock:
            if self.current is not None:
                raise RuntimeError("another job is running: %s" % self.current["title"])
            self.seq += 1
            job = {"id": self.seq, "title": title, "argv": argv, "port": port, "rc": None,
                   "started": time.time(), "lines": collections.deque(maxlen=4000)}
            self.current = job
        threading.Thread(target=self._run, args=(job, on_done), daemon=True).start()
        return job["id"]

    def cancel(self):
        """Stop the running job and everything it started (idf.py, ninja, the
        compilers, esptool): the job runs in its own process group."""
        with self.lock:
            job = self.current
        proc = job.get("proc") if job else None
        if proc is None:
            return
        job["cancelled"] = True
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            return

        def kill_later():
            time.sleep(5)
            try:
                os.killpg(proc.pid, signal.SIGKILL)  # anything that ignored SIGTERM
            except ProcessLookupError:
                pass
        threading.Thread(target=kill_later, daemon=True).start()

    def _line(self, job, text, cr=False):
        job["lines"].append(text)
        self.hub.send({"type": "job_line", "id": job["id"], "text": text, "cr": cr})

    def _run(self, job, on_done):
        resume = None
        try:
            if job["port"] and self.monitor.port == job["port"]:
                resume = job["port"]
                self.monitor.stop()  # one user per serial port
            self._execute(job)
            if on_done:
                on_done(job)
        except Exception as e:  # never leave the tool stuck "busy"
            job["rc"] = job["rc"] if job["rc"] is not None else -1
            self._line(job, "bench tool error: %r" % e)
        finally:
            job.pop("proc", None)
            with self.lock:
                self.current = None
                self.history.appendleft({k: job[k] for k in ("id", "title", "rc", "started")})
            if job.get("cancelled"):
                self._line(job, "stopped")
            self.hub.send({"type": "job_end", "id": job["id"], "rc": job["rc"],
                           "title": job["title"], "cancelled": bool(job.get("cancelled"))})
            if resume:
                self.monitor.start(resume)

    def _execute(self, job):
        self.hub.send({"type": "job_start", "id": job["id"], "title": job["title"]})
        self._line(job, "$ " + " ".join(job["argv"]))
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        try:
            proc = subprocess.Popen(["bash", "-c", shell_line(job["argv"])], cwd=ROOT, env=env,
                                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, start_new_session=True)
            job["proc"] = proc
            buf = b""
            while True:
                chunk = proc.stdout.read1(4096)
                if not chunk:
                    break
                buf += chunk
                while True:
                    m = re.search(rb"[\r\n]", buf)
                    if not m:
                        break
                    piece, sep = buf[:m.start()], buf[m.start():m.end()]
                    buf = buf[m.end():]
                    if sep == b"\r" and buf.startswith(b"\n"):
                        buf, sep = buf[1:], b"\n"
                    self._line(job, piece.decode("utf-8", "replace"), cr=sep == b"\r")
            if buf:
                self._line(job, buf.decode("utf-8", "replace"))
            job["rc"] = proc.wait()
        except OSError as e:
            self._line(job, "cannot run: %s" % e)
            job["rc"] = -1


# --------------------------------------------------------------------------
# The Central's USB link: STAT, live values, events, log text, SD logs


class Monitor:
    def __init__(self, hub):
        self.hub = hub
        self.cat = lbr_decode.Catalog(CATALOG)
        self.lock = threading.Lock()
        self.port = None
        self.thread = None
        self.stop_flag = threading.Event()
        self.reset()

    def reset(self):
        self.ser = None
        self.status = "off"
        self.error = None
        self.packets = 0
        self.lost = 0
        self.bad = 0
        self.last_seq = None
        self.last_packet = 0.0
        self.stat = None
        self.stat_time = 0.0
        self.texts = collections.deque(maxlen=400)
        self.events = collections.deque(maxlen=300)
        self.values = {}
        self.files = []
        self.files_note = None  # why the last LIST came back empty ("ERR no card")
        self.file_op = None  # {"kind": "list"|"dump", ...}
        self.cmd_q = queue.Queue()
        self.dirty = True

    # -- control ---------------------------------------------------------

    def start(self, port, baud=921600):
        self.stop()
        with self.lock:
            self.reset()
            self.port, self.status = port, "connecting"
            self.stop_flag.clear()
            self.thread = threading.Thread(target=self._run, args=(port, baud), daemon=True)
            self.thread.start()
        self.push(force=True)

    def stop(self):
        t = self.thread
        if t is not None:
            self.stop_flag.set()
            t.join(timeout=3)
        with self.lock:
            self.thread, self.port = None, None
            self.status = "off"
        self.push(force=True)

    def command(self, line):
        self.cmd_q.put(line)

    # -- state -----------------------------------------------------------

    def snapshot(self):
        with self.lock:
            age = time.monotonic() - self.last_packet if self.last_packet else None
            return {
                "port": self.port, "status": self.status, "error": self.error,
                "packets": self.packets, "lost": self.lost, "bad": self.bad,
                "silent_s": round(age, 1) if age is not None else None,
                "stat": self.stat,
                "stat_age_s": round(time.monotonic() - self.stat_time, 1) if self.stat_time else None,
                "values": sorted(self.values.values(), key=lambda v: (v["node"], v["name"])),
                "events": list(self.events)[-100:],
                "texts": list(self.texts)[-150:],
                "files": self.files,
                "files_note": self.files_note,
                "file_op": dict(self.file_op) if self.file_op else None,
            }

    def push(self, force=False):
        if force or self.dirty:
            self.dirty = False
            self.hub.send({"type": "monitor", "data": self.snapshot()})

    # -- the reader ------------------------------------------------------

    def _run(self, port, baud):
        try:
            import serial  # pyserial
        except ImportError:
            with self.lock:
                self.status, self.error = "error", "pyserial is missing (pip install pyserial)"
            self.push(force=True)
            return
        try:
            # Default DTR/RTS, like lbr_decode.py: changing either one on open
            # pulses EN through the dev board's auto-reset circuit.
            ser = serial.Serial(port, baud, timeout=0.05)
        except (serial.SerialException, OSError) as e:
            with self.lock:
                self.status, self.error = "error", "cannot open %s: %s" % (port, e)
            self.push(force=True)
            return
        with self.lock:
            self.ser, self.status = ser, "listening"
        try:
            self._loop(ser, serial)
        except Exception as e:  # a bug here must show, not freeze the page on "connected"
            with self.lock:
                self.status, self.error = "error", "monitor stopped: %r" % e
        finally:
            ser.close()
            with self.lock:
                self.ser = None
                if self.file_op and self.file_op["kind"] == "dump":
                    self._file_done("the connection closed")
                self.file_op = None
                if self.status != "error":
                    self.status = "off"
            self.push(force=True)

    def _loop(self, ser, serial):
        dec = lbr_decode.BusDecoder(self.cat)
        buf, next_stat, next_push = b"", 0.0, 0.0
        while not self.stop_flag.is_set():
            now = time.monotonic()
            try:
                try:
                    while True:
                        ser.write((self.cmd_q.get_nowait() + "\n").encode("ascii"))
                except queue.Empty:
                    pass
                dumping = self.file_op is not None and self.file_op["kind"] == "dump"
                if now >= next_stat and not dumping:
                    ser.write(b"STAT\n")
                    next_stat = now + STAT_PERIOD_S
                data = ser.read(8192)
            except (serial.SerialException, OSError) as e:
                with self.lock:
                    self.status, self.error = "error", "port lost (unplugged?): %s" % e
                return
            if data:
                buf += data
                *frames, buf = buf.split(b"\0")
                for fr in frames:
                    if fr:
                        self._frame(dec, fr)
                if len(buf) > 65536:
                    buf = b""  # no delimiter in 64 KB: not our link
            with self.lock:
                if self.status == "listening" and self.packets:
                    self.status = "connected"
                silent = self.last_packet and now - self.last_packet > 3
                if self.status == "connected" and silent:
                    self.status = "silent"
                    self.dirty = True
                elif self.status == "silent" and not silent:
                    self.status = "connected"
                    self.dirty = True
                self._file_timeout(now)
            if now >= next_push:
                self.push()
                next_push = now + PUSH_PERIOD_S

    def _frame(self, dec, fr):
        try:
            hdr, records = lbr_decode.parse_packet(lbr_decode.cobs_decode(fr))
        except ValueError:
            with self.lock:
                self.bad += 1
            return  # boot ROM text, a panic, or line noise
        with self.lock:
            self.packets += 1
            self.last_packet = time.monotonic()
            if self.last_seq is not None:
                gap = ((hdr["seq"] - self.last_seq) & 0xFFFFFFFF) - 1
                if 0 < gap < 1000000:
                    self.lost += gap
            self.last_seq = hdr["seq"]
            self.dirty = True
            for rtype, p in records:
                try:
                    self._record(dec, rtype, p)
                except (ValueError, struct.error, IndexError, KeyError):
                    self.bad += 1

    def _record(self, dec, rtype, p):
        cat = self.cat
        if rtype == lbr_decode.REC_TEXT:
            text = p.decode("latin-1")
            if parsing.is_stat_start(text.split("\n", 1)[0]):
                self.stat = parsing.parse_stat(text)
                self.stat_time = time.monotonic()
                return
            if self.file_op and text.startswith("ERR"):
                if self.file_op["kind"] == "dump":
                    self._file_done("failed: %s" % text)
                else:
                    self.files, self.files_note, self.file_op = [], text, None
            for line in text.splitlines() or [""]:
                self.texts.append({"t": time.time(), "text": line})
        elif rtype == lbr_decode.REC_CAN_FRAME:
            d = lbr_decode.decode_can_record(cat, dec, p)
            for s in d.get("samples", []):
                node = cat.nodes.get(s["source"], "node %d" % s["source"])
                if s["signal"] in cat.event_ids:
                    self.events.append({"t": time.time(), "t_us": s["t_us"], "node": node,
                                        "kind": s["name"], "text": cat.value(s)})
                    continue
                info = cat.signals.get(s["signal"], {})
                self.values[(node, s["name"])] = {
                    "node": node, "name": s["name"], "value": cat.value(s),
                    "unit": info.get("unit", ""), "valid": s["valid"], "synced": s["synced"],
                    "t_us": s["t_us"], "seen": time.time()}
        elif rtype == lbr_decode.REC_FILE_INFO and self.file_op and self.file_op["kind"] == "list":
            size = struct.unpack_from("<I", p)[0]
            self.file_op["found"].append({"name": p[4:].decode("ascii", "replace"), "size": size})
            self.file_op["last"] = time.monotonic()
        elif rtype == lbr_decode.REC_FILE_CHUNK and self.file_op and self.file_op["kind"] == "dump":
            op = self.file_op
            off = struct.unpack_from("<I", p)[0]
            op["fh"].seek(off)
            op["fh"].write(p[4:])
            op["got"] += len(p) - 4
            op["last"] = time.monotonic()
        elif rtype == lbr_decode.REC_FILE_END and self.file_op and self.file_op["kind"] == "dump":
            end, crc = struct.unpack_from("<II", p)
            op = self.file_op
            op["fh"].flush()
            with open(op["path"] + ".part", "rb") as f:
                data = f.read()
            got = zlib.crc32(data) & 0xFFFFFFFF
            if len(data) == end and got == crc:
                self._file_done(None, verified=True)
            else:
                self._file_done("damaged: %d of %d bytes, crc %08x, the Central sent %08x (packets "
                                "lost? download again)" % (len(data), end, got, crc))

    # -- SD logs (LIST / DUMP), under self.lock ---------------------------

    def list_logs(self):
        with self.lock:
            if self.ser is None:
                raise RuntimeError("not connected to a Central")
            if self.file_op:
                raise RuntimeError("a log operation is running")
            self.file_op = {"kind": "list", "found": [], "last": time.monotonic()}
        self.command("LIST")

    def dump(self, name):
        if not re.match(r"^[A-Za-z0-9_.-]{1,40}$", name):
            raise ValueError("bad log name")
        os.makedirs(OUT, exist_ok=True)
        path = os.path.join(OUT, name)
        with self.lock:
            if self.ser is None:
                raise RuntimeError("not connected to a Central")
            if self.file_op:
                raise RuntimeError("a log operation is running")
            size = next((f["size"] for f in self.files if f["name"] == name), None)
            self.file_op = {"kind": "dump", "name": name, "path": path, "size": size,
                            "fh": open(path + ".part", "wb"), "got": 0,
                            "last": time.monotonic()}
        self.command("DUMP " + name)

    def _file_timeout(self, now):
        op = self.file_op
        if op is None:
            return
        if op["kind"] == "list" and now - op["last"] > 2.0:
            self.files = op["found"]
            self.files_note = None if op["found"] else "the card has no sessions"
            self.file_op = None
            self.dirty = True
        elif op["kind"] == "dump" and now - op["last"] > 10.0:
            self._file_done("no data for 10 s (the Central stopped answering)")

    def _file_done(self, error, verified=False):
        op = self.file_op
        self.file_op = None
        self.dirty = True
        op["fh"].close()
        if error:
            os.remove(op["path"] + ".part")
            self.texts.append({"t": time.time(), "text": "DUMP %s %s" % (op["name"], error)})
            self.hub.send({"type": "log_done", "name": op["name"], "error": error})
            return
        os.replace(op["path"] + ".part", op["path"])
        self.hub.send({"type": "log_done", "name": op["name"], "error": None, "bytes": op["got"],
                       "verified": verified})


# --------------------------------------------------------------------------
# Targets, boards, settings


class Targets:
    def __init__(self):
        self.entries = settings.parse_kconfig(settings.kconfig_files())
        self.image_cache = {}

    def chip(self, t):
        bench = lbr_deploy.BENCH.get(t)
        if bench:
            return bench[0]
        values = self.values(t)
        raw = values.get("IDF_TARGET") if values else None
        if raw:
            return settings.parse_value("string", raw)
        try:
            with open(os.path.join(lbr_deploy.NODES, lbr_deploy.TARGETS[t][0],
                                   "sdkconfig.defaults")) as f:
                text = f.read()
            m = re.search(r'^CONFIG_IDF_TARGET="(\w+)"', text, re.M)
            return m.group(1) if m else None
        except OSError:
            return None

    def sdkconfig(self, t):
        proj, _, sdk, _ = lbr_deploy.target_paths(t)
        return sdk or os.path.join(proj, "sdkconfig")

    def values(self, t):
        try:
            return settings.read_sdkconfig(self.sdkconfig(t))
        except OSError:
            return None

    def image(self, t):
        _, build, _, _ = lbr_deploy.target_paths(t)
        path = os.path.join(build, "lbr_%s.bin" % lbr_deploy.TARGETS[t][0])
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            return None
        hit = self.image_cache.get(t)
        if hit and hit[0] == mtime:
            return hit[1]
        try:
            img = lbr_deploy.Image(t)
            info = {"version": img.version, "hash": img.hash, "built": img.mtime,
                    "bytes": len(img.data)}
        except SystemExit as e:
            info = {"error": str(e).replace("ERROR: ", "").strip()}
        self.image_cache[t] = (mtime, info)
        return info

    def listing(self):
        out = []
        for t, (app, pos, board, how) in lbr_deploy.TARGETS.items():
            out.append({"name": t, "app": app, "position": pos, "board": board, "update": how,
                        "bench": t in lbr_deploy.BENCH, "chip": self.chip(t),
                        "has_settings": os.path.exists(self.sdkconfig(t)),
                        "image": self.image(t)})
        return out

    def settings(self, t):
        values = self.values(t)
        chip = self.chip(t)
        if values is None:
            return {"target": t, "chip": chip, "exists": False,
                    "path": os.path.relpath(self.sdkconfig(t), ROOT)}
        return {"target": t, "chip": chip, "exists": True,
                "path": os.path.relpath(self.sdkconfig(t), ROOT),
                "groups": settings.view(self.entries, values),
                "issues": settings.check(self.entries, values, chip)}

    def save(self, t, edits, force=False):
        values = self.values(t)
        if values is None:
            raise ValueError("%s has no settings file yet: create it first" % t)
        changes, merged = settings.apply(self.entries, values, edits)
        issues = settings.check(self.entries, merged, self.chip(t))
        if any(i["level"] == "error" for i in issues) and not force:
            return {"saved": False, "issues": issues}
        if changes:
            settings.write_sdkconfig(self.sdkconfig(t), changes)
        return {"saved": True, "changed": sorted(changes), "issues": issues}

    def idf_argv(self, t, *action):
        proj, build, sdk, overlay = lbr_deploy.target_paths(t)
        argv = ["python", "$IDF_PATH/tools/idf.py", "-C", proj, "-B", build]
        if sdk:
            argv += ["-DSDKCONFIG=" + sdk, "-DLBR_SDKCONFIG_EXTRA=" + overlay]
        if t in lbr_deploy.BENCH:
            argv += ["-DIDF_TARGET=" + lbr_deploy.BENCH[t][0]]
        return argv + list(action)


def list_ports():
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    out = []
    for p in list_ports.comports():
        if not p.vid:
            continue  # built-in UARTs, not a board on USB
        c = parsing.classify_port(p.vid, p.description)
        out.append({"port": p.device, "vid": p.vid, "pid": p.pid, "serial": p.serial_number,
                    "description": p.description, "kind": c["kind"],
                    "uart_bridge": c["uart_bridge"]})
    return sorted(out, key=lambda x: x["port"])


# --------------------------------------------------------------------------
# HTTP


class App:
    def __init__(self):
        self.hub = Hub()
        self.monitor = Monitor(self.hub)
        self.jobs = Jobs(self.hub, self.monitor)
        self.targets = Targets()
        self.chips_path = os.path.join(OUT, "boards.json")
        try:  # what Identify found, by the adapter's USB serial number (survives restarts)
            with open(self.chips_path) as f:
                self.chips = json.load(f)
        except (OSError, ValueError):
            self.chips = {}

    def chip_key(self, p):
        return p.get("serial") or p["port"]

    def state(self):
        job = self.jobs.current
        return {
            "targets": self.targets.listing(),
            "ports": [dict(p, chip=self.chips.get(self.chip_key(p))) for p in list_ports()],
            "job": {"id": job["id"], "title": job["title"], "lines": list(job["lines"])[-400:]}
            if job else None,
            "history": list(self.jobs.history),
            "monitor": self.monitor.snapshot(),
            "out_dir": os.path.relpath(OUT, ROOT),
            "out_files": sorted(os.listdir(OUT)) if os.path.isdir(OUT) else [],
            "idf_active": bool(os.environ.get("IDF_PATH")) or os.path.exists(activate_script()),
        }

    def start_job(self, req):
        kind = req.get("kind")
        t = req.get("target")
        port = req.get("port")
        if t is not None and t not in lbr_deploy.TARGETS:
            raise ValueError("unknown target %s" % t)
        if port is not None and port not in [p["port"] for p in list_ports()]:
            raise ValueError("no board on %s" % port)
        if kind in ("flash", "status", "can", "identify") and not port:
            raise ValueError("choose the board's port first")
        if kind in ("build", "flash", "settings_file") and t is None:
            raise ValueError("choose a target first")
        py = "python"  # ESP-IDF's Python once the job's shell has activated ESP-IDF
        if kind == "build":
            return self.jobs.start("Build %s" % t, [py, DEPLOY, "build", t])
        if kind == "flash":
            return self.jobs.start("Build + flash %s on %s" % (t, port),
                                   [py, DEPLOY, "usb", t, "--port", port], port=port)
        if kind == "settings_file":
            return self.jobs.start("Create the settings of %s" % t,
                                   self.targets.idf_argv(t, "reconfigure"))
        if kind == "status":
            return self.jobs.start("Ask every CAN node through %s" % port,
                                   [py, DEPLOY, "status", "--port", port], port=port)
        if kind == "can":
            nodes = req.get("targets") or []
            for n in nodes:
                if n not in lbr_deploy.CAN_TARGETS:
                    raise ValueError("%s is not updated over CAN" % n)
            argv = [py, DEPLOY, "can", "--port", port, "--yes"] + nodes
            if req.get("skip_missing"):
                argv.append("--skip-missing")
            return self.jobs.start("Update over CAN through %s: %s" % (port, ", ".join(nodes) or
                                                                       "every node"),
                                   argv, port=port)
        if kind == "identify":
            key = next((self.chip_key(p) for p in list_ports() if p["port"] == port), port)

            def done(job):
                info = parsing.parse_esptool("\n".join(job["lines"]))
                if info:
                    self.chips[key] = info
                    os.makedirs(OUT, exist_ok=True)
                    with open(self.chips_path, "w") as f:
                        json.dump(self.chips, f, indent=1)
                self.hub.send({"type": "state_changed"})
            return self.jobs.start("Identify the board on %s" % port,
                                   [py, "-m", "esptool", "--port", port, "flash-id"], port=port,
                                   on_done=done)
        raise ValueError("unknown job %s" % kind)


def make_handler(app, port):
    allowed_hosts = {"127.0.0.1:%d" % port, "localhost:%d" % port}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def host_ok(self):
            """Refuse requests for any other host name (DNS rebinding: a web page
            whose name points at 127.0.0.1 must not drive the tool)."""
            if self.headers.get("Host") in allowed_hosts:
                return True
            self.send_body(403, b"bench tool: use http://127.0.0.1:%d/" % port, "text/plain")
            return False

        def do_GET(self):
            if not self.host_ok():
                return
            try:
                self.get()
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as e:
                sys.stderr.write("GET %s failed: %r\n" % (self.path, e))
                self.send_json({"error": "bench tool error: %r" % e}, 500)

        def do_POST(self):
            if not self.host_ok():
                return
            try:
                self.post()
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as e:
                sys.stderr.write("POST %s failed: %r\n" % (self.path, e))
                self.send_json({"error": "bench tool error: %r" % e}, 500)

        def send_body(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, obj, code=200):
            self.send_body(code, json.dumps(obj).encode(), "application/json")

        def get(self):
            url = urllib.parse.urlparse(self.path)
            q = urllib.parse.parse_qs(url.query)
            if url.path in ("/", "/index.html"):
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    return self.send_body(200, f.read(), "text/html; charset=utf-8")
            if url.path == "/monstera.svg":
                with open(os.path.join(ROOT, "docs", "assets", "monstera.svg"), "rb") as f:
                    return self.send_body(200, f.read(), "image/svg+xml")
            if url.path == "/api/state":
                return self.send_json(app.state())
            if url.path == "/api/settings":
                t = q.get("target", [""])[0]
                if t not in lbr_deploy.TARGETS:
                    return self.send_json({"error": "unknown target"}, 400)
                return self.send_json(app.targets.settings(t))
            if url.path.startswith("/files/"):
                name = os.path.basename(urllib.parse.unquote(url.path[len("/files/"):]))
                path = os.path.join(OUT, name)
                if not name or not os.path.isfile(path):
                    return self.send_error(404)
                with open(path, "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Disposition", 'attachment; filename="%s"' % name)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if url.path == "/events":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                cq = app.hub.add()
                try:
                    self.wfile.write(b": hello\n\n")
                    self.wfile.flush()
                    while True:
                        try:
                            self.wfile.write(cq.get(timeout=15).encode())
                        except queue.Empty:
                            self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    app.hub.remove(cq)
                return
            self.send_error(404)

        def post(self):
            # Same-origin requests only: a page on another site must not drive the tool.
            origin = self.headers.get("Origin")
            if origin and urllib.parse.urlparse(origin).netloc not in allowed_hosts:
                return self.send_json({"error": "cross-origin request refused"}, 403)
            n = int(self.headers.get("Content-Length", "0"))
            try:
                req = json.loads(self.rfile.read(min(n, 65536)) or b"{}")
            except ValueError:
                return self.send_json({"error": "bad JSON"}, 400)
            try:
                if self.path == "/api/job":
                    return self.send_json({"id": app.start_job(req)})
                if self.path == "/api/job/cancel":
                    app.jobs.cancel()
                    return self.send_json({"ok": True})
                if self.path == "/api/settings":
                    t = req.get("target")
                    if t not in lbr_deploy.TARGETS:
                        raise ValueError("unknown target")
                    if app.jobs.busy():
                        raise RuntimeError("wait for the running job to finish")
                    return self.send_json(app.targets.save(t, req.get("edits") or {},
                                                           bool(req.get("force"))))
                if self.path == "/api/monitor":
                    if req.get("action") == "start":
                        if app.jobs.busy() and app.jobs.current.get("port") == req.get("port"):
                            raise RuntimeError("a job is using that port")
                        app.monitor.start(req["port"])
                    else:
                        app.monitor.stop()
                    return self.send_json({"ok": True})
                if self.path == "/api/logs":
                    a = req.get("action")
                    if a == "list":
                        app.monitor.list_logs()
                    elif a == "dump":
                        app.monitor.dump(req.get("name", ""))
                    elif a == "csv":
                        return self.send_json(export_csv(app.monitor.cat, req.get("name", "")))
                    else:
                        raise ValueError("unknown log action")
                    return self.send_json({"ok": True})
            except (ValueError, RuntimeError, KeyError) as e:
                return self.send_json({"error": str(e)}, 400)
            self.send_error(404)

    return Handler


def export_csv(cat, name):
    name = os.path.basename(name)
    src = os.path.join(OUT, name)
    if not os.path.isfile(src):
        raise ValueError("no such log in %s" % os.path.relpath(OUT, ROOT))
    dst = os.path.splitext(src)[0] + ".csv"
    with open(src, "rb") as f:
        data = f.read()
    try:
        with open(dst, "w", encoding="utf-8", newline="") as out:
            lbr_decode.export_csv(cat, data, out)
    except lbr_decode.CatalogMismatch as e:
        os.remove(dst)
        raise ValueError(str(e))
    return {"csv": os.path.basename(dst)}


def serve(port):
    app = App()
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(app, port))
    server.daemon_threads = True
    print("LBR bench tool: http://127.0.0.1:%d/  (Ctrl+C to stop)" % port, flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.monitor.stop()
        app.jobs.cancel()
