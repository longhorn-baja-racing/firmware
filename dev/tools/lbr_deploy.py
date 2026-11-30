#!/usr/bin/env python3
"""Build and deploy LBR firmware. Step-by-step guide: docs/deploying.md.

  central, cockpit         USB cable to that board        (lbr_deploy.py usb ...)
  the seven CAN nodes      over CAN, through the Central  (lbr_deploy.py can ...)
  any board, first time    USB cable to that board        (lbr_deploy.py usb ...)
  bench boards             USB (central_s3: the Central on an ESP32-S3 dev board)
  pit (LoRa receiver)      USB cable to the Heltec WiFi LoRa 32 V3 (never on the car)

The same steps in a browser: python3 dev/tools/lbr_bench.py

Commands:
  lbr_deploy.py list
      every target, its board, and how it is updated
  lbr_deploy.py build [TARGET ...] [--sync-hardware] [--allow-mismatch]
      build images (default: every car target) with each node's own sdkconfig
  lbr_deploy.py menuconfig TARGET
      edit a target's settings (pins, inputs) in the config its builds use
  lbr_deploy.py usb TARGET --port PORT [--sync-hardware] [--allow-mismatch]
      build TARGET and flash it over a USB cable plugged into that board
  lbr_deploy.py coredump TARGET --port PORT
      read the core dump a panic left in that board's flash (USB cable to it)
  lbr_deploy.py status --port PORT
      ask every CAN node (through the Central) what it runs vs. the local builds
  lbr_deploy.py can --port PORT [TARGET ...] [--force] [--yes] [--skip-missing]
                    [--allow-mismatch]
      update CAN nodes through the Central: stage every image first, then
      switch all of them together, then check each one confirmed itself

Settings checks (build, usb, can): a node's sdkconfig (gitignored, per laptop)
wins over every sdkconfig.defaults, so an old value can outlive a change in the
repo. These commands refuse when
  - a CAN board's bit rate (CONFIG_LBR_CAN_BITRATE) differs from the default in
    lbrlib/components/lbr_hw/Kconfig (the car's bus),
  - boards that talk to each other disagree (LoRa radio: central, central_s3,
    pit; WiFi: central, cockpit),
  - car/nodes/<app>/sdkconfig.hardware (pins exported for that board, applied
    as an extra defaults file) sets a value the sdkconfig does not have:
    --sync-hardware writes those values into the sdkconfig.
--allow-mismatch turns these refusals into warnings (bench tests only).

ESP-IDF must be active (. ~/.espressif/tools/activate_idf_v6.1.sh) for build,
menuconfig, and usb. status and can need pyserial (pip install pyserial).
"""

import argparse
import base64
import hashlib
import importlib.util
import json
import os
import re
import struct
import subprocess
import sys
import time
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
NODES = os.path.join(ROOT, "car", "nodes")
MARK = os.path.join(ROOT, "docs", "assets", "monstera.txt")


def mark():
    """The programmer's mark (monstera leaf by Cyrus Nil), or "" if missing."""
    try:
        with open(MARK) as f:
            return f.read()
    except OSError:
        return ""


# target -> (app directory, corner position or None, chip, how it is updated)
TARGETS = {
    "central":      ("central", None, "ESP32-C5-WROOM-1-N16R8", "usb"),
    "powertrain":   ("powertrain", None, "ESP32-C5-WROOM-1-N8R8", "can"),
    "driver_input": ("driver_input", None, "ESP32-C5-WROOM-1-N8R8", "can"),
    "stress":       ("stress", None, "ESP32-C5-WROOM-1-N8R8", "can"),
    "corner_fl":    ("corner", "fl", "ESP32-C5-WROOM-1-N8R8", "can"),
    "corner_fr":    ("corner", "fr", "ESP32-C5-WROOM-1-N8R8", "can"),
    "corner_bl":    ("corner", "bl", "ESP32-C5-WROOM-1-N8R8", "can"),
    "corner_br":    ("corner", "br", "ESP32-C5-WROOM-1-N8R8", "can"),
    "cockpit":      ("cockpit", None, "ESP32-C5-WROOM-1-N8R8", "usb"),
    "central_s3":   ("central", None, "ESP32-S3 bench", "usb"),
    "pit":          ("pit", None, "Heltec WiFi LoRa 32 V3", "usb"),
}
CAN_TARGETS = [t for t, v in TARGETS.items() if v[3] == "can"]

# Bench targets: a car app built for a dev board on the bench, never for the car.
# target -> (chip, settings overlay). Own build directory and sdkconfig.<target>.
BENCH = {
    "central_s3": ("esp32s3", os.path.join(HERE, "bench", "central_s3.defaults")),
}
# Pit-side boards: built and flashed like the others, but never on the car.
PIT = {"pit"}
CAR_TARGETS = [t for t in TARGETS if t not in BENCH and t not in PIT]

# Per-laptop pin settings exported for a board (gitignored like the sdkconfig).
HARDWARE = "sdkconfig.hardware"
LBR_HW_KCONFIG = os.path.join(ROOT, "lbrlib", "components", "lbr_hw", "Kconfig")
# Boards on the CAN bus: one bit rate for all of them.
CAN_BOARDS = ["central", "central_s3"] + CAN_TARGETS
# Settings that must agree between boards that talk to each other.
MUST_AGREE = [
    ("the LoRa link (the pit receiver must hear the Central)", ["central", "central_s3", "pit"],
     ["LBR_LORA_RADIO_SX126X", "LBR_LORA_FREQ_HZ", "LBR_LORA_SF", "LBR_LORA_BW_KHZ",
      "LBR_LORA_CR", "LBR_LORA_SYNC_WORD"]),
    ("the cockpit link (the cockpit joins the Central's WiFi)", ["central", "cockpit"],
     ["LBR_WIFI_SSID", "LBR_WIFI_PASSWORD", "LBR_WIFI_CHANNEL", "LBR_WIFI_5GHZ",
      "LBR_COCKPIT_ENABLE"]),
]

CHUNK = 448        # image bytes per DATA line (LBR_UPD_LINE_DATA_MAX)
FRAME_BYTES = 7    # image bytes per CAN frame
CONFIRM_WAIT_S = 120  # node reboot + sync + confirm (it rolls back after 60 s)


def die(msg):
    sys.exit("\nERROR: " + msg)


# --------------------------------------------------------------------------
# Builds


def target_paths(target):
    """(project, build dir, sdkconfig or None = the project's own, overlay or None)."""
    app, pos, _, _ = TARGETS[target]
    proj = os.path.join(NODES, app)
    if target in BENCH:
        return (proj, os.path.join(proj, "build-" + target), os.path.join(proj, "sdkconfig." + target),
                BENCH[target][1])
    if pos is None:
        return proj, os.path.join(proj, "build"), None, None
    return (proj, os.path.join(proj, "build-" + target), os.path.join(proj, "sdkconfig." + target),
            os.path.join(proj, "positions", pos + ".defaults"))


def hardware_file(target):
    """car/nodes/<app>/sdkconfig.hardware if this laptop has one, else None."""
    path = os.path.join(NODES, TARGETS[target][0], HARDWARE)
    return path if os.path.exists(path) else None


def sdkconfig_path(target):
    proj, _, sdkconfig, _ = target_paths(target)
    return sdkconfig or os.path.join(proj, "sdkconfig")


def idf_defines(target):
    """The -D options every idf.py call for this target takes. The extra
    defaults are always given, empty or not, so a value cached by an earlier
    build never lingers in the build directory."""
    _, _, sdkconfig, overlay = target_paths(target)
    extra = [p for p in (overlay, hardware_file(target)) if p]
    out = ["-DSDKCONFIG=" + sdkconfig] if sdkconfig else []
    out.append("-DLBR_SDKCONFIG_EXTRA=" + ";".join(extra))
    if target in BENCH:
        out.append("-DIDF_TARGET=" + BENCH[target][0])
    return out


def idf_cmd(target, *action):
    if not os.environ.get("IDF_PATH"):
        die("ESP-IDF is not active. Run:  . ~/.espressif/tools/activate_idf_v6.1.sh")
    proj, build, _, _ = target_paths(target)
    cmd = [sys.executable, os.path.join(os.environ["IDF_PATH"], "tools", "idf.py"), "-C", proj,
           "-B", build]
    return cmd + idf_defines(target) + list(action)


def run(cmd):
    print("$ " + " ".join(cmd), flush=True)
    return subprocess.call(cmd)


def check_corner_config(target):
    """The position in a corner's config must match the target, or the board
    would come up as a different wheel."""
    _, _, sdkconfig, _ = target_paths(target)
    pos = TARGETS[target][1].upper()
    try:
        text = open(sdkconfig).read()
    except OSError:
        return
    if "CONFIG_LBR_CORNER_%s=y" % pos not in text:
        die("%s is not set to position %s. Run: lbr_deploy.py menuconfig %s, choose %s under"
            " 'LBR corner node', and build again." % (sdkconfig, pos, target, pos))


def build(target):
    print("\n=== build %s ===" % target)
    if run(idf_cmd(target, "build")) != 0:
        die("build of %s failed (see above)." % target)
    if TARGETS[target][1]:
        check_corner_config(target)


# --------------------------------------------------------------------------
# Settings checks: values that must match the car, each other, and the
# board's exported pins (sdkconfig.hardware)


def read_config(path):
    """CONFIG_ name (no prefix) -> value (True/False, int, or str) of an
    sdkconfig-style file, or of a build's config/sdkconfig.json."""
    if path.endswith(".json"):
        with open(path) as f:
            return json.load(f)
    values = {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = re.match(r"^CONFIG_([A-Za-z0-9_]+)=(.*)$", line.rstrip("\n"))
            if m:
                values[m.group(1)] = config_value(m.group(2))
                continue
            m = re.match(r"^# CONFIG_([A-Za-z0-9_]+) is not set$", line.rstrip("\n"))
            if m:
                values[m.group(1)] = False
    return values


def config_value(raw):
    if raw == "y":
        return True
    if raw == "n":
        return False
    if len(raw) >= 2 and raw[0] == raw[-1] == '"':
        return re.sub(r"\\(.)", r"\1", raw[1:-1])
    try:
        return int(raw, 0)
    except ValueError:
        return raw


def shown(name, value):
    if "PASSWORD" in name:
        return "(set)" if value else "(empty)"
    if value is True:
        return "y"
    if value is False or value is None:
        return "not set"
    return json.dumps(value) if isinstance(value, str) else str(value)


def kconfig_default(symbol, path=LBR_HW_KCONFIG):
    """A symbol's plain default in a Kconfig file (the value the repo ships)."""
    with open(path) as f:
        text = f.read()
    m = re.search(r"^\s*config\s+%s\s*\n(?:(?!\s*config\s).*\n)*?\s*default\s+(\S+)" % symbol,
                  text, re.M)
    if not m:
        die("%s: no default for %s" % (path, symbol))
    return config_value(m.group(1))


def effective_config(target, built):
    """What the target's build uses: the image's own record when `built`
    (build/config/sdkconfig.json), else the sdkconfig file; None if neither."""
    _, build_dir, _, _ = target_paths(target)
    paths = [os.path.join(build_dir, "config", "sdkconfig.json")] if built else []
    for path in paths + [sdkconfig_path(target)]:
        if os.path.exists(path):
            return path, read_config(path)
    return None, None


def rel(path):
    return os.path.relpath(path, ROOT)


def hardware_mismatches(target, values, pre_build=False):
    """[(name, wanted, have)] for each sdkconfig.hardware value the build lacks.
    Before a build, a setting the sdkconfig does not have yet is fine: the
    build takes it from the defaults files, sdkconfig.hardware included."""
    hw = hardware_file(target)
    if hw is None or values is None:
        return []
    out = []
    for name, want in read_config(hw).items():
        have = values.get(name)
        if have is None and (want is False or pre_build):
            continue  # an unset bool the build does not offer, or a new setting
        if have != want:
            out.append((name, want, have))
    return out


def config_problems(targets, built, pre_build=False):
    """(errors, warnings) for the targets about to be built or deployed. A
    problem in another target's local config is only a warning."""
    errors, warnings = [], []
    rate = kconfig_default("LBR_CAN_BITRATE")
    configs = {t: effective_config(t, built and t in targets) for t in TARGETS}
    for t, (path, values) in configs.items():
        if values is None:
            continue
        mine = t in targets
        have = values.get("LBR_CAN_BITRATE")
        if t in CAN_BOARDS and have is not None and have != rate:
            (errors if mine else warnings).append(
                "%s: CONFIG_LBR_CAN_BITRATE=%s in %s, but the car's bus runs at %s (the default in"
                " %s). A local sdkconfig wins over sdkconfig.defaults, so an old value stays until"
                " it is changed. Fix: lbr_deploy.py menuconfig %s (LBR CAN bus > CAN bit rate), or"
                " delete %s and build again (note any pins set in it first)."
                % (t, have, rel(path), rate, rel(LBR_HW_KCONFIG), t, rel(sdkconfig_path(t)),))
        bad = hardware_mismatches(t, values, pre_build) if mine else []
        if bad:
            errors.append(
                "%s: %s sets values its config does not have (%s):\n%s\n  The sdkconfig wins over"
                " every defaults file. Fix: rerun with --sync-hardware (writes these values into"
                " %s), or delete %s and build again."
                % (t, rel(hardware_file(t)), rel(path),
                   "\n".join("    CONFIG_%s: wanted %s, has %s" % (n, shown(n, w), shown(n, h))
                             for n, w, h in bad),
                   rel(sdkconfig_path(t)), rel(sdkconfig_path(t))))
    for what, group, names in MUST_AGREE:
        have = [t for t in group if configs[t][1] is not None]
        for i, a in enumerate(have):
            for b in have[i + 1:]:
                if a not in targets and b not in targets:
                    continue
                va, vb = configs[a][1], configs[b][1]
                diff = [n for n in names if n in va and n in vb and va[n] != vb[n]]
                if not diff:
                    continue
                text = ("%s and %s disagree on %s: %s. Set the same values in both (lbr_deploy.py"
                        " menuconfig %s / %s)." % (a, b, what, ", ".join(
                            "CONFIG_%s %s vs %s" % (n, shown(n, va[n]), shown(n, vb[n]))
                            for n in diff), a, b))
                both = a in targets and b in targets
                if not both:
                    text += " (only one of them is in this run)"
                (errors if both else warnings).append(text)
    return errors, warnings


def check_configs(targets, args, built=False, pre_build=False):
    errors, warnings = config_problems(targets, built, pre_build)
    for w in warnings:
        print("\nWARNING: " + w)
    if errors and getattr(args, "allow_mismatch", False):
        for e in errors:
            print("\nWARNING (--allow-mismatch): " + e)
        return
    if errors:
        die("\n\n".join(errors) + "\n\nStopped before flashing or sending anything. To go ahead"
            " anyway (bench tests only), rerun with --allow-mismatch.")


def sync_hardware(target):
    """Write sdkconfig.hardware's values into the target's sdkconfig, so the
    next build uses them (values the sdkconfig lacks come in as defaults)."""
    path = sdkconfig_path(target)
    if hardware_file(target) is None or not os.path.exists(path):
        return
    want = read_config(hardware_file(target))
    # A choice: selecting one option unselects the others.
    try:
        sys.path.insert(0, os.path.join(HERE, "bench"))
        import settings  # noqa: E402
        for e in settings.parse_kconfig(settings.kconfig_files(ROOT)):
            opts = [o["name"] for o in e.get("options", [])]
            for o in opts:
                if want.get(o) is True:
                    for other in opts:
                        want.setdefault(other, other == o)
    except (ImportError, OSError):
        pass
    with open(path) as f:
        lines = f.read().splitlines()
    changed = []
    for i, line in enumerate(lines):
        m = (re.match(r"^CONFIG_([A-Za-z0-9_]+)=(.*)$", line) or
             re.match(r"^# CONFIG_([A-Za-z0-9_]+) is not set$", line))
        if not m or m.group(1) not in want:
            continue
        name, v = m.group(1), want[m.group(1)]
        if v is True:
            new = "CONFIG_%s=y" % name
        elif v is False:
            new = "# CONFIG_%s is not set" % name
        elif isinstance(v, str):
            new = 'CONFIG_%s="%s"' % (name, v.replace("\\", "\\\\").replace('"', '\\"'))
        else:
            new = "CONFIG_%s=%s" % (name, v)
        if new != line:
            lines[i] = new
            changed.append(name)
    if changed:
        with open(path + ".tmp", "w") as f:
            f.write("\n".join(lines) + "\n")
        os.replace(path + ".tmp", path)
        print("%s: wrote %s from %s" % (rel(path), ", ".join(changed), HARDWARE))


def build_checked(targets, args):
    """Check the settings, build each target, and check what the builds use."""
    for t in targets:
        if getattr(args, "sync_hardware", False):
            sync_hardware(t)
    check_configs(targets, args, pre_build=True)  # refuse before a long build
    for t in targets:
        build(t)
    check_configs(targets, args)


# --------------------------------------------------------------------------
# Images


class Image:
    """An app image as built (.bin): what it is, and the hash the node reports."""

    def __init__(self, target):
        _, build_dir, _, _ = target_paths(target)
        app = TARGETS[target][0]
        self.target = target
        self.path = os.path.join(build_dir, "lbr_%s.bin" % app)
        if not os.path.exists(self.path):
            die("no build of %s (%s). Run: lbr_deploy.py build %s" % (target, self.path, target))
        if TARGETS[target][1]:
            check_corner_config(target)
        self.data = open(self.path, "rb").read()
        d = self.data
        if len(d) < 200 or d[0] != 0xE9:
            die("%s is not an ESP app image" % self.path)
        magic, = struct.unpack_from("<I", d, 32)
        if magic != 0xABCD5432:
            die("%s has no app description" % self.path)
        text = lambda off, n: d[off:off + n].split(b"\0")[0].decode("ascii", "replace")
        self.version = text(48, 32)
        self.project = text(80, 32)
        self.built = text(112, 16) + " " + text(128, 16)
        if self.project != "lbr_" + app:
            die("%s is project %s, expected lbr_%s" % (self.path, self.project, app))
        if not d[23] or hashlib.sha256(d[:-32]).digest() != d[-32:]:
            die("%s has no valid appended SHA-256 (rebuild it)" % self.path)
        self.hash = d[-32:-28].hex()
        self.crc = zlib.crc32(d) & 0xFFFFFFFF
        self.mtime = time.strftime("%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(self.path)))


# --------------------------------------------------------------------------
# The Central over USB


def load_decoder():
    spec = importlib.util.spec_from_file_location("lbr_decode", os.path.join(HERE, "lbr_decode.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Central:
    """The Central's USB link: send command lines, read TEXT replies out of
    the COBS-framed packet stream."""

    def __init__(self, port, baud):
        try:
            import serial  # pyserial
        except ImportError:
            die("this command needs pyserial: pip install pyserial")
        self.dec = load_decoder()
        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
        except serial.SerialException as e:
            die("cannot open %s: %s" % (port, e))
        self.buf = b""

    def texts(self, deadline):
        while time.monotonic() < deadline:
            self.buf += self.ser.read(4096)
            *frames, self.buf = self.buf.split(b"\0")
            for frame in frames:
                if not frame:
                    continue
                try:
                    _, records = self.dec.parse_packet(self.dec.cobs_decode(frame))
                except ValueError:
                    continue
                for rtype, p in records:
                    if rtype == self.dec.REC_TEXT:
                        yield p.decode("latin-1")

    def upd(self, line, timeout=25.0):
        """One UPD step; returns the reply fields, or None if the Central said nothing."""
        self.ser.reset_input_buffer()
        self.buf = b""
        self.ser.write(("UPD " + line + "\n").encode("ascii"))
        who, op = line.split(" ")[:2]
        for text in self.texts(time.monotonic() + timeout):
            if text.startswith("UPD ERR"):
                die("the Central rejected '%s': %s" % (line[:60], text))
            if text.startswith("UPD %s %s " % (who, op)):
                return parse_reply(text)
        return None


def parse_reply(text):
    words = text.split()
    r = {"text": text, "result": words[3] if len(words) > 3 else "?"}
    for w in words[4:]:
        if "=" in w:
            k, v = w.split("=", 1)
            r[k] = v
        elif r["result"] == "ERR" and "why" not in r:
            r["why"] = w  # "UPD stress INFO ERR can_tx"
    return r


def explain(r):
    """A reply the operator can act on."""
    if r.get("why") == "can_tx":
        return ("the Central cannot send on CAN: CAN is not running on it (CAN pins unset, no"
                " transceiver, or bus-off). Check its Health / STAT first.")
    return r["text"]


# --------------------------------------------------------------------------
# Steps


def info(central, target):
    r = central.upd("%s INFO" % target, timeout=5)
    if r is None:
        die("the Central does not answer. Is it powered, flashed with this firmware, and is"
            " --port right?")
    return r


def stage(central, img):
    """Send one image and have the node check it. Returns None on success,
    otherwise the reason."""
    size = len(img.data)
    r = central.upd("%s BEGIN %d" % (img.target, size))
    if r is None or r["result"] != "OK":
        return "BEGIN: %s" % (explain(r) if r else "no reply")
    k, retries, t0, last = 0, 0, time.monotonic(), -1
    while k * FRAME_BYTES < size:
        off = k * FRAME_BYTES
        chunk = img.data[off:off + CHUNK]
        r = central.upd("%s DATA %d %s" % (img.target, k, base64.b64encode(chunk).decode()),
                        timeout=8)
        if r is None or r["result"] == "TIMEOUT":
            retries += 1
            r = central.upd("%s QUERY" % img.target, timeout=8)
            if r is None or r["result"] == "TIMEOUT":
                if retries > 10:
                    return "node stopped answering at byte %d" % off
                continue
        if r.get("state") != "RECEIVING":
            return "node left the transfer at byte %d: %s" % (off, r["text"])
        nk = int(r["next"])
        if nk != k + (len(chunk) + FRAME_BYTES - 1) // FRAME_BYTES:
            retries += 1  # frames were missed: resume where the node is
            if retries > 50:
                return "too many resends at byte %d" % off
        k = nk
        pct = min(100, k * FRAME_BYTES * 100 // size)
        if pct != last:
            rate = k * FRAME_BYTES / max(time.monotonic() - t0, 0.001) / 1024
            print("\r  %-12s %3d %%  %6.1f KB/s  resends %d " % (img.target, pct, rate, retries),
                  end="", flush=True)
            last = pct
    print()
    r = central.upd("%s END %08x" % (img.target, img.crc), timeout=30)
    if r is None or r["result"] != "OK" or r.get("state") != "STAGED":
        return "END: %s" % (r["text"] if r else "no reply")
    return None


def confirm_prompt(text):
    print(text)
    if input("Type yes to continue: ").strip().lower() != "yes":
        sys.exit("Stopped. Nothing was changed.")


# --------------------------------------------------------------------------
# Commands


def cmd_list(_args):
    print("%-13s %-23s %-10s %s" % ("target", "board", "update by", "app directory"))
    for t, (app, pos, chip, how) in TARGETS.items():
        where = "car/nodes/%s" % app + (" (position %s)" % pos.upper() if pos else "")
        print("%-13s %-23s %-10s %s" % (t, chip, how.upper(), where))


def cmd_build(args):
    build_checked(args.targets or CAR_TARGETS, args)
    print("\nBuilt: " + ", ".join(args.targets or CAR_TARGETS))


def cmd_menuconfig(args):
    sys.exit(run(idf_cmd(args.target, "menuconfig")))


def cmd_usb(args):
    t = args.target
    build_checked([t], args)
    print("\n=== flash %s over USB on %s ===" % (t, args.port))
    if run(idf_cmd(t, "-p", args.port, "flash")) != 0:
        die("flashing failed. Check the cable is in the %s board and the port. If the board does"
            " not enter download mode, hold BOOT (GPIO28 on the C5 boards, GPIO0 on S3 boards)"
            " while pressing RESET." % t)
    img = Image(t)
    if TARGETS[t][0] == "central":
        # Everything the Central writes on USB is a binary packet: idf.py monitor shows noise.
        watch = "python3 dev/tools/lbr_decode.py serial %s   (or the Health page of lbr_bench.py)" \
            % args.port
    elif TARGETS[t][0] == "pit":
        # The pit receiver forwards LoRa packets in the same framing, plus text statistics lines.
        watch = "python3 dev/tools/lbr_decode.py serial %s   (LoRa packets and receiver statistics)" \
            % args.port
    else:
        watch = "idf.py -C %s -B %s -p %s monitor" % (*target_paths(t)[:2], args.port)
    print("\nDONE: %s now runs %s (hash %s). Watch it boot with:\n  %s" % (t, img.version, img.hash,
                                                                          watch))


def cmd_coredump(args):
    t = args.target
    _, build_dir, _, _ = target_paths(t)
    elf = os.path.join(build_dir, "lbr_%s.elf" % TARGETS[t][0])
    if not os.path.exists(elf):
        die("no build of %s (%s). A core dump is read with the ELF of the exact image the board"
            " runs: check out that release and run: lbr_deploy.py build %s" % (t, elf, t))
    print("Reading the core dump of %s on %s (the board resets into download mode and back)."
          % (t, args.port))
    if run(idf_cmd(t, "-p", args.port, "coredump-info")) != 0:
        die("could not read a core dump. 'No core dump partition' or an empty dump means the"
            " board has not panicked since it was flashed; an old flash layout has no core dump"
            " partition (USB flash it once, docs/deploying.md section 4).")


def cmd_status(args):
    central = Central(args.port, args.baud)
    print("%-13s %-10s %-9s %-8s %s" % ("node", "running", "confirmed", "local", ""))
    for t in CAN_TARGETS:
        r = central.upd("%s INFO" % t, timeout=5)
        try:
            local = Image(t).hash
        except SystemExit:
            local = None
        if r is None:
            die("the Central does not answer on %s" % args.port)
        if r.get("why") == "can_tx":
            die(explain(r))  # the same for every node: say it once
        if r["result"] == "TIMEOUT":
            print("%-13s %-10s" % (t, "(no answer: not on the bus?)"))
            continue
        if r["result"] == "ERR_NO_SLOT":
            print("%-13s %-10s" % (t, "(old layout: flash once over USB)"))
            continue
        if r["result"] != "OK" or "hash" not in r:
            print("%-13s (%s)" % (t, r["text"]))
            continue
        same = "" if local is None else ("same as local build" if local == r["hash"]
                                         else "DIFFERS from local build %s" % local)
        print("%-13s %-10s %-9s %-8s %s" % (t, r["hash"], "no" if r["pending"] == "1" else "yes",
                                           local or "-", same))


def cmd_can(args):
    targets = args.targets or CAN_TARGETS
    for t in targets:
        if t not in CAN_TARGETS:
            die("%s is not updated over CAN; use: lbr_deploy.py usb %s --port ..." % (t, t))
    images = {t: Image(t) for t in targets}
    check_configs(targets, args, built=True)

    print("Images to deploy over CAN:")
    for t, img in images.items():
        print("  %-12s %-20s %7d bytes  hash %s  built %s" % (t, img.version, len(img.data),
                                                              img.hash, img.mtime))
    dirty = [t for t, img in images.items() if img.version.endswith("-dirty")]
    if dirty:
        print("\nWARNING: built from uncommitted changes (%s). Fine for bench tests; for the race,"
              " commit first so the version on the car can be traced." % ", ".join(dirty))
    if not args.yes:
        confirm_prompt("\nThe car must be PARKED, on a charger or a full battery, with the laptop"
                       " on the Central's USB port.\nDo not switch the car off until this"
                       " finishes.")

    central = Central(args.port, args.baud)
    print("\n[1/4] Checking every node")
    central.upd("ALL ABORT", timeout=5)  # clear anything left staged by an earlier attempt
    todo, problems = [], []
    for t in targets:
        r = info(central, t)
        if r.get("why") == "can_tx":
            die(explain(r) + " Nothing was changed.")
        if r["result"] == "TIMEOUT":
            problems.append("%s does not answer (not on the bus, no power, or CAN fault)" % t)
        elif r["result"] == "ERR_NO_SLOT":
            problems.append("%s has the old flash layout: flash it once over USB" % t)
        elif r["result"] != "OK":
            problems.append("%s: %s" % (t, r["text"]))
        elif r["hash"] == images[t].hash and not args.force:
            print("  %-12s already runs this build (%s): skipped" % (t, r["hash"]))
        else:
            print("  %-12s runs %s -> will get %s" % (t, r["hash"], images[t].hash))
            todo.append((t, r["hash"]))
    if problems:
        print("\n".join("  PROBLEM: " + p for p in problems))
        if not args.skip_missing:
            die("not every node is ready. Nothing was changed. Fix the problems above, or rerun"
                " with --skip-missing to update only the nodes that answered.")
    if not todo:
        print("\nNothing to do: every node already runs these builds.")
        return

    print("\n[2/4] Sending images (nodes keep running their current firmware)")
    for t, _ in todo:
        why = stage(central, images[t])
        if why:
            central.upd("ALL ABORT", timeout=5)
            die("%s: %s\nNothing was changed: every node still runs its old firmware. Run the"
                " same command again; see docs/deploying.md, \"6. If something goes wrong\"."
                % (t, why))
        print("  %-12s staged and checked" % t)

    print("\n[3/4] Switching %d node(s) to the new firmware together" % len(todo))
    central.upd("ALL ACTIVATE", timeout=5)

    print("\n[4/4] Waiting for each node to boot, sync, and confirm (up to %d s)" % CONFIRM_WAIT_S)
    deadline = time.monotonic() + CONFIRM_WAIT_S
    results = {}
    time.sleep(5)  # ACTIVATE reboots each node within a second; after this, an old hash is final
    while time.monotonic() < deadline and len(results) < len(todo):
        for t, old in todo:
            if t in results:
                continue
            r = central.upd("%s INFO" % t, timeout=3)
            if r is None or r["result"] != "OK":
                continue  # still booting
            if r["hash"] == images[t].hash and r["pending"] == "0":
                results[t] = "OK"
                print("  %-12s OK, running %s and confirmed" % (t, r["hash"]))
            elif r["hash"] == old and r["pending"] == "0":
                results[t] = "ROLLED BACK"
                print("  %-12s ROLLED BACK to %s" % (t, old))
        time.sleep(2)

    print("\nResult:")
    ok = True
    for t, old in todo:
        res = results.get(t, "NO ANSWER")
        ok = ok and res == "OK"
        print("  %-12s %s" % (t, res))
    if not ok:
        die("not every node took the update. ROLLED BACK = the new firmware did not sync to the"
            " Central within 60 s, so the node went back to its old firmware. See"
            " docs/deploying.md, \"6. If something goes wrong\".")
    print("\nDEPLOY COMPLETE: every node runs the new firmware.")
    print("\n" + mark(), end="")


def main():
    ap = argparse.ArgumentParser(description=__doc__, epilog=mark(),
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    mismatch = dict(action="store_true",
                    help="warn instead of refusing when the settings checks fail (bench only)")
    sync = dict(action="store_true",
                help="write car/nodes/<app>/%s's values into the sdkconfig first" % HARDWARE)
    p = sub.add_parser("build")
    p.add_argument("targets", nargs="*", metavar="TARGET")
    p.add_argument("--sync-hardware", **sync)
    p.add_argument("--allow-mismatch", **mismatch)
    p = sub.add_parser("menuconfig")
    p.add_argument("target", choices=list(TARGETS))
    p = sub.add_parser("usb")
    p.add_argument("target", choices=list(TARGETS))
    p.add_argument("--port", required=True)
    p.add_argument("--sync-hardware", **sync)
    p.add_argument("--allow-mismatch", **mismatch)
    p = sub.add_parser("coredump")
    p.add_argument("target", choices=list(TARGETS))
    p.add_argument("--port", required=True)
    for name in ("status", "can"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True)
        p.add_argument("--baud", type=int, default=921600,
                       help="UART0 boards (central_s3); the car Central's native USB ignores it")
        if name == "can":
            p.add_argument("targets", nargs="*", metavar="TARGET")
            p.add_argument("--force", action="store_true", help="send even if already up to date")
            p.add_argument("--yes", action="store_true", help="skip the parked-car prompt")
            p.add_argument("--skip-missing", action="store_true",
                           help="update the nodes that answer; leave the others")
            p.add_argument("--allow-mismatch", **mismatch)
    args = ap.parse_args()
    for t in getattr(args, "targets", None) or []:
        if t not in TARGETS:
            ap.error("unknown target %s (see: lbr_deploy.py list)" % t)
    {"list": cmd_list, "build": cmd_build, "menuconfig": cmd_menuconfig, "usb": cmd_usb,
     "coredump": cmd_coredump, "status": cmd_status, "can": cmd_can}[args.cmd](args)


if __name__ == "__main__":
    main()
