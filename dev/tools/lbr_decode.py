#!/usr/bin/env python3
"""Reference decoder for LBR logs, CAN captures, and live link streams.

This is an independent implementation of the formats in docs/protocol.md,
written from the spec rather than from the firmware source. It serves as
  - a bench tool: read a session log, decode a captured USB/WiFi stream, or
    talk to the Central Controller over USB serial (needs pyserial);
  - a cross-check: --selftest decodes every golden fixture in dev/tests/fixtures
    and compares the result with the expected JSON the firmware produced.
    The dashboard app should pass the same fixtures with its own decoder.

The decoder is schema-driven: names, value types, units, events, reasons,
and every CAN data frame layout (the frame table) come from catalog.json,
never from tables in this file.

Usage:
  lbr_decode.py log FILE.lbr [--json] [--force]
  lbr_decode.py csv FILE.lbr [--out FILE.csv]
  lbr_decode.py stream FILE [--json] [--force]
  lbr_decode.py serial PORT [--baud N] [--cmd "STAT"|"LIST"|"DUMP name"] [--out FILE] [--force]
      (--baud only matters on a UART0 bridge, e.g. central_s3; the car Central's
      USB-C is the C5's native USB, which ignores it)
  lbr_decode.py --selftest [FIXTURES_DIR]

A log or stream whose SESSION record names a different catalog hash or
protocol version than --catalog is refused (its signal names would be wrong);
--force decodes it anyway, with a warning. Exit status: 0 ok, 1 refused or
not a log, 2 usage.
"""

import argparse
import csv
import io
import json
import os
import struct
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_FIXTURES = os.path.join(HERE, "..", "tests", "fixtures")

LOG_SYNC = b"\xa5\x5a"
LOG_HEADER = 6
LOG_TRAILER = 4
LOG_MAX_PAYLOAD = 2048
SESSION_FIXED = 32

PKT_HEADER = 16
PKT_CRC = 4
PKT_VERSION = 1

HEALTH_PAGES = 12
REC_FLAG_EXT = 0x01
ENC_SIZE = {"i16": 2, "u16": 2, "u8": 1, "i32": 4, "u32": 4}
# Raw value of reason 0 per encoding: 8 reserved values from here up.
ENC_UNAVAIL = {"i16": -32768, "u16": 0xFFF8, "u8": 0xF8, "i32": -2147483648, "u32": 0xFFFFFFF8}
ENC_FMT = {"i16": "<h", "u16": "<H", "u8": "<B", "i32": "<i", "u32": "<I"}

REC_NAMES = {1: "SESSION", 2: "SAMPLE", 3: "HEALTH", 4: "CAN_FRAME", 5: "LOSS", 6: "TEXT",
             7: "END", 0x20: "KEY", 0x21: "VALUE", 0x22: "TICK", 0x23: "KEEP"}
REC_SESSION, REC_KEY, REC_VALUE, REC_TICK, REC_KEEP = 1, 0x20, 0x21, 0x22, 0x23
TICK_KINDS = ["start", "logic", "heartbeat"]
KEEP_KINDS = ["restored", "reset"]
# Events after which a node's sample counters start a new timeline (gap tracking).
NEW_TIMELINE_EVENTS = ("BOOT", "TIME_SYNCED", "TIME_STEP")
# Car logic output status (lbr_status, lbrlib/components/lbr_core/include/lbr/value.h).
OUTPUT_STATUS = ["OK", "UNSPECIFIED", "NOT_FITTED", "NO_DATA", "SENSOR_FAULT", "OUT_OF_RANGE",
                 "NOT_CALIBRATED", "BUS_ERROR", "STALE", "NODE_LOST", "NODE_MISSING", "BAD_MATH"]
REC_SAMPLE, REC_HEALTH, REC_CAN_FRAME, REC_TEXT = 2, 3, 4, 6
REC_FILE_INFO, REC_FILE_CHUNK, REC_FILE_END = 0x10, 0x11, 0x12


def crc32(data, crc=0):
    return zlib.crc32(data, crc) & 0xFFFFFFFF


def f32(x):
    """Round a Python float to IEEE single precision."""
    return struct.unpack("<f", struct.pack("<f", x))[0]


def f32_bits(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


class Catalog:
    """Signal and frame metadata loaded from catalog.json (the shared schema)."""

    def __init__(self, path):
        with open(path) as f:
            self.raw = json.load(f)
        self.signals = {s["id"]: s for s in self.raw["signals"]}
        self.types = self.raw["value_types"]
        self.reasons = self.raw["unavailable_reasons"]
        self.events = {e["code"]: e["name"] for e in self.raw["events"]}
        self.event_ids = {s["id"] for s in self.raw["signals"] if s["name"] in ("EVENT", "FAULT")}
        self.by_name = {s["name"]: s["id"] for s in self.raw["signals"]}
        self.frames = {f["id"]: f for f in self.raw["frames"]}
        for f in self.raw["frames"]:
            for fd in f["fields"]:
                fd["scale32"] = f32(fd["scale"])
        self.ids = self.raw["can_ids"]
        self.nodes = {n["id"]: n["name"] for n in self.raw["nodes"]}

    def computed_hash(self):
        crc = 0
        for s in self.raw["signals"]:
            rec = struct.pack("<HBB", s["id"], self.types.index(s["type"]),
                              self.raw["units"].index(s["unit"]))
            crc = crc32(rec, crc)
            crc = crc32(s["name"].encode("ascii") + b"\0", crc)
        for f in self.raw["frames"]:
            cnt = 0xFF if f["counter_offset"] is None else f["counter_offset"]
            crc = crc32(struct.pack("<HBHBBB", f["id"], f["sender"], f["rate_hz"], f["dlc"], cnt,
                                    len(f["fields"])), crc)
            for fd in f["fields"]:
                crc = crc32(struct.pack("<HBBI", fd["signal"], fd["offset"],
                                        self.raw["encodings"].index(fd["enc"]),
                                        f32_bits(fd["scale"])), crc)
            crc = crc32(f["name"].encode("ascii") + b"\0", crc)
        return crc

    def sample_dict(self, signal, source, type_name, valid, synced, seq_inferred, seq, t_us, bits):
        info = self.signals.get(signal)
        d = {"signal": signal, "name": info["name"] if info else "?", "source": source,
             "type": type_name, "valid": valid, "synced": synced, "seq_inferred": seq_inferred,
             "seq": seq, "t_us": t_us, "value_bits": "%08x" % bits}
        if not valid:
            d["reason"] = self.reasons[bits] if bits < len(self.reasons) else "?"
        elif signal in self.event_ids:
            d["event"] = self.events.get(bits & 0xFFFF, "?")
            d["event_arg"] = bits >> 16
        return d

    def value(self, d):
        """Human-readable value of a decoded sample dict."""
        if not d["valid"]:
            return "n/a (%s)" % d["reason"]
        bits = int(d["value_bits"], 16)
        t = d["type"]
        if t == "f32":
            return "%.6g" % struct.unpack("<f", struct.pack("<I", bits))[0]
        if t == "i32":
            return str(struct.unpack("<i", struct.pack("<I", bits))[0])
        if t == "bool":
            return "true" if bits else "false"
        if "event" in d:
            return "%s(%d)" % (d["event"], d["event_arg"])
        return str(bits)


# --------------------------------------------------------------------------
# Records


def decode_sample(cat, b):  # 20-byte SAMPLE record
    signal, source, tf, seq, t_us, bits = struct.unpack_from("<HBBIQI", b)
    if tf & 0x80 or (tf & 0x0F) >= len(cat.types):
        raise ValueError("bad sample flags")
    if cat.types[tf & 0x0F] == "bool" and tf & 0x10:
        bits = 1 if bits else 0  # a valid bool is 0 or 1; any nonzero value is true
    return cat.sample_dict(signal, source, cat.types[tf & 0x0F], bool(tf & 0x10),
                           bool(tf & 0x20), bool(tf & 0x40), seq, t_us, bits)


HEALTH_FIELDS = [
    # (page, layout, names)
    (0, "<IBBH", ["uptime_ms", "reset_reason", "state", "flags"]),
    (1, "<IHH", ["fw_version", "protocol_version", "boot_count"]),
    (2, "<II", ["catalog_hash", "config_crc"]),
    (3, "<BBHI", ["can_tec", "can_rec", None, "can_bus_off_count"]),
    (4, "<II", ["can_tx_dropped", "can_rx_dropped"]),
    (5, "<II", ["overflow_count", "queue_high_water"]),
    (6, "<II", ["write_error_count", "transport_error_count"]),
    (7, "<II", ["sensor_status", "calibration_state"]),
    (8, "<II", ["last_sample_age_ms", "last_sd_write_age_ms"]),
    (9, "<HHHH", ["acquire_hz", "publish_hz", "log_hz", None]),
    (10, "<Ii", ["time_step_count", "last_sync_error_us"]),
    (11, "<II", ["rejected_count", "can_bus_errors"]),
]


def decode_health_page(page, b, out):
    _, layout, names = HEALTH_FIELDS[page]
    for name, v in zip(names, struct.unpack(layout, b)):
        if name is None:
            if v != 0:
                raise ValueError("reserved health field set")
        else:
            out[name] = v


def decode_health(b):
    h = {"node_id": b[0]}
    for page in range(HEALTH_PAGES):
        decode_health_page(page, b[1 + 8 * page:9 + 8 * page], h)
    return h


def unwrap24(t_lo, ref):
    d = (ref - t_lo) & 0xFFFFFF
    if d >= 0x800000:
        d -= 0x1000000
    return min(max(ref - d, 0), 0xFFFFFFFFFFFFFFFF)


def grid_index(counter, rx_us, period):
    """The grid index nearest the receive time whose low 16 bits are `counter`."""
    k_rx = rx_us // period
    d = (k_rx - counter) & 0xFFFF
    if d >= 0x8000:
        d -= 0x10000
    k = k_rx - d
    return counter if k < 0 else k


class BusDecoder:
    """Which nodes' clocks are on the shared time base, from the heartbeats
    and boot events seen so far (docs/can-ids.md)."""

    NOT_SYNCED = 0x01

    def __init__(self, cat):
        self.keys = {}  # car logic output id -> key info (KEY records)
        self.cat = cat
        self.hb = {}
        self.central = central_id(cat)

    def forget_sync(self, source, value):
        """A node that booted is not synced until its next heartbeat says
        so. Lost and found (an unplugged cable) changes nothing: the node
        kept its disciplined clock, so its backlog is on the shared base."""
        if self.cat.events.get(value & 0xFFFF) != "BOOT":
            return
        if is_can_node(self.cat, source):
            self.hb[source] = self.NOT_SYNCED

    def synced(self, node):
        if node == self.central:
            return True
        return node in self.hb and not (self.hb[node] & self.NOT_SYNCED)


def is_can_node(cat, node):
    return 1 <= node <= cat.ids["can_node_max"]


def decode_field(cat, fd, data):
    enc = fd["enc"]
    raw = struct.unpack_from(ENC_FMT[enc], data, fd["offset"])[0]
    info = cat.signals.get(fd["signal"])
    type_name = info["type"] if info else "raw"
    base = ENC_UNAVAIL[enc]
    if base <= raw < base + 8:
        return type_name, False, raw - base
    if type_name == "f32":
        return type_name, True, f32_bits(raw * fd["scale32"])
    if type_name == "bool":
        return type_name, True, 1 if raw else 0
    return type_name, True, raw & 0xFFFFFFFF


def decode_data_frame(cat, dec, f, t_us, data):
    period = 1000000 // f["rate_hz"]
    infer = f["counter_offset"] is None
    if infer:
        k = t_us // period
    else:
        k = grid_index(struct.unpack_from("<H", data, f["counter_offset"])[0], t_us, period)
    synced = dec.synced(f["sender"])
    out = []
    for fd in f["fields"]:
        type_name, valid, bits = decode_field(cat, fd, data)
        out.append(cat.sample_dict(fd["signal"], f["sender"], type_name, valid, synced, infer,
                                   k & 0xFFFFFFFF, k * period, bits))
    return out


def can_sender(cat, can_id):
    ids = cat.ids
    if can_id > 0x7FF:
        return 0
    if can_id in (ids["time_sync"], ids["time_follow_up"], ids["command"], ids["update_ctrl"],
                  ids["update_data"]):
        return central_id(cat)
    for base in (ids["event_base"], ids["heartbeat_base"], ids["update_status_base"]):
        if base < can_id <= base + ids["can_node_max"]:
            return can_id - base
    if can_id >= ids["health_base"] + 16:
        node, page = (can_id - ids["health_base"]) >> 4, can_id & 0xF
        return node if is_can_node(cat, node) and page < HEALTH_PAGES else 0
    f = cat.frames.get(can_id)
    return f["sender"] if f else 0


def central_id(cat):
    return next(i for i, n in cat.nodes.items() if n == "central")


def decode_can_frame(cat, dec, t_us, flags, can_id, dlc, data):
    ext = bool(flags & REC_FLAG_EXT)
    d = {"t_us": t_us, "flags": flags, "id": can_id,
         "sender": 0 if ext else can_sender(cat, can_id), "dlc": dlc, "data": data[:dlc].hex()}
    if ext or can_id > 0x7FF:
        return d  # not LBR traffic
    ids = cat.ids
    if is_can_node(cat, can_id - ids["heartbeat_base"]) and dlc == 2:
        dec.hb[can_id - ids["heartbeat_base"]] = data[1]
        d["heartbeat"] = {"state": data[0], "err_flags": data[1]}
    elif is_can_node(cat, can_id - ids["event_base"]) and dlc == 8:
        fl = data[4]
        sig = cat.by_name["FAULT" if fl & 1 else "EVENT"]
        t_lo = data[5] | data[6] << 8 | data[7] << 16
        value = struct.unpack_from("<I", data)[0]
        d["samples"] = [cat.sample_dict(sig, can_id - ids["event_base"], "status", True,
                                        bool(fl & 2), False, (fl >> 2) & 0x3F,
                                        unwrap24(t_lo, t_us), value)]
        dec.forget_sync(can_id - ids["event_base"], value)
    elif can_id in cat.frames and dlc == cat.frames[can_id]["dlc"]:
        d["samples"] = decode_data_frame(cat, dec, cat.frames[can_id], t_us, data)
    elif can_id == ids["time_sync"] and dlc == 8:
        d["time_sync"] = {"seq": data[4], "epoch": data[5] | data[6] << 8,
                          "ms": struct.unpack_from("<I", data)[0]}
    elif can_id == ids["time_follow_up"] and dlc == 8:
        d["time_follow_up"] = {"seq": data[0], "tx_us": struct.unpack_from("<Q", data)[0] >> 8}
    elif can_id == ids["command"] and dlc == 8:
        d["command"] = {"code": data[0], "args": data[1:8].hex()}
    elif can_id == ids["update_ctrl"] and dlc == 8:
        d["update_ctrl"] = {"op": data[0], "target": data[1], "args": data[2:8].hex()}
    elif can_id == ids["update_data"] and dlc == 8:
        d["update_data"] = {"k_lo": data[0]}
    elif is_can_node(cat, can_id - ids["update_status_base"]) and dlc == 8:
        u = {"op": data[0], "result": data[1], "state": data[2]}
        ops = cat.raw["update"]["ops"]
        if data[0] < len(ops) and ops[data[0]] == "INFO":
            u.update({"pending": data[3] != 0, "hash": struct.unpack_from(">I", data, 4)[0]})
        else:
            u.update({"next_k": data[3] | data[4] << 8 | data[5] << 16, "version": data[6]})
        d["update_status"] = u
    elif can_id >= ids["health_base"] + 16 and dlc == 8:
        node, page = (can_id - ids["health_base"]) >> 4, can_id & 0xF
        if is_can_node(cat, node) and page < HEALTH_PAGES:
            try:
                decode_health_page(page, data, {})
                d["health_page"] = page
            except ValueError:
                pass
    return d


def decode_can_record(cat, dec, b):
    t_us, can_id, flags, dlc = struct.unpack_from("<QIBB", b)
    if dlc > 8:
        raise ValueError("bad dlc")
    return decode_can_frame(cat, dec, t_us, flags, can_id, dlc, b[14:22])


# --------------------------------------------------------------------------
# Log files


class LogReader:
    """Record scanner with the spec's recovery rules: skip garbage to the next
    valid record; an incomplete record at the end is a truncated tail."""

    def __init__(self, data):
        self.data, self.pos = data, 0
        self.corrupt_regions = self.skipped_bytes = self.truncated_tail = 0

    def record_at(self, pos):
        d = self.data
        left = len(d) - pos
        if left < LOG_HEADER + LOG_TRAILER or d[pos:pos + 2] != LOG_SYNC or d[pos + 3] != 0:
            return None
        plen = d[pos + 4] | d[pos + 5] << 8
        n = LOG_HEADER + plen + LOG_TRAILER
        if plen > LOG_MAX_PAYLOAD or left < n:
            return None
        if struct.unpack_from("<I", d, pos + LOG_HEADER + plen)[0] != crc32(d[pos + 2:pos + LOG_HEADER + plen]):
            return None
        return d[pos + 2], d[pos + LOG_HEADER:pos + LOG_HEADER + plen], n

    def tail_candidate(self, pos):
        d = self.data
        left = len(d) - pos
        if d[pos] != LOG_SYNC[0] or (left >= 2 and d[pos + 1] != LOG_SYNC[1]):
            return False
        if left < LOG_HEADER:
            return True
        plen = d[pos + 4] | d[pos + 5] << 8
        return plen <= LOG_MAX_PAYLOAD and left < LOG_HEADER + plen + LOG_TRAILER

    def __iter__(self):
        while True:
            in_garbage = False
            while self.pos < len(self.data):
                rec = self.record_at(self.pos)
                if rec:
                    offset = self.pos
                    self.pos += rec[2]
                    yield offset, rec[0], rec[1]
                    break
                if self.tail_candidate(self.pos) and not any(
                        self.record_at(q) for q in range(self.pos + 1, len(self.data))):
                    self.truncated_tail = len(self.data) - self.pos
                    self.pos = len(self.data)
                    return
                if not in_garbage:
                    self.corrupt_regions += 1
                    in_garbage = True
                self.skipped_bytes += 1
                self.pos += 1
            else:
                return


def decode_log_record(cat, dec, offset, rtype, p):
    """One record's content. A record whose CRC is good but whose content is not
    (wrong length, a reserved bit set) comes back as type MALFORMED with its
    payload, instead of ending the whole decode."""
    try:
        return decode_log_record_content(cat, dec, offset, rtype, p)
    except (ValueError, struct.error, IndexError, KeyError) as e:
        return {"offset": offset, "type": "MALFORMED", "record_type": rtype,
                "error": str(e), "payload": p.hex()}


def decode_session(p):
    """SESSION payload. On a live stream it has no config text (docs/protocol.md)."""
    (fmt, proto, fw, chash, ccrc, node, reset, _, boots, start) = struct.unpack_from("<HHIIIBBHIQ", p)
    return {"format_version": fmt, "protocol_version": proto, "fw_version": fw,
            "catalog_hash": chash, "config_crc": ccrc, "node_id": node,
            "reset_reason": reset, "boot_count": boots, "start_time_us": start,
            "config_text": p[SESSION_FIXED:].decode("latin-1")}


def session_problems(cat, s):
    """Why a SESSION record does not match this catalog, or [] if it does."""
    out = []
    if s["protocol_version"] != cat.raw["protocol_version"]:
        out.append("protocol version %d, this decoder's catalog is for %d"
                   % (s["protocol_version"], cat.raw["protocol_version"]))
    if s["catalog_hash"] != cat.raw["catalog_hash"]:
        out.append("catalog hash %u != catalog.json %u" % (s["catalog_hash"], cat.raw["catalog_hash"]))
    return out


def decode_keep(p):
    t, kind, nlen = struct.unpack_from("<QBB", p)
    if kind >= len(KEEP_KINDS) or nlen == 0 or 10 + nlen > len(p):
        raise ValueError("bad KEEP record")
    return {"t_us": t, "keep": KEEP_KINDS[kind], "task": p[10:10 + nlen].decode("ascii"),
            "state": p[10 + nlen:].hex()}


def decode_log_record_content(cat, dec, offset, rtype, p):
    d = {"offset": offset, "type": REC_NAMES.get(rtype, "?")}
    if rtype == REC_SESSION:
        d.update(decode_session(p))
    elif rtype == REC_SAMPLE:
        d["sample"] = decode_sample(cat, p)
    elif rtype == REC_HEALTH:
        d["health"] = decode_health(p)
    elif rtype == REC_CAN_FRAME:
        d["frame"] = decode_can_record(cat, dec, p)
    elif rtype == 5:
        recs, nbytes, t = struct.unpack_from("<IIQ", p)
        d.update({"dropped_records": recs, "dropped_bytes": nbytes, "t_us": t})
    elif rtype == REC_TEXT:
        d["text"] = p.decode("latin-1")
    elif rtype == 7:
        t, n = struct.unpack_from("<QI", p)
        d.update({"t_us": t, "records_written": n})
    elif rtype in (REC_KEY, REC_VALUE):
        d.update(decode_output_record(cat, dec, rtype, p))
    elif rtype == REC_TICK:
        t, kind, can_up, timeout = struct.unpack_from("<QBBH", p)
        d.update({"t_us": t, "tick": TICK_KINDS[kind] if kind < len(TICK_KINDS) else "kind%d" % kind,
                  "can_up": can_up, "node_timeout_ms": timeout})
    elif rtype == REC_KEEP:
        d.update(decode_keep(p))
    return d


def decode_output_record(cat, dec, rtype, p):
    """Car logic outputs (docs/protocol.md "Car logic outputs"). KEY records name
    an output id; VALUE records carry one value. Keys are re-sent every second,
    so a reader joining late learns them."""
    if rtype == REC_KEY:
        kid, vtype, unit = struct.unpack_from("<HBB", p)
        units, types = cat.raw["units"], cat.raw["value_types"]
        # A unit code this catalog does not know is shown as its number (the
        # list is append-only; never guess).
        key = {"key_id": kid, "key": p[4:].decode("ascii", "replace"),
               "value_type": types[vtype] if vtype < len(types) else "type%d" % vtype,
               "unit": units[unit] if unit < len(units) else str(unit)}
        dec.keys[kid] = key
        return dict(key)
    t, kid, st, bits = struct.unpack_from("<QHBI", p)
    key = dec.keys.get(kid, {"key": "key%d" % kid, "value_type": "f32", "unit": ""})
    ok = st == 0
    value = None
    if ok:
        value = bool(bits) if key["value_type"] == "bool" else struct.unpack("<f", struct.pack("<I", bits))[0]
    return {"t_us": t, "key_id": kid, "key": key["key"], "unit": key["unit"],
            "value_type": key["value_type"], "ok": ok,
            "status": OUTPUT_STATUS[st] if st < len(OUTPUT_STATUS) else "status%d" % st,
            "value": value}


def decode_log(cat, data):
    r = LogReader(data)
    dec = BusDecoder(cat)
    records = [decode_log_record(cat, dec, off, t, p) for off, t, p in r]
    return {"records": records, "truncated_tail": r.truncated_tail,
            "corrupt_regions": r.corrupt_regions, "skipped_bytes": r.skipped_bytes}


class GapTracker:
    """Real per-stream sample losses, by the rules of docs/protocol.md
    ("Counting sample gaps"): a stream is (source node, signal); only samples
    on the shared time base with a real counter count (synced, not
    seq_inferred); a SESSION record of another boot restarts every stream, a node's BOOT,
    TIME_SYNCED, or TIME_STEP event restarts that node's streams, and an
    unsynced sample restarts its own. A jump of the grid index then is a loss
    (k - prev - 1 samples), a repeat or a step back is out of order."""

    def __init__(self, cat):
        self.cat = cat
        self.last = {}
        self.gaps = self.missing = self.out_of_order = 0
        self.per_stream = {}  # (source, signal) -> samples missing
        self.session = None   # (boot_count, start_time_us) of the last SESSION record

    def restart_all(self):
        self.last.clear()

    def restart_node(self, node):
        for key in [k for k in self.last if k[0] == node]:
            del self.last[key]

    def event(self, d):
        if d.get("event") in NEW_TIMELINE_EVENTS:
            self.restart_node(d["source"])

    def record(self, r):
        """A decoded log record (or packet record dict)."""
        if r.get("type") == "SESSION" or "session" in r:
            # A live stream repeats its SESSION record: only another boot restarts.
            sess = r.get("session", r)
            ident = (sess.get("boot_count"), sess.get("start_time_us"))
            if ident != self.session:
                self.session = ident
                self.restart_all()
        elif "sample" in r:
            self.sample(r["sample"])
        elif "frame" in r:
            for smp in r["frame"].get("samples", []):
                self.sample(smp)

    def sample(self, d):
        if "event" in d or d["signal"] in self.cat.event_ids:
            self.event(d)
            return
        key = (d["source"], d["signal"])
        if not d["synced"] or d["seq_inferred"]:
            self.last.pop(key, None)  # its seq is not on the shared grid
            return
        k, prev = d["seq"], self.last.get(key)
        if prev is None:
            self.last[key] = k
            return
        delta = (k - prev) & 0xFFFFFFFF
        if delta >= 0x80000000 or delta == 0:
            self.out_of_order += 1  # keep the newest as the baseline
            return
        self.last[key] = k
        if delta > 1:
            self.gaps += 1
            self.missing += delta - 1
            self.per_stream[key] = self.per_stream.get(key, 0) + delta - 1

    def summary(self, limit=8):
        lines = ["sample gaps: %d gap(s), %d sample(s) missing, %d out of order"
                 % (self.gaps, self.missing, self.out_of_order)]
        worst = sorted(self.per_stream.items(), key=lambda kv: -kv[1])[:limit]
        for (src, sig), n in worst:
            info = self.cat.signals.get(sig)
            lines.append("  %-14s %-22s %d missing" % (
                self.cat.nodes.get(src, "node%d" % src),
                info["name"] if info else "signal_0x%04x" % sig, n))
        return lines


# --------------------------------------------------------------------------
# Link streams


def cobs_decode(b):
    out, i = bytearray(), 0
    while i < len(b):
        code = b[i]
        i += 1
        if code == 0 or i + code - 1 > len(b):
            raise ValueError("bad COBS")
        out += b[i:i + code - 1]
        i += code - 1
        if code != 0xFF and i < len(b):
            out.append(0)
    return bytes(out)


def parse_packet(pkt):
    if len(pkt) < PKT_HEADER + PKT_CRC or pkt[0] != PKT_VERSION:
        raise ValueError("bad packet header")
    body = len(pkt) - PKT_CRC
    if struct.unpack_from("<I", pkt, body)[0] != crc32(pkt[:body]):
        raise ValueError("bad packet CRC")
    records, pos = [], PKT_HEADER
    while pos < body:
        if pos + 2 > body or pos + 2 + pkt[pos + 1] > body:
            raise ValueError("bad record framing")
        records.append((pkt[pos], pkt[pos + 2:pos + 2 + pkt[pos + 1]]))
        pos += 2 + pkt[pos + 1]
    if len(records) != pkt[3]:
        raise ValueError("record count mismatch")
    link, source = pkt[1], pkt[2]
    seq, t_us = struct.unpack_from("<IQ", pkt, 4)
    return {"link": link, "source": source, "seq": seq, "t_us": t_us}, records


def iter_frames(data):
    """Split a byte stream at 0x00 delimiters (empty frames are skipped)."""
    start = 0
    for i, c in enumerate(data):
        if c == 0:
            if i > start:
                yield data[start:i]
            start = i + 1


def text_frame(frame):
    """The text of a frame that is a plain text line rather than a packet (a
    pit receiver's statistics, boot messages at the link's baud), or None."""
    t = frame.rstrip(b"\r\n")
    if t and all(0x20 <= c < 0x7F or c == 0x09 for c in t):
        return t.decode("ascii")
    return None


def decode_packet_records(cat, dec, records):
    out = []
    for rtype, p in records:
        d = {"type": rtype, "len": len(p)}
        if rtype == REC_CAN_FRAME:
            d["frame"] = decode_can_record(cat, dec, p)
        elif rtype == REC_TEXT:
            d["text"] = p.decode("latin-1")
        elif rtype in (REC_KEY, REC_VALUE):
            d.update(decode_output_record(cat, dec, rtype, p))
        elif rtype == REC_SESSION and len(p) >= SESSION_FIXED:
            d["session"] = decode_session(p)
        out.append(d)
    return out


def stream_sessions(out):
    """SESSION records of a decoded stream, in order."""
    return [r["session"] for pkt in out["packets"] for r in pkt["records"] if "session" in r]


def decode_stream(cat, data):
    packets, bad = [], 0
    dec = BusDecoder(cat)
    for frame in iter_frames(data):
        try:
            hdr, records = parse_packet(cobs_decode(frame))
        except ValueError:
            bad += 1
            continue
        hdr["records"] = decode_packet_records(cat, dec, records)
        packets.append(hdr)
    return {"packets": packets, "bad_frames": bad}


# --------------------------------------------------------------------------
# CSV export (docs/protocol.md, "CSV export"). The .LBR log stays the
# authoritative record; the CSV is a lossless-for-data, tabular view of it.

CSV_VERSION = 1
CSV_COLUMNS = ["t_s", "kind", "node", "name", "value", "unit", "status", "synced", "seq"]
SESSION_FIELDS = ["format_version", "protocol_version", "fw_version", "catalog_hash",
                  "config_crc", "reset_reason", "boot_count", "start_time_us"]


class CatalogMismatch(Exception):
    pass


def csv_time(t_us):
    """Exact decimal seconds of a microsecond count (no float rounding)."""
    return "%d.%06d" % divmod(t_us, 1000000)


def csv_f32(bits):
    """Shortest decimal that reads back as the same IEEE single."""
    x = struct.unpack("<f", struct.pack("<I", bits))[0]
    if x != x or x in (float("inf"), float("-inf")):
        return repr(x)
    for prec in range(6, 10):
        text = "%.*g" % (prec, x)
        if f32_bits(float(text)) == bits:
            return text
    return "%.9g" % x


class CsvExporter:
    """Writes one row per sample, event, heartbeat/health field, loss, and
    text record, in log order. Nothing in the log is dropped silently: frames
    left out (time sync) are counted in the closing integrity rows."""

    def __init__(self, cat, out):
        self.cat = cat
        self.w = csv.writer(out, lineterminator="\n")
        self.dec = BusDecoder(cat)
        self.t_us = 0  # latest shared time seen, for records that carry none
        self.logger = ""
        self.catalog_checked = 0
        self.tick_records = 0
        self.gaps = GapTracker(cat)
        self.time_sync_frames = self.time_follow_up_frames = self.update_data_frames = 0
        self.upd = cat.raw["update"]
        self.commands = {c["code"]: c["name"] for c in cat.raw["commands"]}
        self.err_flags = cat.raw["heartbeat_err_flags"]
        self.w.writerow(CSV_COLUMNS)
        self.row(0, "format", "", "lbr_csv_version", CSV_VERSION)

    def node(self, n):
        return self.cat.nodes.get(n, "node%d" % n)

    def upd_name(self, table, code):
        names = self.upd[table]
        return names[code] if code < len(names) and names[code] else "%s%d" % (table[:-1], code)

    def row(self, t_us, kind, node, name, value="", unit="", status="", synced="", seq=""):
        self.w.writerow([csv_time(t_us), kind, node, name, value, unit, status, synced, seq])

    def sample(self, d):
        info = self.cat.signals.get(d["signal"])
        kind, unit, status, value = "sample", info["unit"] if info else "", "ok", ""
        name = d["name"] if info else "signal_0x%04x" % d["signal"]
        bits = int(d["value_bits"], 16)
        if not d["valid"]:
            status = d["reason"]
        elif "event" in d:
            kind, name, value, unit = d["name"].lower(), d["event"], d["event_arg"], ""
        elif d["type"] == "f32":
            value = csv_f32(bits)
        elif d["type"] == "i32":
            value = struct.unpack("<i", struct.pack("<I", bits))[0]
        else:
            value = bits  # u32, bool (0/1), status, raw
        self.row(d["t_us"], kind, self.node(d["source"]), name, value, unit, status,
                 int(d["synced"]), d["seq"])

    def can_frame(self, f):
        t = self.t_us = f["t_us"]
        node = self.node(f["sender"])
        if "samples" in f:
            for smp in f["samples"]:
                self.sample(smp)
        elif "heartbeat" in f:
            hb = f["heartbeat"]
            names = [k for k, bit in self.err_flags.items() if hb["err_flags"] & bit]
            self.row(t, "heartbeat", node, "state", hb["state"])
            self.row(t, "heartbeat", node, "err_flags", hb["err_flags"], "bitmask",
                     "|".join(names) or "ok")
        elif "health_page" in f:
            fields = {}
            decode_health_page(f["health_page"], bytes.fromhex(f["data"]), fields)
            for k, v in fields.items():
                self.row(t, "health", node, k, v)
        elif "time_sync" in f:
            self.time_sync_frames += 1
        elif "time_follow_up" in f:
            self.time_follow_up_frames += 1
        elif "command" in f:
            c = f["command"]
            self.row(t, "command", node, self.commands.get(c["code"], "code%d" % c["code"]), c["args"])
        elif "update_ctrl" in f:
            u = f["update_ctrl"]
            target = "ALL" if u["target"] == 0xFF else self.node(u["target"])
            self.row(t, "update", node, self.upd_name("ops", u["op"]), target)
        elif "update_data" in f:
            self.update_data_frames += 1
        elif "update_status" in f:
            u = f["update_status"]
            self.row(t, "update", node, self.upd_name("ops", u["op"]),
                     self.upd_name("results", u["result"]), "", self.upd_name("states", u["state"]))
        else:  # not LBR traffic, an unknown id, or a malformed frame: keep the raw bytes
            ident = ("0x%08X" if f["flags"] & REC_FLAG_EXT else "0x%03X") % f["id"]
            self.row(t, "can_raw", node, ident, f["data"])

    def record(self, offset, rtype, p):
        r = decode_log_record(self.cat, self.dec, offset, rtype, p)
        self.gaps.record(r)
        kind = r["type"]
        if kind == "SESSION":
            self.t_us = r["start_time_us"]
            self.logger = self.node(r["node_id"])
            if r["catalog_hash"] != self.cat.raw["catalog_hash"]:
                raise CatalogMismatch("log catalog hash %u != catalog.json %u: pass --catalog with the"
                                      " catalog of the firmware that wrote this log"
                                      % (r["catalog_hash"], self.cat.raw["catalog_hash"]))
            self.catalog_checked = 1
            for k in SESSION_FIELDS:
                self.row(self.t_us, "session", self.logger, k, r[k])
            for line in r["config_text"].splitlines():
                k, sep, v = line.partition("=")
                self.row(self.t_us, "config", self.logger, k if sep else "", v if sep else line)
        elif kind == "SAMPLE":
            self.sample(r["sample"])
            if r["sample"]["synced"]:
                self.t_us = r["sample"]["t_us"]
        elif kind == "HEALTH":
            h = dict(r["health"])
            node = self.node(h.pop("node_id"))
            for k, v in h.items():
                self.row(self.t_us, "health", node, k, v)
        elif kind == "CAN_FRAME":
            self.can_frame(r["frame"])
        elif kind == "LOSS":
            self.t_us = r["t_us"]
            self.row(self.t_us, "loss", self.logger, "dropped_records", r["dropped_records"])
            self.row(self.t_us, "loss", self.logger, "dropped_bytes", r["dropped_bytes"])
        elif kind == "TEXT":
            self.row(self.t_us, "text", self.logger, "text", r["text"])
        elif kind == "END":
            self.t_us = r["t_us"]
            self.row(self.t_us, "end", self.logger, "records_written", r["records_written"])
        elif kind == "KEY":
            pass  # names the output ids; the values carry the name
        elif kind == "TICK":
            self.tick_records += 1  # replay timing (lbr_replay): counted, not listed
        elif kind == "KEEP":
            self.t_us = r["t_us"]
            self.row(self.t_us, "logic", self.logger, r["keep"], r["task"])
        elif kind == "VALUE":
            self.t_us = r["t_us"]
            value = "" if not r["ok"] else (int(r["value"]) if r["value_type"] == "bool"
                                             else "%.9g" % r["value"])
            self.row(self.t_us, "output", self.logger, r["key"], value, r["unit"],
                     "ok" if r["ok"] else r["status"], 1)
        elif kind == "MALFORMED":
            self.row(self.t_us, "unknown_record", self.logger, "type%d" % rtype, p.hex(), "",
                     "malformed")
        else:
            self.row(self.t_us, "unknown_record", self.logger, "type%d" % rtype, p.hex())

    def finish(self, reader, records):
        for k, v in (("records", records), ("corrupt_regions", reader.corrupt_regions),
                     ("skipped_bytes", reader.skipped_bytes),
                     ("truncated_tail", reader.truncated_tail),
                     ("time_sync_frames", self.time_sync_frames),
                     ("time_follow_up_frames", self.time_follow_up_frames),
                     ("update_data_frames", self.update_data_frames),
                     ("catalog_checked", self.catalog_checked),
                     ("sample_gaps", self.gaps.gaps),
                     ("samples_missing", self.gaps.missing),
                     ("samples_out_of_order", self.gaps.out_of_order)):
            self.row(self.t_us, "integrity", self.logger, k, v)
        if self.tick_records:
            self.row(self.t_us, "integrity", self.logger, "tick_records", self.tick_records)


class NotALog(Exception):
    pass


def export_csv(cat, data, out):
    r = LogReader(data)
    x = CsvExporter(cat, out)
    n = 0
    for offset, rtype, p in r:
        x.record(offset, rtype, p)
        n += 1
    if n == 0:
        raise NotALog("no valid log record in %d bytes: not an LBR log" % len(data))
    x.finish(r, n)


# --------------------------------------------------------------------------
# Self test against the golden fixtures


def selftest(fixtures):
    cat = Catalog(os.path.join(fixtures, "catalog.json"))
    checks = []

    def read(name):
        with open(os.path.join(fixtures, name), "rb") as f:
            return f.read()

    def expect(name):
        with open(os.path.join(fixtures, name)) as f:
            return json.load(f)

    checks.append(("catalog hash", cat.computed_hash() == cat.raw["catalog_hash"]))

    data = read("samples.bin")
    got = {"record_size": 20, "samples": [decode_sample(cat, data[i:i + 20])
                                          for i in range(0, len(data), 20)]}
    checks.append(("samples", got == expect("samples.json")))

    got = {"record_size": 97, "health": decode_health(read("health.bin"))}
    checks.append(("health", got == expect("health.json")))

    data = read("can_capture.bin")
    dec = BusDecoder(cat)
    got = {"record_size": 22, "frames": [decode_can_record(cat, dec, data[i:i + 22])
                                         for i in range(0, len(data), 22)]}
    checks.append(("can capture", got == expect("can_capture.json")))

    checks.append(("session log", decode_log(cat, read("session.lbr")) == expect("session.json")))
    checks.append(("usb stream", decode_stream(cat, read("stream_usb.bin")) == expect("stream_usb.json")))

    # A pit LoRa receiver interleaves plain text lines, each ended by 0x00, with
    # the packet frames: every packet still decodes, each line is one rejected
    # frame, and serial mode can show the lines as text.
    stream = read("stream_usb.bin")
    lines = [b"I (812) pit: rx %d lost 0 crc_err 0 hdr_err 0 | rssi -92.5 dBm\n" % i for i in range(3)]
    frames = list(iter_frames(stream))
    mixed = lines[0] + b"\0" + b"".join(f + b"\0" + lines[(i + 1) % 3] + b"\0"
                                       for i, f in enumerate(frames))
    want = expect("stream_usb.json")
    got = decode_stream(cat, mixed)
    checks.append(("stream with text lines",
                   got["packets"] == want["packets"] and
                   got["bad_frames"] == want["bad_frames"] + len(frames) + 1 and
                   text_frame(lines[1]) == lines[1].decode("ascii").rstrip("\n") and
                   all(text_frame(f) is None for f in frames[1:])))

    out = io.StringIO()
    export_csv(cat, read("session.lbr"), out)
    checks.append(("csv export", out.getvalue() == read("session.csv").decode("utf-8")))

    # A live stream's SESSION record (no config text) is checked like a log's.
    sessions = stream_sessions(decode_stream(cat, read("stream_usb.bin")))
    checks.append(("stream session", len(sessions) == 1 and sessions[0]["config_text"] == "" and
                   session_problems(cat, sessions[0]) == []))

    # Another catalog or protocol is refused, never silently mislabelled.
    other = Catalog(os.path.join(fixtures, "catalog.json"))
    other.raw["catalog_hash"] ^= 1
    log = decode_log(other, read("session.lbr"))
    refused = False
    try:
        check_log(other, log, force=False)
    except Refused:
        refused = True
    checks.append(("log catalog mismatch refused", refused and
                   any("--force" in w for w in check_log(other, log, force=True))))
    try:
        export_csv(other, read("session.lbr"), io.StringIO())
        checks.append(("csv catalog mismatch refused", False))
    except CatalogMismatch:
        checks.append(("csv catalog mismatch refused", True))

    # Garbage is not a log: refused with a reason, not an empty success.
    garbage = bytes(range(256)) * 8
    try:
        export_csv(cat, garbage, io.StringIO())
        checks.append(("garbage refused", False))
    except NotALog:
        refused = False
        try:
            check_log(cat, decode_log(cat, garbage), force=True)
        except Refused:
            refused = True
        checks.append(("garbage refused", refused))

    # A unit code from a newer catalog shows as its number.
    unknown = decode_output_record(cat, BusDecoder(cat), REC_KEY,
                                   struct.pack("<HBB", 1, 1, 200) + b"New/Thing")
    checks.append(("unknown unit code", unknown["unit"] == "200"))

    # Sample gaps (docs/protocol.md "Counting sample gaps").
    def smp(src, k, synced=True, sig=0x0200, inferred=False):
        return {"signal": sig, "source": src, "synced": synced, "seq_inferred": inferred, "seq": k}

    def event(src, name):
        return {"signal": cat.by_name["EVENT"], "source": src, "event": name, "synced": True,
                "seq_inferred": False, "seq": 0}

    g = GapTracker(cat)
    for d in [smp(2, 5, synced=False), smp(2, 900, synced=False),  # local clock: not counted
              smp(2, 1000), smp(2, 1001), smp(2, 1004),            # 2 lost
              event(2, "TIME_SYNCED"), smp(2, 50), smp(2, 51),      # new epoch: a new baseline
              smp(2, 51),                                           # repeated
              smp(2, 60, inferred=True), smp(2, 52),                # no counter: not counted
              smp(3, 7), event(3, "BOOT"), smp(3, 2, synced=False), smp(3, 3), smp(3, 5),
              event(5, "NODE_FOUND"), smp(5, 10), smp(5, 11)]:
        g.sample(d)
    g.record({"type": "SESSION", "boot_count": 7, "start_time_us": 0})
    g.sample(smp(2, 10))  # a new session: a new baseline
    g.sample(smp(2, 11))
    g.record({"type": 1, "session": {"boot_count": 7, "start_time_us": 0}})  # repeated
    g.sample(smp(2, 14))  # same boot: still one stream, 2 lost
    checks.append(("sample gaps", (g.gaps, g.missing, g.out_of_order) == (3, 5, 1) and
                   g.per_stream == {(2, 0x0200): 4, (3, 0x0200): 1}))

    # Live link sequence: lost, duplicate, and restart (a Central reboot) apart.
    ls = LinkSeq()
    got = [ls.step(q) for q in (0xFFFFFFFE, 0xFFFFFFFF, 2, 2, 3, 0, 1)]
    checks.append(("link sequence", got == [("first", 0), ("ok", 0), ("lost", 2), ("duplicate", 1),
                                            ("ok", 0), ("restart", 0), ("ok", 0)]))

    for name, ok in checks:
        print("%s %s" % ("PASS" if ok else "FAIL", name))
    return 0 if all(ok for _, ok in checks) else 1


# --------------------------------------------------------------------------
# CLI


def print_sample(cat, d, prefix=""):
    print("%s%12d us  %-14s %-18s = %s%s" % (
        prefix, d["t_us"], cat.nodes.get(d["source"], "node %d" % d["source"]), d["name"],
        cat.value(d), "" if d["synced"] else "  [unsynced time]"))


class Refused(Exception):
    """The input cannot be decoded faithfully (not a log, another catalog)."""


def read_input(path):
    with open(path, "rb") as f:
        return f.read()


def check_log(cat, out, force):
    """Refuse a log that is not one, or whose catalog is not ours (unless
    --force: then say so loudly). Returns the warnings to print."""
    recs = out["records"]
    if not recs:
        raise Refused("no valid log record found: not an LBR log (or wholly corrupt)")
    warnings = []
    sessions = [r for r in recs if r["type"] == "SESSION"]
    if not sessions:
        warnings.append("no SESSION record (the start of the file is lost?): protocol version "
                        "and catalog not checked")
    for s in sessions:
        problems = session_problems(cat, s)
        if problems and not force:
            raise Refused("%s: pass --catalog with the catalog.json of the firmware that wrote "
                          "it (or --force to decode it anyway, mislabelled)" % "; ".join(problems))
        warnings += ["DECODED ANYWAY (--force): %s; names may be wrong" % p for p in problems]
    return warnings


def cmd_log(cat, path, as_json, force):
    out = decode_log(cat, read_input(path))
    warnings = check_log(cat, out, force)
    for w in warnings:
        print("!! %s" % w, file=sys.stderr)
    gaps = GapTracker(cat)
    for r in out["records"]:
        gaps.record(r)
    out["sample_gaps"] = {"gaps": gaps.gaps, "samples_missing": gaps.missing,
                          "out_of_order": gaps.out_of_order}
    if as_json:
        json.dump(out, sys.stdout, indent=1)
        return
    for r in out["records"]:
        if r["type"] == "SAMPLE":
            print_sample(cat, r["sample"])
        elif r["type"] == "CAN_FRAME" and "samples" in r["frame"]:
            for smp in r["frame"]["samples"]:
                print_sample(cat, smp, "can ")
        elif r["type"] == "TEXT":
            print("text  %s" % r["text"])
        elif r["type"] == "VALUE":
            print("%12d us  %-14s %-18s = %s" % (
                r["t_us"], "output", r["key"],
                ("%s %s" % (r["value"], r["unit"])).strip() if r["ok"] else
                "unavailable (%s)" % r["status"]))
        elif r["type"] == "KEEP":
            print("%12d us  logic %s %s" % (r["t_us"], r["task"], r["keep"]))
        elif r["type"] in ("KEY", "TICK"):
            pass
        elif r["type"] != "CAN_FRAME":
            print({k: v for k, v in r.items() if k != "offset"})
    print("-- %d records, %d corrupt regions (%d bytes skipped), truncated tail %d bytes" % (
        len(out["records"]), out["corrupt_regions"], out["skipped_bytes"], out["truncated_tail"]))
    for line in gaps.summary():
        print("-- " + line)


def cmd_stream(cat, path, as_json, force):
    data = read_input(path)
    out = decode_stream(cat, data)
    if data and not out["packets"]:
        raise Refused("no valid packet in %d bytes: not a USB/WiFi stream capture" % len(data))
    for s in stream_sessions(out):
        problems = session_problems(cat, s)
        if problems and not force:
            raise Refused("stream SESSION: %s: pass --catalog with the matching catalog.json "
                          "(or --force)" % "; ".join(problems))
        for p in problems:
            print("!! DECODED ANYWAY (--force): %s" % p, file=sys.stderr)
    if as_json:
        json.dump(out, sys.stdout, indent=1)
        return
    gaps = GapTracker(cat)
    for pkt in out["packets"]:
        for r in pkt["records"]:
            gaps.record(r)
    print("%d packets, %d bad frames, %d SESSION record(s)%s" % (
        len(out["packets"]), out["bad_frames"], len(stream_sessions(out)),
        "" if stream_sessions(out) else " (catalog not checked: firmware before 2026-11-30?)"))
    for line in gaps.summary():
        print("-- " + line)


def cmd_csv(cat, path, out_path):
    out_path = out_path or os.path.splitext(path)[0] + ".csv"
    data = read_input(path)
    try:
        with open(out_path, "w", encoding="utf-8", newline="") as out:
            export_csv(cat, data, out)
    except (CatalogMismatch, NotALog) as e:
        os.remove(out_path)
        raise Refused(str(e)) from None
    print("wrote %s" % out_path)


class LinkSeq:
    """Packet sequence of one live link (docs/protocol.md "Transport packets"):
    the next number is in order, a repeat is a duplicate, a small jump is
    packets lost, and a step back or a huge jump is the sender starting its
    count again (the Central rebooted, the link was reset)."""

    MAX_LOSS = 1 << 16  # more than this many at once is not a gap but a restart

    def __init__(self):
        self.last = None

    def step(self, seq):
        """('ok' | 'lost' | 'duplicate' | 'restart' | 'first', count)."""
        prev, self.last = self.last, seq
        if prev is None:
            return "first", 0
        delta = (seq - prev) & 0xFFFFFFFF
        if delta == 1:
            return "ok", 0
        if delta == 0:
            self.last = prev
            return "duplicate", 1
        if delta <= self.MAX_LOSS:
            return "lost", delta - 1
        return "restart", 0


def cmd_serial(cat, port, baud, cmd, out_path, force):
    try:
        import serial  # pyserial
    except ImportError:
        raise Refused("serial mode needs pyserial: pip install pyserial") from None
    try:
        link = serial.Serial(port, baud, timeout=0.2)
    except (serial.SerialException, OSError, ValueError) as e:
        raise Refused("cannot open serial port %s: %s" % (port, e)) from None
    out = open(out_path, "wb") if out_path else None
    buf, got_crc, got_bytes = bytearray(), 0, 0
    seq = LinkSeq()
    lost = duplicates = restarts = 0
    session, mislabel = None, False
    dec = BusDecoder(cat)
    try:
        if cmd:
            link.write((cmd + "\n").encode("ascii"))
        while True:
            buf += link.read(4096)
            *frames, rest = bytes(buf).split(b"\0")
            buf = bytearray(rest)
            for frame in frames:
                if not frame:
                    continue
                try:
                    hdr, records = parse_packet(cobs_decode(frame))
                except ValueError:
                    # A text line (a pit receiver's statistics) is shown; boot ROM
                    # text at another baud, panic output, or line noise is not.
                    text = text_frame(frame)
                    if text is not None:
                        print("| %s" % text)
                    continue
                prev_seq = seq.last
                what, n = seq.step(hdr["seq"])
                if what == "lost":
                    lost += n
                    print("!! %d packet(s) lost on the link (%d so far)" % (n, lost))
                elif what == "duplicate":
                    duplicates += 1
                    print("!! duplicate packet seq %d (%d so far), skipped" % (hdr["seq"], duplicates))
                    continue
                elif what == "restart":
                    restarts += 1
                    print("!! the sender restarted its packet count (seq %d after %d): the Central "
                          "rebooted or the link was reset; not counted as lost" % (hdr["seq"], prev_seq))
                    dec = BusDecoder(cat)  # a new boot: nothing known about the nodes yet
                for rtype, p in records:
                    if rtype == REC_SESSION and len(p) >= SESSION_FIXED:
                        s = decode_session(p)
                        if session is None or (s["boot_count"], s["start_time_us"]) != (
                                session["boot_count"], session["start_time_us"]):
                            problems = session_problems(cat, s)
                            mislabel = bool(problems) and not force
                            print("-- SESSION: Central boot %d, protocol %d, catalog %u%s" % (
                                s["boot_count"], s["protocol_version"], s["catalog_hash"],
                                (": " + "; ".join(problems)) if problems else " (matches)"))
                            if mislabel:
                                print("!! not decoding samples: pass --catalog with the matching "
                                      "catalog.json (or --force)")
                        session = s
                    elif rtype == REC_TEXT:
                        text = p.decode("latin-1")
                        print(text)
                        if out and text.startswith("ERR"):
                            out.close()
                            raise Refused("dump failed: %s (the file on disk is incomplete)" % text)
                    elif rtype == REC_CAN_FRAME and not mislabel:
                        d = decode_can_record(cat, dec, p)
                        for smp in d.get("samples", []):
                            print_sample(cat, smp)
                    elif rtype == REC_FILE_INFO:
                        print("%-14s %10d bytes" % (p[4:].decode("ascii"), struct.unpack_from("<I", p)[0]))
                    elif rtype == REC_FILE_CHUNK and out:
                        out.seek(struct.unpack_from("<I", p)[0])
                        out.write(p[4:])
                        got_crc = zlib.crc32(p[4:], got_crc)
                        got_bytes += len(p) - 4
                    elif rtype == REC_FILE_END:
                        end, crc = struct.unpack_from("<II", p)
                        if out:
                            out.close()
                            if crc != got_crc:
                                raise Refused("dump damaged: %d bytes received, crc %08x, the Central "
                                              "sent crc %08x (packets lost? dump again)"
                                              % (got_bytes, got_crc, crc))
                            print("dump complete: %d bytes, crc %08x verified" % (got_bytes, crc))
                            return
                        print("dump complete: up to offset %d, crc %08x" % (end, crc))
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError) as e:
        raise Refused("serial port %s: %s (unplugged, or the board reset?)" % (port, e)) from None
    finally:
        print("-- link: %d packet(s) lost, %d duplicate(s), %d restart(s)" % (lost, duplicates, restarts))
        try:
            link.close()
        except (serial.SerialException, OSError):
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--selftest", nargs="?", const=DEFAULT_FIXTURES, metavar="FIXTURES_DIR")
    ap.add_argument("--catalog", default=os.path.join(DEFAULT_FIXTURES, "catalog.json"))
    ap.add_argument("mode", nargs="?", choices=["log", "csv", "stream", "serial"])
    ap.add_argument("target", nargs="?")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--force", action="store_true",
                    help="decode a log or stream written with another catalog or protocol anyway")
    ap.add_argument("--baud", type=int, default=921600,
                    help="serial: UART0 boards (central_s3, CONFIG_LBR_USB_BAUD); the car "
                         "Central's native USB ignores it")
    ap.add_argument("--cmd")
    ap.add_argument("--out")
    args = ap.parse_args()

    try:
        if args.selftest:
            sys.exit(selftest(args.selftest))
        if not args.mode or not args.target:
            ap.error("need a mode and a target (or --selftest)")
        try:
            cat = Catalog(args.catalog)
        except (ValueError, KeyError) as e:
            raise Refused("catalog %s is not a catalog.json: %s" % (args.catalog, e)) from None
        if args.mode == "log":
            cmd_log(cat, args.target, args.json, args.force)
        elif args.mode == "csv":
            cmd_csv(cat, args.target, args.out)
        elif args.mode == "stream":
            cmd_stream(cat, args.target, args.json, args.force)
        else:
            cmd_serial(cat, args.target, args.baud, args.cmd, args.out, args.force)
    except Refused as e:
        sys.exit("lbr_decode: %s: %s" % (args.target or args.selftest, e))
    except OSError as e:  # a missing file or directory, no permission, a directory given
        sys.exit("lbr_decode: %s" % (e if e.filename else "%s: %s" % (args.target, e)))


if __name__ == "__main__":
    main()
