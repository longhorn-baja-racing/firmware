"""Text the bench tool reads from boards and tools: the Central's STAT reply,
USB serial adapters, and esptool's chip report. Standard library only."""

import re

# --------------------------------------------------------------------------
# STAT (lbrlib/components/lbr_core/central/status.c)

_CENTRAL = re.compile(r"^central (\S+) (sync|nosync)( sd)? up (\d+)s log=(\S+) can tec(\d+) "
                      r"boff(\d+)(?: bus ([\d.]+)%)?\s*$")
_NODE = re.compile(r"^(\S+) (\S+) (sync|nosync)( sd)? up (\d+)s sens ([0-9a-f]+) cal ([0-9a-f]+) "
                   r"fw (\S+)( SIM)?\s*$")
_LOST = re.compile(r"^(\S+) LOST (\d+)s\s*$")
_EARLY = re.compile(r"^(\S+) up \(no heartbeat yet\)\s*$")
_MISSING = re.compile(r"^(\S+) MISSING \(never heard\)\s*$")


def is_stat_start(line):
    return _CENTRAL.match(line) is not None


def parse_stat_line(line):
    """One STAT line as a dict, or None if it is not one."""
    m = _CENTRAL.match(line)
    if m:
        return {"node": "central", "state": m.group(1), "synced": m.group(2) == "sync",
                "sd": bool(m.group(3)), "uptime_s": int(m.group(4)),
                "log": None if m.group(5) == "none" else m.group(5), "tec": int(m.group(6)),
                "bus_off": int(m.group(7)),
                "bus_load": float(m.group(8)) if m.group(8) is not None else None}
    m = _NODE.match(line)
    if m:
        return {"node": m.group(1), "state": m.group(2), "synced": m.group(3) == "sync",
                "sd": bool(m.group(4)), "uptime_s": int(m.group(5)),
                "sensors": int(m.group(6), 16), "calibrated": int(m.group(7), 16),
                "fw": m.group(8), "sim": bool(m.group(9))}
    m = _LOST.match(line)
    if m:
        return {"node": m.group(1), "state": "LOST", "lost_s": int(m.group(2))}
    m = _EARLY.match(line)
    if m:
        return {"node": m.group(1), "state": "UP", "note": "no heartbeat yet"}
    m = _MISSING.match(line)
    if m:
        return {"node": m.group(1), "state": "MISSING", "note": "never heard"}
    return None


def parse_stat(text):
    """A whole STAT reply -> {"central": {...}, "nodes": [...]} or None."""
    out = None
    for line in text.splitlines():
        d = parse_stat_line(line)
        if d is None:
            continue
        if d["node"] == "central":
            out = {"central": d, "nodes": []}
        elif out is not None:
            out["nodes"].append(d)
    return out


# --------------------------------------------------------------------------
# USB serial adapters

USB_KINDS = {
    0x303A: "Espressif native USB (USB-Serial/JTAG)",
    0x1A86: "WCH USB-UART bridge (CH34x)",
    0x10C4: "Silicon Labs USB-UART bridge (CP210x)",
    0x0403: "FTDI USB-UART bridge",
}


def classify_port(vid, description=""):
    """What kind of USB serial adapter this is, and whether it is a USB-UART
    bridge. The central_s3 bench board's USB link is UART0 through its bridge;
    the car's Central (CONFIG_LBR_USB_LINK_USB_SERIAL_JTAG) and the native
    port of any dev board show up as Espressif USB-Serial/JTAG (0x303A)."""
    kind = USB_KINDS.get(vid)
    if kind is None:
        return {"kind": description or "USB serial device", "uart_bridge": None}
    return {"kind": kind, "uart_bridge": vid != 0x303A}


# --------------------------------------------------------------------------
# esptool flash-id

_CHIP_TARGET = {"ESP32-S3": "esp32s3", "ESP32-C5": "esp32c5", "ESP32": "esp32"}


def parse_esptool(text):
    """Chip, features, flash size, and MAC from `esptool flash-id` output
    (esptool v4 or v5 wording)."""
    d = {}
    for line in text.splitlines():
        line = line.strip()
        m = re.match(r"^(?:Chip type:|Chip is)\s+(ESP32[-A-Z0-9]*)(.*)$", line)
        if m and "chip" not in d:
            d["chip"] = m.group(1)
            d["chip_detail"] = (m.group(1) + m.group(2)).strip()
            d["idf_target"] = _CHIP_TARGET.get(m.group(1))
        m = re.match(r"^Features:\s+(.*)$", line)
        if m:
            d["features"] = m.group(1)
            p = re.search(r"PSRAM (\d+MB)", m.group(1))
            if p:
                d["psram"] = p.group(1)
        m = re.match(r"^Detected flash size:\s+(\S+)", line)
        if m:
            d["flash"] = m.group(1)
        m = re.match(r"^MAC:\s+([0-9a-fA-F:]{17})", line)
        if m and "mac" not in d:
            d["mac"] = m.group(1).lower()
    return d
