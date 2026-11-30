"""Our LBR settings for the bench tool: read them from the Kconfig files, show a
target's values from its sdkconfig, check them, and write changes back.

Standard library only (no ESP-IDF, no pyserial), so the tests run anywhere.
Only CONFIG_LBR_* symbols are handled; everything else stays in menuconfig.

Which settings a target has is decided by its sdkconfig, not guessed here: a
symbol appears there only when its component is in the build and its
"depends on" holds (for example 5 GHz WiFi only on a chip with 5 GHz).
"""

import glob
import os
import re

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PREFIX = "LBR_"


def kconfig_files(root=ROOT):
    return sorted(glob.glob(os.path.join(root, "lbrlib", "components", "*", "Kconfig")) +
                  glob.glob(os.path.join(root, "car", "nodes", "*", "main", "Kconfig*")))


# --------------------------------------------------------------------------
# Kconfig (the subset our files use: menu, config, choice, type + prompt,
# prompt, range, help; default/depends/select/if are left to kconfgen)

_TYPES = ("bool", "int", "string", "hex")
_STR = r'"((?:[^"\\]|\\.)*)"'


def _unquote(s):
    return re.sub(r"\\(.)", r"\1", s)


def parse_kconfig(paths):
    """Entries in file order: symbols and choices with their menu path."""
    entries = []
    for path in paths:
        menus, choice, cur, help_indent, help_lines = [], None, None, None, None
        rel = os.path.relpath(path, ROOT)

        def end_help():
            if cur is not None and help_lines is not None:
                cur["help"] = "\n".join(help_lines).strip("\n")

        with open(path, encoding="ascii") as f:
            text_lines = f.read().splitlines()
        for raw in text_lines:
            line = raw.expandtabs(8)
            indent = len(line) - len(line.lstrip())
            text = line.strip()
            if help_lines is not None:
                if not text:
                    help_lines.append("")
                    continue
                if help_indent is None:
                    help_indent = indent
                if indent >= help_indent:
                    help_lines.append(line[help_indent:].rstrip())
                    continue
                end_help()
                help_lines, help_indent = None, None
            if not text or text.startswith("#"):
                continue
            word, _, rest = text.partition(" ")
            rest = rest.strip()
            if word == "menu":
                m = re.match(_STR, rest)
                menus.append(_unquote(m.group(1)) if m else rest)
                cur = None
            elif word == "endmenu":
                if menus:
                    menus.pop()
                cur = None
            elif word == "choice":
                choice = {"kind": "choice", "name": rest, "prompt": "", "help": "", "options": [],
                          "menu": " / ".join(menus), "file": rel}
                entries.append(choice)
                cur = choice
            elif word == "endchoice":
                choice, cur = None, None
            elif word in ("config", "menuconfig"):
                cur = {"kind": "symbol", "name": rest, "type": None, "prompt": "", "help": "",
                       "range": None, "menu": " / ".join(menus), "file": rel}
                if choice is not None:
                    choice["options"].append(cur)
                else:
                    entries.append(cur)
            elif cur is not None and word in _TYPES:
                cur["type"] = word
                m = re.match(_STR, rest)
                if m:
                    cur["prompt"] = _unquote(m.group(1))
            elif cur is not None and word == "prompt":
                m = re.match(_STR, rest)
                if m:
                    cur["prompt"] = _unquote(m.group(1))
            elif cur is not None and word == "range":
                parts = rest.split()
                try:
                    cur["range"] = (int(parts[0], 0), int(parts[1], 0))
                except (ValueError, IndexError):
                    pass  # a range given by symbols: kconfgen enforces it
            elif cur is not None and word == "help":
                help_lines, help_indent = [], None
        end_help()
    return [e for e in entries if e["name"].startswith(PREFIX)]


# --------------------------------------------------------------------------
# sdkconfig


def read_sdkconfig(path):
    """CONFIG_ name (without the prefix) -> raw value text, or False if 'is not set'."""
    values = {}
    with open(path, encoding="utf-8", errors="replace") as f:
        text = f.read()
    for line in text.splitlines():
        m = re.match(r"^CONFIG_([A-Za-z0-9_]+)=(.*)$", line)
        if m:
            values[m.group(1)] = m.group(2)
            continue
        m = re.match(r"^# CONFIG_([A-Za-z0-9_]+) is not set$", line)
        if m:
            values[m.group(1)] = False
    return values


def parse_value(kind, raw):
    if kind == "bool":
        return raw == "y"
    if raw is False:
        return None
    if kind == "string":
        m = re.match("^" + _STR + "$", raw)
        return _unquote(m.group(1)) if m else raw
    if kind in ("int", "hex"):
        try:
            return int(raw, 0)
        except ValueError:
            return None
    return raw


def format_value(kind, value):
    if kind == "bool":
        return "y" if value else None
    if kind == "string":
        return '"%s"' % str(value).replace("\\", "\\\\").replace('"', '\\"')
    if kind == "hex":
        return hex(int(value))
    return str(int(value))


def write_sdkconfig(path, changes):
    """Rewrite the given symbols in place ({name: formatted value or None for
    'is not set'}). Every name must already be in the file."""
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    done = set()
    for i, line in enumerate(lines):
        m = (re.match(r"^CONFIG_([A-Za-z0-9_]+)=", line) or
             re.match(r"^# CONFIG_([A-Za-z0-9_]+) is not set$", line))
        if m and m.group(1) in changes:
            name, v = m.group(1), changes[m.group(1)]
            lines[i] = "CONFIG_%s=%s" % (name, v) if v is not None else "# CONFIG_%s is not set" % name
            done.add(name)
    missing = set(changes) - done
    if missing:
        raise KeyError("not in %s: %s" % (path, ", ".join(sorted(missing))))
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    os.replace(tmp, path)


# --------------------------------------------------------------------------
# A target's settings


def is_secret(name):
    return "PASSWORD" in name


def view(entries, values):
    """The settings this sdkconfig has, grouped by menu, with their values.
    Secrets carry only whether they are set and their length."""
    groups, order = {}, []
    for e in entries:
        if e["kind"] == "choice":
            opts = [o for o in e["options"] if o["name"] in values]
            if not opts:
                continue
            sel = next((o["name"] for o in opts if values[o["name"]] == "y"), opts[0]["name"])
            item = {"name": e["name"], "type": "choice", "prompt": e["prompt"], "help": e["help"],
                    "options": [{"name": o["name"], "prompt": o["prompt"]} for o in opts],
                    "value": sel}
        else:
            if not e["prompt"] or e["name"] not in values or e["type"] is None:
                continue  # no prompt: computed, not a setting; absent: not in this build
            v = parse_value(e["type"], values[e["name"]])
            item = {"name": e["name"], "type": e["type"], "prompt": e["prompt"], "help": e["help"],
                    "range": e["range"]}
            if is_secret(e["name"]):
                item.update({"secret": True, "is_set": bool(v), "length": len(v or "")})
            else:
                item["value"] = v
        if e["menu"] not in groups:
            groups[e["menu"]] = []
            order.append(e["menu"])
        groups[e["menu"]].append(item)
    return [{"menu": m, "items": groups[m]} for m in order]


def apply(entries, values, edits):
    """Turn {name: new value} from the form into sdkconfig changes. Choices
    take the option name. Returns (changes, merged values for checking)."""
    syms = {e["name"]: e for e in entries if e["kind"] == "symbol"}
    choices = {e["name"]: e for e in entries if e["kind"] == "choice"}
    changes, merged = {}, dict(values)
    for name, new in edits.items():
        if name in choices:
            opts = [o["name"] for o in choices[name]["options"] if o["name"] in values]
            if new not in opts:
                raise ValueError("%s: no option %s" % (name, new))
            for o in opts:
                changes[o] = "y" if o == new else None
                merged[o] = "y" if o == new else False
            continue
        e = syms.get(name)
        if e is None or name not in values or not e["prompt"]:
            raise ValueError("%s is not a setting of this target" % name)
        kind = e["type"]
        if kind == "bool":
            new = new in (True, "y", "true", 1)
        elif kind in ("int", "hex"):
            try:
                new = int(new, 0) if isinstance(new, str) else int(new)
            except (TypeError, ValueError):
                raise ValueError("%s: %r is not a number" % (name, new))
        else:
            new = str(new)
            if any(ord(c) < 0x20 or ord(c) > 0x7E for c in new):
                raise ValueError("%s: printable ASCII only" % name)
        changes[name] = format_value(kind, new)
        merged[name] = changes[name] if changes[name] is not None else False
    return changes, merged


# --------------------------------------------------------------------------
# Checks


# Per chip, from ESP-IDF v6.1 soc headers (soc_caps.h SOC_GPIO_VALID_*,
# uart_pins.h U0TXD/U0RXD, spi_pins.h MSPI_IOMUX_*, USB PHY pins) and
# docs/hardware.md. Strapping pins only where we are sure of them.
CHIPS = {
    "esp32": {
        "gpios": set(range(40)) - {20, 24, 28, 29, 30, 31},
        "input_only": set(range(34, 40)),
        "flash": set(range(6, 12)),
        "uart0": {1, 3},
        "usb": set(),
        "psram": {16, 17},  # WROVER modules only
        "strapping": {0, 2, 5, 12, 15},
        "spi_hosts": 3,
    },
    "esp32s3": {
        "gpios": set(range(49)) - {22, 23, 24, 25},
        "input_only": set(),
        "flash": set(range(26, 33)),
        "psram": set(range(33, 38)),  # octal PSRAM/flash modules (N16R8, N8R8, ...)
        "uart0": {43, 44},
        "usb": {19, 20},
        "strapping": {0, 3, 45, 46},
        "spi_hosts": 3,
    },
    # ESP32-C5-WROOM-1 (datasheet v1.5): the module brings out GPIO 0-14 and
    # 23-28 only. GPIO 16-22 go to the in-package flash and GPIO 15 is the
    # PSRAM chip select on the R8 modules (N8R8, N16R8). Strapping (section 3):
    # 26/27/28 select the boot mode, 25 and 3 (MTDI) the SDIO edge, 7 the JTAG
    # source (only with an eFuse set), and 2 is listed too.
    "esp32c5": {
        "gpios": set(range(29)),
        "input_only": set(),
        "flash": set(range(16, 23)),
        "psram": {15},
        "uart0": {11, 12},
        "usb": {13, 14},
        "usb_flashing": True,  # every C5 board is flashed through USB-Serial-JTAG
        "strapping": {2, 3, 7, 25, 26, 27, 28},
        "strap_notes": {
            28: "the BOOT pin: low at reset = download mode, so the board does not start;"
                " it keeps its pull-up, and whatever is on it must let it sit high at reset",
            27: "a boot-mode pin with a pull-up: it must be high at reset",
            26: "a boot-mode pin: it must not be pulled at reset",
            25: "it selects the SDIO edge at reset: it must not be pulled then",
            3: "MTDI, it selects the SDIO edge at reset: it must not be pulled then",
            7: "it selects the JTAG source at reset (only with the eFuse set)",
        },
        "spi_hosts": 2,
    },
}

_OUTPUT = re.compile(r"_(TX|MOSI|SCLK|CS|RST)_GPIO$|^LBR_SYNC_PROBE_GPIO$")
_SPI_SHARED = {"SCLK", "MOSI", "MISO"}


def _int(values, name):
    v = values.get(name)
    if v is None or v is False:
        return None
    try:
        return int(v, 0)
    except ValueError:
        return None


def _str(values, name):
    v = values.get(name)
    return parse_value("string", v) if isinstance(v, str) else None


def check(entries, values, chip):
    """Problems with a target's settings: [{level: error|warn, name, text}].
    `values` are raw sdkconfig values (read_sdkconfig, or apply()'s merge)."""
    issues = []

    def add(level, name, text):
        issues.append({"level": level, "name": name, "text": text})

    syms = {e["name"]: e for e in entries if e["kind"] == "symbol"}
    for name, e in syms.items():
        if name not in values or e["range"] is None or e["type"] not in ("int", "hex"):
            continue
        v = _int(values, name)
        lo, hi = e["range"]
        if v is not None and not lo <= v <= hi:
            add("error", name, "%d is outside %d..%d" % (v, lo, hi))

    info = CHIPS.get(chip)
    # The console (and on the Central the USB link, CONFIG_LBR_USB_LINK_*) on
    # the chip's native USB: UART0 is free, the USB pins are not.
    console_usb = values.get("ESP_CONSOLE_USB_SERIAL_JTAG") == "y"
    pins = {}
    for name in sorted(values):
        if not (name.startswith(PREFIX) and name.endswith("_GPIO")):
            continue
        v = _int(values, name)
        if v is None or v < 0:
            continue
        pins.setdefault(v, []).append(name)
        if info is None:
            continue
        if v not in info["gpios"]:
            add("error", name, "GPIO %d does not exist on the %s" % (v, chip))
        elif v in info["flash"]:
            add("error", name, "GPIO %d belongs to the flash chip%s" %
                (v, " (not brought out on the module)" if chip == "esp32c5" else ""))
        elif v in info["psram"]:
            add("error" if chip != "esp32" else "warn", name,
                "GPIO %d belongs to the PSRAM%s" % (v, {
                    "esp32": " on WROVER modules",
                    "esp32c5": " (its chip select on the R8 modules; not brought out)",
                }.get(chip, " (or octal flash) on modules that have it")))
        elif v in info["uart0"] and not console_usb:
            add("error", name, "GPIO %d is UART0: the console and the Central's USB link" % v)
        elif v in info["uart0"]:
            add("warn", name, "GPIO %d is UART0: the ROM prints its boot messages there%s" %
                (v, " (U0TXD: it toggles at every boot)" if v == min(info["uart0"]) and
                 chip == "esp32c5" else ""))
        elif v in info["usb"] and console_usb:
            add("error", name, "GPIO %d is the native USB port: the console and the Central's USB "
                "link" % v)
        elif v in info["usb"] and info.get("usb_flashing"):
            add("error", name, "GPIO %d is the native USB port: the board is flashed and watched "
                "through it" % v)
        elif v in info["usb"]:
            add("warn", name, "GPIO %d is the chip's native USB port" % v)
        elif v in info.get("strap_notes", {}):
            add("warn", name, "GPIO %d is a strapping pin, %s" % (v, info["strap_notes"][v]))
        elif v in info["strapping"]:
            add("warn", name, "GPIO %d is a strapping pin: it must not be pulled at boot" % v)
        if v in info["input_only"] and _OUTPUT.search(name):
            add("error", name, "GPIO %d is input-only and cannot drive this output" % v)

    # One pin, one job, except the SPI bus the SD card and the LoRa radio share.
    for v, names in sorted(pins.items()):
        if len(names) < 2:
            continue
        funcs = {re.sub(r"^LBR_(SD_SPI|LORA)_|_GPIO$", "", n) for n in names}
        shared = (len(funcs) == 1 and funcs <= _SPI_SHARED and
                  all(n.startswith(("LBR_SD_SPI_", "LBR_LORA_")) for n in names))
        if not shared:
            for n in names:
                add("error", n, "GPIO %d is also used by %s" %
                    (v, ", ".join(x for x in names if x != n)))

    # A chip with one free SPI host: LoRa must ride on the SD card's bus.
    if info is not None and info["spi_hosts"] <= 2 and values.get("LBR_SD_BUS_SPI") == "y":
        for f in sorted(_SPI_SHARED):
            lora, sd = _int(values, "LBR_LORA_%s_GPIO" % f), _int(values, "LBR_SD_SPI_%s_GPIO" % f)
            if lora is not None and lora >= 0 and lora != sd:
                add("error", "LBR_LORA_%s_GPIO" % f,
                    "on the %s LoRa shares the SD card's SPI bus: %s must equal the SD %s pin (%s)"
                    % (chip, f, f, sd))

    pw = _str(values, "LBR_WIFI_PASSWORD")
    if pw is not None:
        if 0 < len(pw) < 8:
            add("warn", "LBR_WIFI_PASSWORD", "shorter than 8 characters: WiFi stays off")
        elif len(pw) > 63:
            add("error", "LBR_WIFI_PASSWORD", "WPA2 allows at most 63 characters")
    ch = _int(values, "LBR_WIFI_CHANNEL")
    if ch is not None and values.get("LBR_WIFI_5GHZ") != "y" and not 1 <= ch <= 13:
        add("error", "LBR_WIFI_CHANNEL", "channel %d is not a 2.4 GHz channel (1..13)" % ch)
    if values.get("LBR_SENSOR_SIM") == "y":
        add("warn", "LBR_SENSOR_SIM", "simulated sensor data: bench only, never race with this")
    br = _int(values, "LBR_CAN_BITRATE")
    if br is not None and br != 1000000:
        add("warn", "LBR_CAN_BITRATE", "every node must use the same bit rate (the car: 1000000)")
    return issues
