#!/usr/bin/env python3
"""Tests for the bench tool's pure parts (no board, no ESP-IDF, no pyserial):
the Kconfig reader, sdkconfig read/write, the setting checks, STAT/esptool
parsing, and the SD log download path of the Central monitor.

    python3 -I dev/tools/bench/test_bench.py      (ctest: bench)
"""

import os
import struct
import sys
import tempfile
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]

import parsing  # noqa: E402
import settings  # noqa: E402

ENTRIES = settings.parse_kconfig(settings.kconfig_files())


def by_name(name):
    for e in ENTRIES:
        if e["name"] == name:
            return e
        for o in e.get("options", []):
            if o["name"] == name:
                return o
    raise KeyError(name)


def raw(**kw):
    """sdkconfig-style raw values: ints and strings as kconfgen writes them."""
    out = {}
    for k, v in kw.items():
        if v is True:
            out[k] = "y"
        elif v is False:
            out[k] = False
        elif isinstance(v, str):
            out[k] = settings.format_value("string", v)
        else:
            out[k] = str(v)
    return out


class KconfigTest(unittest.TestCase):
    def test_real_files(self):
        e = by_name("LBR_CAN_TX_GPIO")
        self.assertEqual((e["type"], e["range"], e["menu"]), ("int", (-1, 48), "LBR CAN bus"))
        self.assertIn("transceiver", e["help"])
        self.assertTrue(e["prompt"].startswith("TWAI TX GPIO"))
        sd = by_name("LBR_SD_BUS")
        self.assertEqual(sd["kind"], "choice")
        self.assertEqual([o["name"] for o in sd["options"]], ["LBR_SD_BUS_SPI", "LBR_SD_BUS_SDMMC"])
        self.assertEqual(by_name("LBR_WIFI_CHANNEL")["menu"], "LBR wireless links")
        self.assertEqual(by_name("LBR_USB_BAUD")["menu"], "LBR live links (Central) / USB serial link")
        self.assertEqual(by_name("LBR_CORNER_POSITION")["prompt"], "")  # computed: not a setting

    def test_help_and_nesting(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "Kconfig")
            with open(p, "w") as f:
                f.write('menu "Outer"\n  menu "Inner"\n    config LBR_A\n'
                               '        string "A \\"quoted\\""\n        default ""\n'
                               '        help\n            Line one.\n\n            Line two.\n'
                               '    config LBR_B\n        bool "B"\n  endmenu\n'
                        '  config OTHER_C\n      int "not ours"\nendmenu\n')
            es = settings.parse_kconfig([p])
        self.assertEqual([e["name"] for e in es], ["LBR_A", "LBR_B"])
        self.assertEqual(es[0]["prompt"], 'A "quoted"')
        self.assertEqual(es[0]["help"], "Line one.\n\nLine two.")
        self.assertEqual(es[0]["menu"], "Outer / Inner")
        self.assertEqual(es[1]["help"], "")


class SdkconfigTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = os.path.join(self.dir.name, "sdkconfig")
        with open(self.path, "w") as f:
            f.write("# comment\nCONFIG_IDF_TARGET=\"esp32s3\"\nCONFIG_LBR_CAN_TX_GPIO=-1\n"
            "CONFIG_LBR_WIFI_PASSWORD=\"\"\n# CONFIG_LBR_SENSOR_SIM is not set\n"
            "CONFIG_LBR_SD_BUS_SPI=y\n# CONFIG_LBR_SD_BUS_SDMMC is not set\n")

    def tearDown(self):
        self.dir.cleanup()

    def test_roundtrip(self):
        v = settings.read_sdkconfig(self.path)
        self.assertEqual(v["LBR_CAN_TX_GPIO"], "-1")
        self.assertIs(v["LBR_SENSOR_SIM"], False)
        changes, merged = settings.apply(ENTRIES, v, {
            "LBR_CAN_TX_GPIO": "4", "LBR_WIFI_PASSWORD": 'a"b\\c d1234',
            "LBR_SENSOR_SIM": True, "LBR_SD_BUS": "LBR_SD_BUS_SDMMC"})
        settings.write_sdkconfig(self.path, changes)
        with open(self.path) as f:
            text = f.read()
        self.assertIn("CONFIG_LBR_CAN_TX_GPIO=4\n", text)
        self.assertIn('CONFIG_LBR_WIFI_PASSWORD="a\\"b\\\\c d1234"\n', text)
        self.assertIn("CONFIG_LBR_SENSOR_SIM=y\n", text)
        self.assertIn("# CONFIG_LBR_SD_BUS_SPI is not set\nCONFIG_LBR_SD_BUS_SDMMC=y\n", text)
        self.assertTrue(text.startswith("# comment\nCONFIG_IDF_TARGET=\"esp32s3\"\n"))
        v2 = settings.read_sdkconfig(self.path)
        self.assertEqual(settings.parse_value("string", v2["LBR_WIFI_PASSWORD"]), 'a"b\\c d1234')
        self.assertEqual(v2, merged)

    def test_refusals(self):
        v = settings.read_sdkconfig(self.path)
        for edits in ({"LBR_CAN_RX_GPIO": 4},  # not in this sdkconfig
                      {"LBR_CAN_TX_GPIO": "four"},
                      {"LBR_SD_BUS": "LBR_NOPE"},
                      {"LBR_WIFI_PASSWORD": "caf\u00e9-caf\u00e9"},
                      {"LBR_CORNER_POSITION": 1}):  # computed, no prompt
            with self.assertRaises(ValueError, msg=edits):
                settings.apply(ENTRIES, v, edits)
        with self.assertRaises(KeyError):
            settings.write_sdkconfig(self.path, {"LBR_NOT_THERE": "1"})

    def test_view_hides_secrets(self):
        v = raw(LBR_WIFI_PASSWORD="hunter2hunter2", LBR_CAN_TX_GPIO=4, LBR_SD_BUS_SPI=True,
                LBR_SD_BUS_SDMMC=False)
        items = {i["name"]: i for g in settings.view(ENTRIES, v) for i in g["items"]}
        pw = items["LBR_WIFI_PASSWORD"]
        self.assertNotIn("value", pw)
        self.assertEqual((pw["is_set"], pw["length"]), (True, 14))
        self.assertNotIn("hunter2", repr(items))
        self.assertEqual(items["LBR_CAN_TX_GPIO"]["value"], 4)
        self.assertEqual(items["LBR_SD_BUS"]["value"], "LBR_SD_BUS_SPI")
        self.assertNotIn("LBR_CAN_RX_GPIO", items)  # absent from this sdkconfig


class CheckTest(unittest.TestCase):
    def levels(self, values, chip):
        return {(i["name"], i["level"]) for i in settings.check(ENTRIES, values, chip)}

    def test_clean(self):
        self.assertEqual(settings.check(ENTRIES, raw(LBR_CAN_TX_GPIO=4, LBR_CAN_RX_GPIO=5,
                                                     LBR_SYNC_PROBE_GPIO=-1), "esp32s3"), [])

    def test_s3_pins(self):
        got = self.levels(raw(LBR_CAN_TX_GPIO=35, LBR_CAN_RX_GPIO=43, LBR_SD_SPI_CS_GPIO=19,
                              LBR_SD_CD_GPIO=0, LBR_GPS_RX_GPIO=23, LBR_LORA_CS_GPIO=30), "esp32s3")
        self.assertEqual(got, {("LBR_CAN_TX_GPIO", "error"), ("LBR_CAN_RX_GPIO", "error"),
                               ("LBR_SD_SPI_CS_GPIO", "warn"), ("LBR_SD_CD_GPIO", "warn"),
                               ("LBR_GPS_RX_GPIO", "error"), ("LBR_LORA_CS_GPIO", "error")})

    def test_console_on_native_usb(self):
        # The car's Central: console and USB link on the C5's USB-Serial-JTAG.
        usb = dict(raw(LBR_GPS_RX_GPIO=12, LBR_GPS_TX_GPIO=13), ESP_CONSOLE_USB_SERIAL_JTAG="y")
        self.assertEqual(self.levels(usb, "esp32c5"), {("LBR_GPS_RX_GPIO", "warn"),
                                                       ("LBR_GPS_TX_GPIO", "error")})
        uart = raw(LBR_GPS_RX_GPIO=12, LBR_GPS_TX_GPIO=13)  # console on UART0 (the default)
        # The C5's USB pins stay errors: every C5 board is flashed through them.
        self.assertEqual(self.levels(uart, "esp32c5"), {("LBR_GPS_RX_GPIO", "error"),
                                                        ("LBR_GPS_TX_GPIO", "error")})
        self.assertEqual(self.levels(raw(LBR_GPS_TX_GPIO=20), "esp32s3"),
                         {("LBR_GPS_TX_GPIO", "warn")})  # the S3 is flashed over UART0

    def test_esp32_input_only(self):
        got = self.levels(raw(LBR_CAN_TX_GPIO=34, LBR_CAN_RX_GPIO=35), "esp32")
        self.assertEqual(got, {("LBR_CAN_TX_GPIO", "error")})  # RX may be input-only

    def test_duplicates_and_shared_spi(self):
        shared = raw(LBR_SD_BUS_SPI=True, LBR_SD_SPI_SCLK_GPIO=6, LBR_SD_SPI_MOSI_GPIO=5,
                     LBR_SD_SPI_MISO_GPIO=8, LBR_SD_SPI_CS_GPIO=9, LBR_LORA_SCLK_GPIO=6,
                     LBR_LORA_MOSI_GPIO=5, LBR_LORA_MISO_GPIO=8, LBR_LORA_CS_GPIO=10)
        self.assertEqual(self.levels(shared, "esp32c5"), set())
        bad = dict(shared, LBR_LORA_CS_GPIO="9")  # one CS for two devices
        self.assertEqual(self.levels(bad, "esp32c5"), {("LBR_SD_SPI_CS_GPIO", "error"),
                                                      ("LBR_LORA_CS_GPIO", "error")})
        own_bus = dict(shared, LBR_LORA_SCLK_GPIO="4")  # the C5 has no second free SPI host
        self.assertIn(("LBR_LORA_SCLK_GPIO", "error"), self.levels(own_bus, "esp32c5"))
        self.assertEqual(self.levels(own_bus, "esp32s3"), set())  # the S3 has one

    def test_c5_flash_and_ranges(self):
        got = self.levels(raw(LBR_GPS_RX_GPIO=16, LBR_GPS_TX_GPIO=11, LBR_CAN_TX_QUEUE_LEN=500),
                          "esp32c5")
        self.assertEqual(got, {("LBR_GPS_RX_GPIO", "error"), ("LBR_GPS_TX_GPIO", "error"),
                               ("LBR_CAN_TX_QUEUE_LEN", "error")})

    def test_c5_module_pins(self):
        # ESP32-C5-WROOM-1 N8R8/N16R8: 15 = PSRAM CS, 16..22 = flash, 13/14 = USB.
        for gpio in range(13, 23):
            got = self.levels(raw(LBR_GPS_RX_GPIO=gpio), "esp32c5")
            self.assertEqual(got, {("LBR_GPS_RX_GPIO", "error")}, "GPIO %d" % gpio)
        for gpio in (2, 3, 7, 25, 26, 27, 28):  # strapping pins: allowed, with a warning
            got = self.levels(raw(LBR_GPS_RX_GPIO=gpio), "esp32c5")
            self.assertEqual(got, {("LBR_GPS_RX_GPIO", "warn")}, "GPIO %d" % gpio)
        boot = settings.check(ENTRIES, raw(LBR_GPS_RX_GPIO=28), "esp32c5")
        self.assertIn("download mode", boot[0]["text"])
        # The Central (console on USB): UART0 TX is allowed with a warning about the ROM text.
        u0 = dict(raw(LBR_CAN_TX_GPIO=11), ESP_CONSOLE_USB_SERIAL_JTAG="y")
        got = settings.check(ENTRIES, u0, "esp32c5")
        self.assertEqual([i["level"] for i in got], ["warn"])
        self.assertIn("U0TXD", got[0]["text"])
        for gpio in (0, 1, 4, 5, 6, 8, 9, 10, 23, 24):  # free on the module
            self.assertEqual(self.levels(raw(LBR_GPS_RX_GPIO=gpio), "esp32c5"), set(),
                             "GPIO %d" % gpio)

    def test_wifi_and_misc(self):
        got = self.levels(raw(LBR_WIFI_PASSWORD="short", LBR_WIFI_CHANNEL=36, LBR_SENSOR_SIM=True,
                              LBR_CAN_BITRATE=250000), "esp32s3")
        self.assertEqual(got, {("LBR_WIFI_PASSWORD", "warn"), ("LBR_WIFI_CHANNEL", "error"),
                               ("LBR_SENSOR_SIM", "warn"), ("LBR_CAN_BITRATE", "warn")})
        ok5 = raw(LBR_WIFI_PASSWORD="", LBR_WIFI_CHANNEL=36, LBR_WIFI_5GHZ=True)
        self.assertEqual(self.levels(ok5, "esp32c5"), set())


class DeployChecksTest(unittest.TestCase):
    """lbr_deploy.py's settings checks on a scratch copy of car/nodes."""

    def setUp(self):
        import lbr_deploy
        self.d = lbr_deploy
        self.tmp = tempfile.TemporaryDirectory()
        self.old_nodes = lbr_deploy.NODES
        lbr_deploy.NODES = self.tmp.name
        for app in {v[0] for v in lbr_deploy.TARGETS.values()}:
            os.makedirs(os.path.join(self.tmp.name, app))

    def tearDown(self):
        self.d.NODES = self.old_nodes
        self.tmp.cleanup()

    def write(self, rel, text):
        with open(os.path.join(self.tmp.name, rel), "w") as f:
            f.write(text)

    def test_bitrate_from_kconfig(self):
        self.assertEqual(self.d.kconfig_default("LBR_CAN_BITRATE"), 1000000)

    def test_stale_bitrate_refused(self):
        self.write("central/sdkconfig", "CONFIG_LBR_CAN_BITRATE=500000\n")
        self.write("stress/sdkconfig", "CONFIG_LBR_CAN_BITRATE=1000000\n")
        errors, warnings = self.d.config_problems(["central"], built=False)
        self.assertEqual(len(errors), 1)
        self.assertIn("CONFIG_LBR_CAN_BITRATE=500000", errors[0])
        self.assertIn("menuconfig central", errors[0])
        self.assertEqual(warnings, [])
        # Another target's stale config is a warning only.
        errors, warnings = self.d.config_problems(["stress"], built=False)
        self.assertEqual((len(errors), len(warnings)), (0, 1))
        # The cockpit is not on CAN: its bit rate does not matter.
        self.write("central/sdkconfig", "CONFIG_LBR_CAN_BITRATE=1000000\n")
        self.write("cockpit/sdkconfig", "CONFIG_LBR_CAN_BITRATE=500000\n")
        self.assertEqual(self.d.config_problems(["cockpit"], built=False), ([], []))

    def test_built_config_wins(self):
        # can deploys images: what they were built with is the build's record.
        self.write("stress/sdkconfig", "CONFIG_LBR_CAN_BITRATE=1000000\n")
        os.makedirs(os.path.join(self.tmp.name, "stress", "build", "config"))
        self.write("stress/build/config/sdkconfig.json", '{"LBR_CAN_BITRATE": 250000}')
        errors, _ = self.d.config_problems(["stress"], built=True)
        self.assertEqual(len(errors), 1)
        self.assertEqual(self.d.config_problems(["stress"], built=False), ([], []))

    def test_links_must_agree(self):
        self.write("central/sdkconfig", 'CONFIG_LBR_LORA_FREQ_HZ=915000000\n'
                   'CONFIG_LBR_WIFI_PASSWORD="secret-one"\n')
        self.write("pit/sdkconfig", "CONFIG_LBR_LORA_FREQ_HZ=868000000\n")
        self.write("cockpit/sdkconfig", 'CONFIG_LBR_WIFI_PASSWORD="secret-two"\n')
        errors, _ = self.d.config_problems(["central", "pit", "cockpit"], built=False)
        self.assertEqual(len(errors), 2)
        self.assertIn("LORA_FREQ_HZ 915000000 vs 868000000", errors[0])
        self.assertNotIn("secret", errors[1])  # passwords are never printed
        errors, warnings = self.d.config_problems(["pit"], built=False)
        self.assertEqual((len(errors), len(warnings)), (0, 1))

    def test_hardware_overlay(self):
        self.write("stress/sdkconfig.hardware",
                   'CONFIG_LBR_CAN_TX_GPIO=23\nCONFIG_LBR_CAN_RX_GPIO=24\n'
                   '# CONFIG_LBR_SENSOR_SIM is not set\nCONFIG_LBR_STRESS_ZERO_UV="1,2"\n')
        self.assertIn("-DLBR_SDKCONFIG_EXTRA=" + os.path.join(self.tmp.name, "stress",
                                                              "sdkconfig.hardware"),
                      self.d.idf_defines("stress"))
        self.assertIn("-DLBR_SDKCONFIG_EXTRA=", self.d.idf_defines("powertrain"))  # cleared
        corner = [x for x in self.d.idf_defines("corner_fr") if "EXTRA" in x][0]
        self.assertTrue(corner.endswith("fr.defaults"))
        self.write("stress/sdkconfig", "CONFIG_LBR_CAN_TX_GPIO=-1\nCONFIG_LBR_CAN_RX_GPIO=24\n"
                   "CONFIG_LBR_SENSOR_SIM=y\nCONFIG_LBR_STRESS_ZERO_UV=\"\"\n")
        errors, _ = self.d.config_problems(["stress"], built=False)
        self.assertEqual(len(errors), 1)
        for text in ("CONFIG_LBR_CAN_TX_GPIO: wanted 23, has -1", "--sync-hardware",
                     "CONFIG_LBR_SENSOR_SIM: wanted not set, has y"):
            self.assertIn(text, errors[0])
        self.assertNotIn("CAN_RX", errors[0])
        # A setting the sdkconfig lacks comes from the defaults at the next build: not
        # a reason to refuse before it, only after it (then the app has no such setting).
        self.write("stress/sdkconfig.hardware", "CONFIG_LBR_CAN_RX_GPIO=24\nCONFIG_LBR_NEW_GPIO=5\n")
        self.assertEqual(self.d.config_problems(["stress"], False, pre_build=True), ([], []))
        self.assertIn("CONFIG_LBR_NEW_GPIO: wanted 5, has not set",
                      self.d.config_problems(["stress"], False)[0][0])
        self.write("stress/sdkconfig.hardware",
                   'CONFIG_LBR_CAN_TX_GPIO=23\nCONFIG_LBR_CAN_RX_GPIO=24\n'
                   '# CONFIG_LBR_SENSOR_SIM is not set\nCONFIG_LBR_STRESS_ZERO_UV="1,2"\n')
        self.d.sync_hardware("stress")
        self.assertEqual(self.d.config_problems(["stress"], built=False), ([], []))
        with open(os.path.join(self.tmp.name, "stress", "sdkconfig")) as f:
            self.assertIn('# CONFIG_LBR_SENSOR_SIM is not set\nCONFIG_LBR_STRESS_ZERO_UV="1,2"\n',
                          f.read())


class ParsingTest(unittest.TestCase):
    def test_stat(self):
        text = ("central DEGRADED sync sd up 120s log=00000003.lbrlog can tec2 boff1 bus 45.9%\n"
                "powertrain RUN sync up 118s sens 3 cal 3 fw 0.2.0\n"
                "driver_input DEGRADED nosync up 4s sens 1 cal 0 fw 0.2.0 SIM\n"
                "stress LOST 12s\ncorner_bl up (no heartbeat yet)\ncorner_fl MISSING (never heard)\n")
        st = parsing.parse_stat(text)
        c = st["central"]
        self.assertEqual((c["state"], c["synced"], c["sd"], c["log"], c["tec"], c["bus_off"],
                          c["bus_load"]), ("DEGRADED", True, True, "00000003.lbrlog", 2, 1, 45.9))
        n = {x["node"]: x for x in st["nodes"]}
        self.assertEqual((n["powertrain"]["sensors"], n["powertrain"]["fw"]), (3, "0.2.0"))
        self.assertTrue(n["driver_input"]["sim"])
        self.assertFalse(n["driver_input"]["synced"])
        self.assertEqual(n["stress"]["lost_s"], 12)
        self.assertEqual(n["corner_bl"]["state"], "UP")
        self.assertEqual(n["corner_fl"]["state"], "MISSING")
        bare = parsing.parse_stat("central FAULT sync up 3s log=none can tec0 boff0\n")
        self.assertIsNone(bare["central"]["log"])
        self.assertIsNone(bare["central"]["bus_load"])  # CAN down: no figure
        self.assertIsNone(parsing.parse_stat("E (5571) lbr_sd: SD SPI pins not configured"))

    def test_esptool(self):
        v5 = ("Connected to ESP32-S3 on /dev/ttyACM0:\n"
              "Chip type:          ESP32-S3 (QFN56) (revision v0.2)\n"
              "Features:           Wi-Fi, BT 5 (LE), Dual Core + LP Core, 240MHz, Embedded PSRAM 8MB (AP_3v3)\n"
              "MAC:                44:b1:76:cd:68:b4\nDetected flash size: 16MB\n")
        d = parsing.parse_esptool(v5)
        self.assertEqual((d["chip"], d["idf_target"], d["psram"], d["flash"], d["mac"]),
                         ("ESP32-S3", "esp32s3", "8MB", "16MB", "44:b1:76:cd:68:b4"))
        v4 = "Chip is ESP32-C5 (QFN32) (revision v1.0)\nMAC: aa:bb:cc:dd:ee:ff\n"
        self.assertEqual(parsing.parse_esptool(v4)["idf_target"], "esp32c5")
        self.assertEqual(parsing.parse_esptool("Chip is ESP32-D0WD-V3 (revision v3.1)")["idf_target"],
                         None)  # classic ESP32 variants name themselves differently
        self.assertEqual(parsing.parse_esptool("A fatal error occurred: no serial data"), {})

    def test_ports(self):
        self.assertTrue(parsing.classify_port(0x1A86)["uart_bridge"])
        self.assertFalse(parsing.classify_port(0x303A)["uart_bridge"])
        self.assertIsNone(parsing.classify_port(0x1234, "Some UART")["uart_bridge"])


class MonitorTest(unittest.TestCase):
    """The SD download path, fed with the records a Central sends."""

    def setUp(self):
        import server
        self.server = server
        self.tmp = tempfile.TemporaryDirectory()
        server.OUT = self.tmp.name
        self.sent = []

        class Hub:
            def send(hub, msg):
                self.sent.append(msg)

        self.mon = server.Monitor(Hub())
        self.mon.ser = object()  # "connected"; commands only go to the queue
        self.dec = server.lbr_decode

    def tearDown(self):
        self.tmp.cleanup()

    def feed(self, rtype, payload):
        self.mon._record(None, rtype, payload)

    def dump(self, data, crc):
        self.mon.dump("00000007.lbrlog")
        self.assertEqual(self.mon.cmd_q.get_nowait(), "DUMP 00000007.lbrlog")
        half = len(data) // 2
        self.feed(self.dec.REC_FILE_CHUNK, struct.pack("<I", half) + data[half:])  # out of order
        self.feed(self.dec.REC_FILE_CHUNK, struct.pack("<I", 0) + data[:half])
        self.feed(self.dec.REC_FILE_END, struct.pack("<II", len(data), crc))
        return os.path.join(self.tmp.name, "00000007.lbrlog")

    def test_dump_verified(self):
        data = bytes(range(256)) * 7
        path = self.dump(data, zlib.crc32(data))
        with open(path, "rb") as f:
            self.assertEqual(f.read(), data)
        self.assertEqual(self.sent[-1]["verified"], True)
        self.assertIsNone(self.mon.file_op)

    def test_dump_damaged(self):
        data = b"\x01" * 100
        path = self.dump(data, zlib.crc32(data) ^ 1)
        self.assertFalse(os.path.exists(path))
        self.assertFalse(os.path.exists(path + ".part"))
        self.assertIn("damaged", self.sent[-1]["error"])

    def test_list_and_errors(self):
        self.mon.list_logs()
        self.assertEqual(self.mon.cmd_q.get_nowait(), "LIST")
        with self.assertRaises(RuntimeError):
            self.mon.dump("00000001.lbrlog")  # one log operation at a time
        self.feed(self.dec.REC_TEXT, b"ERR no card")
        self.assertEqual((self.mon.files, self.mon.files_note), ([], "ERR no card"))
        with self.assertRaises(ValueError):
            self.mon.dump("../../etc/passwd")

    def test_stat_text(self):
        self.feed(self.dec.REC_TEXT, b"central FAULT sync up 9s log=none can tec0 boff0\n")
        self.assertEqual(self.mon.stat["central"]["uptime_s"], 9)
        self.feed(self.dec.REC_TEXT, b"W (12) central: hello")
        self.assertEqual(self.mon.texts[-1]["text"], "W (12) central: hello")

    def test_shell_line(self):
        env = os.environ.pop("IDF_PATH", None)
        try:
            line = self.server.shell_line(["python", "$IDF_PATH/tools/idf.py", "-C", "a b", "x;y"])
            self.assertIn('"$IDF_PATH"/tools/idf.py', line)
            self.assertIn("'a b' 'x;y'", line)
            self.assertTrue(line.startswith(". ") and "activate_idf_" in line)
            os.environ["IDF_PATH"] = "/idf"
            self.assertFalse(self.server.shell_line(["python"]).startswith(". "))
        finally:
            if env is None:
                os.environ.pop("IDF_PATH", None)
            else:
                os.environ["IDF_PATH"] = env


class DeployReplyTest(unittest.TestCase):
    def test_parse_and_explain(self):
        import lbr_deploy
        ok = lbr_deploy.parse_reply("UPD stress INFO OK state=IDLE hash=1a2b3c4d pending=0")
        self.assertEqual((ok["result"], ok["hash"], ok["pending"]), ("OK", "1a2b3c4d", "0"))
        down = lbr_deploy.parse_reply("UPD stress INFO ERR can_tx")
        self.assertEqual((down["result"], down["why"]), ("ERR", "can_tx"))
        self.assertIn("CAN is not running", lbr_deploy.explain(down))
        t = lbr_deploy.parse_reply("UPD stress INFO TIMEOUT")
        self.assertEqual(lbr_deploy.explain(t), "UPD stress INFO TIMEOUT")


class HttpTest(unittest.TestCase):
    """The page's API: answers this machine only, refuses other sites."""

    @classmethod
    def setUpClass(cls):
        import threading
        import server
        cls.server = server
        cls.httpd = server.ThreadingHTTPServer(("127.0.0.1", 0), None)
        port = cls.httpd.server_address[1]
        cls.httpd.RequestHandlerClass = server.make_handler(server.App(), port)
        cls.port = port
        threading.Thread(target=cls.httpd.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.httpd.shutdown()
        cls.httpd.server_close()

    def request(self, method, path, host=None, origin=None, body=None):
        import http.client
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10)
        headers = {"Host": host or "127.0.0.1:%d" % self.port, "Content-Type": "application/json"}
        if origin:
            headers["Origin"] = origin
        c.request(method, path, body=body, headers=headers)
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, data

    def test_state_and_page(self):
        status, data = self.request("GET", "/api/state")
        self.assertEqual(status, 200)
        import json
        state = json.loads(data)
        self.assertIn("central_s3", [t["name"] for t in state["targets"]])
        self.assertEqual(self.request("GET", "/")[0], 200)
        self.assertEqual(self.request("GET", "/", host="localhost:%d" % self.port)[0], 200)

    def test_refusals(self):
        self.assertEqual(self.request("GET", "/api/state", host="evil.example:%d" % self.port)[0], 403)
        self.assertEqual(self.request("POST", "/api/job", origin="http://evil.example",
                                      body=b"{}")[0], 403)
        status, data = self.request("POST", "/api/job", body=b'{"kind": "flash", "target": "stress"}')
        self.assertEqual(status, 400)
        self.assertIn(b"port", data)
        self.assertEqual(self.request("POST", "/api/job", body=b"not json")[0], 400)
        self.assertEqual(self.request("GET", "/files/..%2f..%2fREADME.md")[0], 404)
        self.assertEqual(self.request("GET", "/api/settings?target=nope")[0], 400)


if __name__ == "__main__":
    unittest.main(verbosity=1)
