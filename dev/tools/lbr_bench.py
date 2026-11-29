#!/usr/bin/env python3
"""LBR bench tool: build, flash, configure, and watch the boards from a browser.

    python3 dev/tools/lbr_bench.py [--port 8770]

then open http://127.0.0.1:8770/. Pages: Boards (USB boards plugged in),
Build & flash (every target, USB flash, update over CAN), Settings (the
CONFIG_LBR_* settings of each target, checked before saving), Health (the
Central and every CAN node, live), Logs (the Central's SD sessions: download,
CSV). Everything runs through lbr_deploy.py and lbr_decode.py; the step-by-
step operator checklist stays docs/deploying.md.

Needs pyserial. If this Python has none, the tool restarts itself with
ESP-IDF's Python (which has it). ESP-IDF is activated for each build or
flash, so it need not be active in this shell.
"""

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))


def idf_python():
    try:
        with open(os.path.join(ROOT, ".idf-version")) as f:
            ver = f.read().strip()
    except OSError:
        ver = "v6.1"
    path = os.path.expanduser("~/.espressif/tools/python/%s/venv/bin/python" % ver)
    return path if os.access(path, os.X_OK) else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=8770, help="HTTP port (default 8770)")
    args = ap.parse_args()
    try:
        import serial  # noqa: F401  (pyserial)
    except ImportError:
        py = idf_python()
        # The venv's python is a symlink to a system one: compare the venv, and
        # restart only once.
        if py and not os.environ.get("LBR_BENCH_RESTARTED"):
            os.environ["LBR_BENCH_RESTARTED"] = "1"
            os.execv(py, [py, os.path.abspath(__file__)] + sys.argv[1:])
        sys.exit("lbr_bench needs pyserial: pip install pyserial (or install ESP-IDF %s)"
                 % "v6.1")
    sys.path.insert(0, os.path.join(HERE, "bench"))
    import server
    server.serve(args.port)


if __name__ == "__main__":
    main()
