#!/usr/bin/env python3
"""Capture the current Analog picture's input or check an IQP1 recording offline."""

import argparse
import hashlib
import json
import os
import re
import secrets
import shlex
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HEADER = struct.Struct("<4sHBBHHI")  # view/iq_pack.h: iqp_frame_hdr
FORMATS = {
    1: ("PHASE8", 1, 0),
    2: ("IQ44", 1, 0),
    3: ("PH8X2", 2, 4),
    4: ("IQ8X4", 8, 0),
    5: ("IQ8_MRC4", 2, 16),
}
RATE = 15_360_000  # view/radio.h: RADIO_RATE


def inspect(path):
    """Read one frame at a time. A sequence jump need not have a corresponding lost count."""
    digest = hashlib.sha256()
    frames = samples = lost = pauses = gaps = 0
    formats = {}
    expected = None
    with path.open("rb") as stream:
        while header := stream.read(HEADER.size):
            if len(header) != HEADER.size:
                raise ValueError(f"frame {frames}: incomplete IQP1 header")
            magic, seq, flags, _, n, _, missing = HEADER.unpack(header)
            fmt = flags & 15
            if magic != b"IQP1" or fmt not in FORMATS:
                raise ValueError(f"frame {frames}: invalid IQP1 magic or format")
            name, stride, prefix = FORMATS[fmt]
            size = n * stride + (prefix if n else 0)
            if size + HEADER.size > 32768:
                raise ValueError(f"frame {frames}: exceeds RADIO_FRAME_MAX")
            payload = stream.read(size)
            if len(payload) != size:
                raise ValueError(f"frame {frames}: incomplete {name} payload")
            digest.update(header)
            digest.update(payload)
            if expected is not None and seq != expected:
                gaps += 1
            expected = (seq + 1) & 65535
            formats[name] = formats.get(name, 0) + 1
            frames += 1
            samples += n
            lost += missing
            pauses += bool(flags & 128)
        size = stream.tell()
    if not samples:
        raise ValueError("no IQP1 samples")
    return {
        "frames": frames,
        "formats": formats,
        "samples": samples,
        "lost": lost,
        "pauses": pauses,
        "sequence_gaps": gaps,
        "bytes": size,
        "sha256": digest.hexdigest(),
        "recorded_ms": round(samples * 1000 / RATE, 3),
        "continuous": not (lost or pauses or gaps),
    }


def fields(text):
    return dict(line.split("=", 1) for line in text.splitlines() if "=" in line)


def verify(base):
    meta = fields(base.with_suffix(".meta").read_text())
    info = inspect(base.with_suffix(".iqp"))
    for key in ("frames", "samples", "bytes", "lost"):
        if info[key] != int(meta[key]):
            raise ValueError(f"{key}: stream {info[key]}, metadata {meta[key]}")
    if base.with_suffix(".idx").stat().st_size != info["frames"] * 24:
        raise ValueError("index size does not match frame count")
    info["result"] = meta["result"]
    info["synced_pct"] = float(meta["synced_pct"])
    info["usable"] = (
        info["continuous"] and info["result"] == "clean" and info["synced_pct"] >= 90
    )
    return info


def run(*argv, timeout=15):
    p = subprocess.run(
        argv, check=False, capture_output=True, text=True, timeout=timeout
    )
    if p.returncode:
        raise RuntimeError(
            p.stderr.strip() or p.stdout.strip() or f"{argv[0]} exited {p.returncode}"
        )
    return p.stdout


class Goggles:
    def __init__(self, tg, name):
        name = name.lower().removeprefix("tinkerglass-")
        if not re.fullmatch("[0-9a-f]{4}", name):
            raise ValueError("use the four hex digits from tg goggles")
        rows = json.loads(run(tg, "goggles", "--json"))["goggles"]
        ids = [str(r["transportId"]) for r in rows if r.get("id") == name]
        if len(ids) != 1 or not ids[0].isdigit():
            raise ValueError(f"{name}: need one matching transport; run tg goggles")
        # Keep this transport for the entire operation. A reconnect must not redirect a transfer.
        self.adb = [os.environ.get("ADB", "adb"), "-t", ids[0]]

    def shell(self, cmd):
        return run(*self.adb, "shell", cmd).strip()

    def pull(self, remote, local):
        run(*self.adb, "pull", remote, str(local), timeout=120)


def record(dev, cfg, ident, ms, dest):
    if not cfg["min_ms"] <= ms <= cfg["max_ms"]:
        raise ValueError(f"duration must be {cfg['min_ms']}..{cfg['max_ms']} ms")
    directory = shlex.quote(cfg["dir"])
    req = shlex.quote(f"id={ident} ms={ms} dest={dest}")
    # A hard link publishes a complete request only if the slot is free.
    dev.shell(
        f"cd {directory} || exit 1; umask 077; set -C; "
        f'printf "%s\\n" {req} > .{ident}.tmp || exit 1; '
        f'ln .{ident}.tmp iqcap.req; rc=$?; rm -f .{ident}.tmp; exit "$rc"'
    )
    deadline = time.monotonic() + 60 + ms / 1000
    while time.monotonic() < deadline:
        status = fields(
            dev.shell(
                f"cd {directory} && if [ -f {ident}.status ]; then cat {ident}.status; fi"
            )
        )
        if status.get("state") == "done":
            return
        if status.get("state") == "failed":
            raise RuntimeError(status.get("reason", "capture failed"))
        time.sleep(0.25)
    raise RuntimeError(
        f"{ident}: no completion status; check the live picture and capture build"
    )


def transfer(dev, cfg, ident, dest, output):
    base = (
        Path(cfg["sd_dir"]) / ("iq-" + ident)
        if dest == "sd"
        else Path(cfg["dir"]) / ident
    )
    output.mkdir(parents=True, exist_ok=True)
    target = output / ("iq-" + ident)
    if target.exists():
        raise FileExistsError(f"{target} already exists; choose another --out")
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        local = Path(tmp) / target.name
        for ext in (".meta", ".idx", ".iqp"):
            dev.pull(str(base) + ext, local.with_suffix(ext))
        info = verify(local)
        (Path(tmp) / "check.json").write_text(json.dumps(info, indent=2) + "\n")
        Path(tmp).rename(target)
    info["path"] = str(target / (target.name + ".iqp"))
    if dest == "ram":
        files = [
            shlex.quote(str(base) + ext) for ext in (".meta", ".idx", ".iqp", ".status")
        ]
        dev.shell("rm -f " + " ".join(files))
    return info


def main():
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="Examples:\n  iq.py record --goggles NAME --ms 500 --out captures\n"
        "  iq.py record --goggles NAME --sd\n  iq.py pull --goggles NAME --sd ID --out captures\n"
        "  iq.py inspect captures/iq-ID/iq-ID.iqp\nSet TG to the tg executable with goggles support.",
    )
    commands = p.add_subparsers(required=True, dest="cmd")
    for cmd in ("record", "pull", "inspect"):
        sub = commands.add_parser(cmd)
        sub.add_argument("--json", action="store_true")
        if cmd == "inspect":
            sub.add_argument("file", type=Path)
            continue
        sub.add_argument(
            "--goggles", required=True, help="four hex digits from tg goggles"
        )
        sub.add_argument(
            "--sd", action="store_true", help="keep the recording on the mounted card"
        )
        sub.add_argument("--out", type=Path, help="host directory for a verified copy")
        if cmd == "record":
            sub.add_argument("--ms", type=int, default=500)
        else:
            sub.add_argument("id")
    a = p.parse_args()
    try:
        if a.cmd == "inspect":
            info = inspect(a.file)
        else:
            if not a.out and (not a.sd or a.cmd == "pull"):
                p.error("--out is required except when leaving a recording on SD")
            cfg = json.loads(
                (Path(__file__).resolve().parents[1] / "contract.json").read_text()
            )["iqcap"]
            ident = secrets.token_hex(8) if a.cmd == "record" else a.id
            if not re.fullmatch("[a-f0-9]{16}", ident):
                raise ValueError("expected a capture ID of 16 lowercase hex digits")
            dev = Goggles(os.environ.get("TG", "tg"), a.goggles)
            dest = "sd" if a.sd else "ram"
            print(f"{a.goggles}: {ident} ({dest})", file=sys.stderr)
            if a.cmd == "record":
                record(dev, cfg, ident, a.ms, dest)
            info = {"id": ident, "destination": dest}
            if a.out:
                info.update(transfer(dev, cfg, ident, dest, a.out))
    except (
        OSError,
        RuntimeError,
        ValueError,
        KeyError,
        subprocess.TimeoutExpired,
    ) as e:
        print(
            json.dumps({"error": str(e)}) if a.json else f"error: {e}", file=sys.stderr
        )
        return 1
    print(json.dumps(info, indent=None if a.json else 2))
    return 0 if info.get("usable", info.get("continuous", True)) else 3


if __name__ == "__main__":
    sys.exit(main())
