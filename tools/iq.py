#!/usr/bin/env python3
"""Capture the current Analog picture's input, check an IQP1 recording offline, or compare the Film look on it."""

import argparse
import hashlib
import json
import os
import re
import secrets
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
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

    def shell(self, cmd, timeout=15):
        return run(*self.adb, "shell", cmd, timeout=timeout).strip()

    def pull(self, remote, local):
        run(*self.adb, "pull", remote, str(local), timeout=300)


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


def fetch(dev, base, target):
    """Pull base.{meta,idx,iqp} into a new folder `target`, verified; nothing on the goggles is touched."""
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        raise FileExistsError(f"{target} already exists; choose another --out")
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        local = Path(tmp) / target.name
        for ext in (".meta", ".idx", ".iqp"):
            dev.pull(str(base) + ext, local.with_suffix(ext))
        info = verify(local)
        (Path(tmp) / "check.json").write_text(json.dumps(info, indent=2) + "\n")
        Path(tmp).rename(target)
    info["path"] = str(target / (target.name + ".iqp"))
    return info


def transfer(dev, cfg, ident, dest, output):
    base = (
        Path(cfg["sd_dir"]) / ("iq-" + ident)
        if dest == "sd"
        else Path(cfg["dir"]) / ident
    )
    info = fetch(dev, base, output / ("iq-" + ident))
    if dest == "ram":
        files = [
            shlex.quote(str(base) + ext) for ext in (".meta", ".idx", ".iqp", ".status")
        ]
        dev.shell("rm -f " + " ".join(files))
    return info


# ---- Film look comparison: capture while flying, render on the host ----

# Runs on the goggles under busybox/mksh sh (no bash): sh -c SCRIPT film DIR SD_DIR SD_MOUNT MS EVERY KEEP DEST [MOUNTS].
# It only asks the picture for captures (iqcap.req) and keeps its own pid, log and id list in DIR (RAM).
FILM_LOOP = r"""
d=$1; sdd=$2; sdm=$3; ms=$4; every=$5; keep=$6; want=$7; mounts=${8:-/proc/mounts}
cd "$d" || exit 1
umask 077
echo $$ > film.pid
rm -f film.stop
mine=
up() { read u _ < /proc/uptime; echo "${u%.*}"; }
log() {
  echo "up=$(up) $*" >> film.log
  if [ "$(wc -l < film.log)" -gt 300 ]; then tail -n 150 film.log > film.log.t && mv film.log.t film.log; fi
}
bye() { [ -n "$mine" ] && rm -f iqcap.req; rm -f film.pid film.stop; log "stopped: $1"; exit "${2:-0}"; }
trap 'bye signal 1' HUP TERM INT
prune() {
  have=; c=0
  for i in $(cat film.ids 2>/dev/null); do
    if [ -e "$i.iqp" ]; then have="$have $i"; c=$((c+1)); fi
  done
  for i in $have; do
    [ "$c" -le "$1" ] && break
    rm -f "$i.iqp" "$i.idx" "$i.meta" "$i.status"; c=$((c-1))
  done
  [ -f film.ids ] && tail -n 40 film.ids > film.ids.t && mv film.ids.t film.ids
}
nap() { while [ ! -e film.stop ] && [ $(( $(up) - t0 )) -lt "$every" ]; do sleep 1; done; }
log "start ms=$ms every=${every}s dest=$want keep=$keep"
n=0; fails=0; warned=
while [ ! -e film.stop ]; do
  t0=$(up); n=$((n+1)); dest=ram
  case $want in
    sd) dest=sd ;;
    auto) grep -q " $sdm " "$mounts" 2>/dev/null && dest=sd ;;
  esac
  if [ "$want" = auto ] && [ "$dest" = ram ] && [ -z "$warned" ]; then
    log "no card at $sdm: RAM captures, only the last $keep are kept"; warned=1
  fi
  prune $((keep-1))
  id=$(printf '%08x%04x%04x' "$(date +%s)" $(($$ % 65536)) $((n % 65536)))
  printf '%s\n' "id=$id ms=$ms dest=$dest" > ".$id.tmp"
  if ln ".$id.tmp" iqcap.req 2>/dev/null; then mine=1; else mine=; fi
  rm -f ".$id.tmp"
  if [ -z "$mine" ]; then log "request slot busy, skipped"; nap; continue; fi
  w=0
  while [ -e iqcap.req ] && [ ! -e film.stop ] && [ "$w" -lt 5 ]; do sleep 1; w=$((w+1)); done
  if [ -e iqcap.req ]; then
    rm -f iqcap.req; mine=
    [ -e film.stop ] || log "no picture: nothing took the request, skipped"
    nap; continue
  fi
  mine=
  w=0; lim=$((ms/1000+120)); st=
  while [ "$w" -lt "$lim" ]; do
    st=$(sed -n 's/^state=//p' "$id.status" 2>/dev/null)
    case $st in done|failed) break ;; esac
    sleep 1; w=$((w+1))
  done
  case $st in
    done)
      fails=0; echo "$id" >> film.ids
      if [ "$dest" = sd ]; then f="$sdd/iq-$id.iqp"; else f="$id.iqp"; fi
      log "ok $id dest=$dest bytes=$(wc -c < "$f" 2>/dev/null)"
      [ "$dest" = sd ] && rm -f "$id.status" ;;
    failed)
      r=$(sed -n 's/^reason=//p' "$id.status" 2>/dev/null); rm -f "$id.status"
      [ -e "$id.iqp" ] && echo "$id" >> film.ids
      case $r in
        no_stream|no_frames) log "no picture running ($r), skipped" ;;
        sd_full) log "card full: stopping"; bye "card full" 3 ;;
        *) log "capture failed: $r"; fails=$((fails+1)) ;;
      esac ;;
    *) log "no answer from the picture in ${lim}s for $id"; fails=$((fails+1)) ;;
  esac
  [ "$fails" -ge 5 ] && bye "5 failures in a row" 4
  nap
done
bye stop 0
"""

IQ8_MRC4_BYTES_PER_S = 31_000_000  # README "IQ capture": about 31 MB/s with all four antennas combined
FILM_SETTLE_S = 10  # a capture copied to the card takes a few seconds more than it records


def film_dir(cfg):
    return shlex.quote(cfg["dir"])


def film_estimate(free, ms, every, margin):
    """What a capture costs on the card and how long the card lasts at this interval."""
    per = IQ8_MRC4_BYTES_PER_S * ms // 1000
    room = max(0, free - margin)
    count = room // per
    return {
        "bytes_per_capture": per,
        "captures": count,
        "minutes": count * every / 60,
    }


def film_launch_command(cfg, ms, every, keep, dest, mounts="/proc/mounts"):
    args = [cfg["dir"], cfg["sd_dir"], cfg["sd_mount"], ms, every, keep, dest, mounts]
    return (
        f"cd {film_dir(cfg)} || {{ echo nodir; exit 0; }}; "
        "if [ -f film.pid ] && grep -q film.pid /proc/$(cat film.pid)/cmdline 2>/dev/null; "
        "then echo running $(cat film.pid); exit 0; fi; "
        "rm -f film.pid film.stop; S=; N=; "
        "command -v setsid >/dev/null 2>&1 && S=setsid; command -v nohup >/dev/null 2>&1 && N=nohup; "
        f"$N $S sh -c {shlex.quote(FILM_LOOP)} film {' '.join(shlex.quote(str(a)) for a in args)} "
        ">/dev/null 2>&1 </dev/null & "
        "sleep 2; if [ -f film.pid ]; then echo started $(cat film.pid); else echo failed; fi"
    )


def sd_free_bytes(dev, cfg):
    """Free bytes on the card, or None when it is not mounted."""
    mount = shlex.quote(cfg["sd_mount"])
    pattern = shlex.quote(f" {cfg['sd_mount']} ")
    out = dev.shell(f"if grep -q {pattern} /proc/mounts; then df -k {mount} | tail -n 1; fi")
    parts = out.split()
    return int(parts[-3]) * 1024 if len(parts) >= 4 and parts[-3].isdigit() else None


def film_start(dev, cfg, ms, every, keep, dest):
    if not cfg["min_ms"] <= ms <= cfg["max_ms"]:
        raise ValueError(f"--ms must be {cfg['min_ms']}..{cfg['max_ms']}")
    if every < ms // 1000 + FILM_SETTLE_S:
        raise ValueError(
            f"--every must be at least {ms // 1000 + FILM_SETTLE_S} s for {ms} ms captures"
        )
    if keep < 1:
        raise ValueError("--keep must be at least 1")
    free = sd_free_bytes(dev, cfg)
    if dest == "sd" and free is None:
        raise RuntimeError(f"no card mounted at {cfg['sd_mount']}; use --dest auto or ram")
    note = []
    chosen = dest if dest != "auto" else ("sd" if free is not None else "ram")
    est = film_estimate(free or 0, ms, every, cfg["sd_margin_bytes"])
    info = {"dest": chosen, "interval_s": every, "capture_ms": ms, **est}
    if chosen == "sd":
        info["sd_free_mb"] = free // 10**6
        note.append(
            f"{est['bytes_per_capture'] // 10**6} MB a capture on the card: "
            f"{est['captures']} captures, about {est['minutes']:.0f} min of flying "
            f"(the picture keeps {cfg['sd_margin_bytes'] // 2**20} MB free)"
        )
    else:
        note.append(
            f"WARNING no card: captures stay in the goggles' RAM ({est['bytes_per_capture'] // 10**6} MB each), "
            f"only the last {keep} are kept, so pull before the next one replaces them"
        )
    out = dev.shell(film_launch_command(cfg, ms, every, keep, dest))
    word = out.split()[0] if out.split() else ""
    if word == "nodir":
        raise RuntimeError(
            f"{cfg['dir']} is missing: the Analog picture has not run since the goggles started; "
            "start Analog once, then run this again"
        )
    if word == "running":
        raise RuntimeError("a capture loop is already running: " + out + " (film-capture stop first)")
    if word != "started":
        raise RuntimeError("the loop did not start; check film-capture status")
    info["pid"] = int(out.split()[1])
    info["note"] = note + [
        "it runs until film-capture stop, and ends by itself when the goggles restart; "
        "it asks only while a live picture runs",
        "check with film-capture status after unplugging and reconnecting USB",
    ]
    return info


def film_status(dev, cfg):
    d = film_dir(cfg)
    sd = shlex.quote(cfg["sd_dir"])
    out = dev.shell(
        f"cd {d} 2>/dev/null || {{ echo nodir; exit 0; }}; "
        "if [ -f film.pid ] && grep -q film.pid /proc/$(cat film.pid)/cmdline 2>/dev/null; "
        "then echo running $(cat film.pid); else echo idle; fi; "
        "echo '--log'; tail -n 8 film.log 2>/dev/null; "
        f"echo '--sd'; ls {sd} 2>/dev/null | grep -c '\\.meta$'; "
        f"du -sk {sd} 2>/dev/null | cut -f1; "
        f"echo '--ram'; ls {d} 2>/dev/null | grep -c '^[0-9a-f]\\{{16\\}}\\.meta$'; "
        "grep MemAvailable /proc/meminfo"
    )
    lines = out.splitlines()
    state = lines[0] if lines else "nodir"
    if state == "nodir":
        return {"state": "no picture folder (Analog has not run since boot)"}
    s = {"state": state}
    sections, cur = {}, None
    for ln in lines[1:]:
        if ln.startswith("--"):
            cur = sections.setdefault(ln[2:], [])
        elif cur is not None:
            cur.append(ln)
    s["log"] = sections.get("log", [])
    sdl = sections.get("sd", [])
    if sdl and sdl[0].strip().isdigit():
        s["sd_captures"] = int(sdl[0])
        if len(sdl) > 1 and sdl[1].strip().isdigit():
            s["sd_mb"] = int(sdl[1]) // 1024
    ram = sections.get("ram", [])
    if ram and ram[0].strip().isdigit():
        s["ram_captures"] = int(ram[0])
    free = sd_free_bytes(dev, cfg)
    s["sd_free_mb"] = None if free is None else free // 10**6
    return s


def film_stop(dev, cfg, wait=150):
    d = film_dir(cfg)
    out = dev.shell(
        f"cd {d} 2>/dev/null || {{ echo nodir; exit 0; }}; "
        "if [ -f film.pid ] && grep -q film.pid /proc/$(cat film.pid)/cmdline 2>/dev/null; "
        "then touch film.stop; echo asked; else rm -f film.pid film.stop; echo idle; fi"
    )
    if out != "asked":
        return {"state": "not running" if out == "idle" else "no picture folder"}
    # A capture that is being copied to the card is finished first
    deadline = time.monotonic() + wait
    while time.monotonic() < deadline:
        time.sleep(1)
        if dev.shell(f"cd {d} && if [ -f film.pid ]; then echo up; fi") != "up":
            return {"state": "stopped"}
    raise RuntimeError(f"still running after {wait} s (a capture in progress?); try again")


def film_remote_captures(dev, cfg):
    """[(id, remote base path)] of complete captures, card first."""
    found = []
    for src, prefix in ((cfg["sd_dir"], "iq-"), (cfg["dir"], "")):
        listing = dev.shell(f"ls {shlex.quote(src)} 2>/dev/null")
        names = set(listing.split())
        for ident in sorted(
            m.group(1)
            for n in names
            if (m := re.fullmatch(prefix + r"([0-9a-f]{16})\.meta", n))
        ):
            if all(f"{prefix}{ident}{e}" in names for e in (".iqp", ".idx")):
                found.append((ident, Path(src) / (prefix + ident)))
    return found


def film_pull(dev, cfg, out):
    done, have, bad = [], [], []
    for ident, base in film_remote_captures(dev, cfg):
        target = out / ("iq-" + ident)
        if target.exists():
            have.append(ident)
            continue
        try:
            info = fetch(dev, base, target)
        except (ValueError, RuntimeError, OSError, subprocess.TimeoutExpired) as e:
            bad.append({"id": ident, "error": str(e)})
            continue
        info["id"] = ident
        done.append(info)
    return {"pulled": done, "already_there": have, "failed": bad}


FILM_LOOKS = {
    "film-off": ("Film Off", {"picture_tuning": "On", "film": "Off"}),
    "film-soft": ("Film Soft", {"picture_tuning": "On", "film": "Soft"}),
    "film-strong": ("Film Strong", {"picture_tuning": "On", "film": "Strong"}),
    "stock": ("Stock - picture tuning Off", {"picture_tuning": "Off"}),
}
PIC_W, PIC_H = 1440, 1080
REPLAY_SOURCES = ("view/*.c", "view/*.h", "gen/*.h", "tools/film_replay.c")


def capture_settings(path):
    """The capture's own settings: the setting.* lines of its .meta, else an empty dict and no meta."""
    for meta in (path.with_suffix(".meta"), path.with_name(path.name.removeprefix("iq-")).with_suffix(".meta")):
        if meta.is_file():
            return {
                k.removeprefix("setting."): v
                for k, v in fields(meta.read_text()).items()
                if k.startswith("setting.")
            }, meta
    return {}, None


def look_conf(own, extra):
    return "".join(f"{k}={v}\n" for k, v in {**own, **extra}.items())


def build_replay(root, cc=None):
    """Compile tools/film_replay.c with the viewer's sources for this host; cached by their content."""
    cc = cc or os.environ.get("CC", "cc")
    digest = hashlib.sha256(cc.encode())
    for pattern in REPLAY_SOURCES:
        for f in sorted(root.glob(pattern)):
            digest.update(f.name.encode())
            digest.update(f.read_bytes())
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "tg-film-render"
    exe = cache / digest.hexdigest()[:16] / "film_replay"
    if exe.exists():
        return exe
    exe.parent.mkdir(parents=True, exist_ok=True)
    tmp = exe.with_suffix(f".{os.getpid()}")
    srcs = [root / "tools/film_replay.c"] + [
        root / "view" / n
        for n in ("fm_cvbs_demod.c", "picture.c", "iqlp.c", "offset.c", "settings.c")
    ]
    run(
        cc, "-O2", "-std=gnu11", "-DCVBS_OUT_YUV", "-I", str(root / "view"), "-I", str(root / "gen"),
        "-o", str(tmp), *map(str, srcs), "-lm", timeout=300,
    )
    tmp.rename(exe)
    return exe


def parse_numbers(text):
    return {k: v for k, v in (line.split("=", 1) for line in text.splitlines() if "=" in line)}


def pick_frames(count, wanted):
    if wanted:
        return [min(max(i, 0), count - 1) for i in wanted]
    return sorted({round(count * q) for q in (0.2, 0.5, 0.8)} & set(range(count))) or [0]


def drawtext(text):
    return (
        f"drawtext=text='{text}':x=14:y=10:fontsize=32:fontcolor=white:"
        "box=1:boxcolor=black@0.55:boxborderw=8"
    )


def ffmpeg(*argv):
    run("ffmpeg", "-hide_banner", "-loglevel", "error", "-y", *argv, timeout=1800)


def rawin(path, fps):
    return ["-f", "rawvideo", "-pix_fmt", "nv12", "-video_size", f"{PIC_W}x{PIC_H}", "-framerate", fps, "-i", str(path)]


def labels_work():
    try:
        run("ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "lavfi", "-i", "color=c=black:s=64x64:d=0.04",
            "-vf", drawtext("x"), "-f", "null", "-")
        return True
    except (RuntimeError, OSError, subprocess.TimeoutExpired):
        return False


GRID_LAYOUT = ["0_0", "w0_0", "0_h0", "w0_h0"]
TAGS = ["-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-color_range", "tv"]


def render(capture, out, root, frames=None, skip=12, looks=None, keep_raw=False, conf=None, log=print):
    names = looks or list(FILM_LOOKS)
    for n in names:
        if n not in FILM_LOOKS:
            raise ValueError(f"unknown look {n}; choose from {', '.join(FILM_LOOKS)}")
    own, meta = capture_settings(capture)
    if conf:
        own = fields(conf.read_text())
    out.mkdir(parents=True, exist_ok=True)
    work = out / ".work"
    work.mkdir(exist_ok=True)
    (out / "settings").mkdir(exist_ok=True)
    exe = build_replay(root)
    note = f"the capture's own settings from {meta.name}" if meta and not conf else (
        f"settings from {conf}" if conf else "no .meta next to the capture: the picture's defaults (use --conf)"
    )
    log(f"{capture.name}: {note}")
    procs = {}
    for name in names:
        cf = out / "settings" / f"{name}.conf"
        cf.write_text(look_conf(own, FILM_LOOKS[name][1]))
        procs[name] = subprocess.Popen(
            [str(exe), "-i", str(capture), "-c", str(cf), "-o", str(work / f"{name}.nv12"), "-s", str(skip)],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
    numbers = {}
    for name, p in procs.items():
        o, e = p.communicate()
        if p.returncode:
            raise RuntimeError(f"{name}: {e.strip() or o.strip() or p.returncode}")
        numbers[name] = parse_numbers(o)
    counts = {int(v["fields_kept"]) for v in numbers.values()}
    count = min(counts)
    fps = next(iter(numbers.values()))["fps"]
    sizes = {(work / f"{n}.nv12").stat().st_size // (PIC_W * PIC_H * 3 // 2) for n in names}
    count = min(count, *sizes)
    text = labels_work()
    if not text:
        log("ffmpeg has no usable font: the videos and stills carry no labels")
    label = (lambda t: drawtext(t) + ",") if text else (lambda t: "")
    pool = ThreadPoolExecutor(max_workers=os.cpu_count() or 4)
    jobs = []

    def go(*argv):
        jobs.append(pool.submit(ffmpeg, *argv))

    for n in names:
        go(*rawin(work / f"{n}.nv12", fps), "-vf", label(FILM_LOOKS[n][0]) + "format=yuv420p",
           "-c:v", "libx264", "-crf", "14", "-preset", "veryfast", *TAGS, "-movflags", "+faststart", str(out / f"{n}.mp4"))
    if len(names) > 1:
        parts = [f"[{i}:v]scale=960:720,{label(FILM_LOOKS[n][0])}setsar=1[v{i}]" for i, n in enumerate(names)]
        stack = "".join(f"[v{i}]" for i in range(len(names)))
        layout = "|".join(GRID_LAYOUT[: len(names)])
        go(*sum((rawin(work / f"{n}.nv12", fps) for n in names), []),
           "-filter_complex", ";".join(parts) + f";{stack}xstack=inputs={len(names)}:layout={layout}:fill=black,format=yuv420p[g]",
           "-map", "[g]", "-c:v", "libx264", "-crf", "16", "-preset", "veryfast", *TAGS, "-movflags", "+faststart", str(out / "grid.mp4"))
    for j in jobs:
        j.result()
    pool.shutdown()
    stills = out / "stills"
    stills.mkdir(exist_ok=True)
    chosen = pick_frames(count, frames)
    rgb = f"in_range=tv:in_color_matrix=bt709:out_range=pc"
    for k in chosen:
        for n in names:
            ffmpeg(*rawin(work / f"{n}.nv12", fps), "-vf", f"select='eq(n,{k})',scale={rgb},format=rgb24",
                   "-frames:v", "1", "-fps_mode", "passthrough", str(stills / f"{n}-f{k}.png"))
        if len(names) > 1:
            parts = [f"[{i}:v]select='eq(n,{k})',scale=720:540:{rgb},format=rgb24,{label(FILM_LOOKS[n][0] + '  f' + str(k))}setsar=1[v{i}]"
                     for i, n in enumerate(names)]
            stack = "".join(f"[v{i}]" for i in range(len(names)))
            layout = "|".join(GRID_LAYOUT[: len(names)])
            ffmpeg(*sum((rawin(work / f"{n}.nv12", fps) for n in names), []),
                   "-filter_complex", ";".join(parts) + f";{stack}xstack=inputs={len(names)}:layout={layout}:fill=black[g]",
                   "-map", "[g]", "-frames:v", "1", "-fps_mode", "passthrough", str(stills / f"compare-f{k}.png"))
    if not keep_raw:
        shutil.rmtree(work)
    table = numbers_table(capture, note, names, numbers, skip)
    (out / "numbers.txt").write_text(table)
    (out / "numbers.json").write_text(json.dumps({"capture": capture.name, "settings": note, "looks": numbers}, indent=2) + "\n")
    return {"out": str(out), "frames": chosen, "fields_used": count, "numbers": table}


NUMBER_COLUMNS = [
    ("mean_y", "mean Y"), ("sd_y", "contrast (sd Y)"), ("p1_y", "Y p1"), ("p99_y", "Y p99"),
    ("clipped_black_pct", "black <=2 %"), ("clipped_white_pct", "white >=253 %"), ("chroma_mean", "chroma mean"),
]


def numbers_table(capture, note, names, numbers, skip):
    first = numbers[names[0]]
    head = (
        f"{capture.name}: {first['signal_s']} s, {first['fields']} fields ({first['standard']}), "
        f"the first {skip} left out, {first['fields_kept']} measured\n{note}\n"
        "Y is Rec.709 video range (16 black, 235 white); chroma is the mean distance of Cb/Cr from 128.\n\n"
    )
    width = max(len(FILM_LOOKS[n][0]) for n in names) + 2
    rows = [" " * width + "".join(f"{label:>17}" for _, label in NUMBER_COLUMNS)]
    for n in names:
        rows.append(FILM_LOOKS[n][0].ljust(width) + "".join(f"{float(numbers[n][k]):>17.2f}" for k, _ in NUMBER_COLUMNS))
    return head + "\n".join(rows) + "\n"



def film_main(a, p):
    root = Path(__file__).resolve().parents[1]
    cfg = json.loads((root / "contract.json").read_text())["iqcap"]
    if a.cmd == "film-render":
        info = render(
            a.capture, a.out, root, frames=a.frames, skip=a.skip, looks=a.looks,
            keep_raw=a.keep_raw, conf=a.conf, log=lambda m: print(m, file=sys.stderr),
        )
        print(info["numbers"])
        print(f"{a.out}: grid.mp4, one mp4 per look, stills/compare-f*.png (frames {info['frames']}), numbers.txt")
        return 0
    dev = Goggles(os.environ.get("TG", "tg"), a.goggles)
    if a.action == "start":
        info = film_start(dev, cfg, a.ms, a.every, a.keep, a.dest)
        notes = info.pop("note")
    elif a.action == "stop":
        info, notes = film_stop(dev, cfg), []
    elif a.action == "status":
        info, notes = film_status(dev, cfg), []
    else:
        if not a.out:
            p.error("pull needs --out")
        info, notes = film_pull(dev, cfg, a.out), []
        if info["failed"]:
            print(json.dumps(info, indent=2))
            return 1
    if a.json:
        print(json.dumps({**info, "notes": notes}))
    else:
        print(json.dumps(info, indent=2))
        for n in notes:
            print(n, file=sys.stderr)
    return 0


def main():
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="Examples:\n  iq.py record --goggles NAME --ms 500 --out captures\n"
        "  iq.py record --goggles NAME --sd\n  iq.py pull --goggles NAME --sd ID --out captures\n"
        "  iq.py inspect captures/iq-ID/iq-ID.iqp\n"
        "  iq.py film-capture start --goggles NAME      (before flying; stop, status, pull --out DIR)\n"
        "  iq.py film-render DIR/iq-ID/iq-ID.iqp --out compare\n"
        "Set TG to the tg executable with goggles support.",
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
    fc = commands.add_parser(
        "film-capture",
        help="while flying, a capture every N s on the card (else RAM), to compare the Film look afterwards",
    )
    actions = fc.add_subparsers(required=True, dest="action")
    for action in ("start", "stop", "status", "pull"):
        sub = actions.add_parser(action)
        sub.add_argument("--json", action="store_true")
        sub.add_argument("--goggles", required=True, help="four hex digits from tg goggles")
        if action == "start":
            sub.add_argument("--ms", type=int, default=3000, help="length of a capture (default 3000, the most)")
            sub.add_argument("--every", type=int, default=20, help="seconds from one capture to the next (default 20)")
            sub.add_argument("--keep", type=int, default=2, help="RAM only: captures kept (about 93 MB each)")
            sub.add_argument("--dest", choices=("auto", "sd", "ram"), default="auto")
        if action == "pull":
            sub.add_argument("--out", type=Path, help="host directory; captures already there are skipped")
    fr = commands.add_parser(
        "film-render", help="decode a capture on this host once per look: Film Off, Soft, Strong, stock"
    )
    fr.add_argument("capture", type=Path)
    fr.add_argument("--out", type=Path, required=True)
    fr.add_argument("--frames", type=lambda t: [int(x) for x in t.split(",")], help="pictures to put side by side, e.g. 30,60 (default: three spread over the capture)")
    fr.add_argument("--skip", type=int, default=12, help="fields left out while the decoder locks (default 12)")
    fr.add_argument("--looks", type=lambda t: t.split(","), help="comma list of film-off,film-soft,film-strong,stock")
    fr.add_argument("--conf", type=Path, help="settings (analog.conf lines) when the capture has no .meta")
    fr.add_argument("--keep-raw", action="store_true", help="keep the decoded NV12 pictures in OUT/.work")
    a = p.parse_args()
    try:
        if a.cmd in ("film-capture", "film-render"):
            return film_main(a, p)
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
            json.dumps({"error": str(e)}) if getattr(a, "json", False) else f"error: {e}", file=sys.stderr
        )
        return 1
    print(json.dumps(info, indent=None if a.json else 2))
    return 0 if info.get("usable", info.get("continuous", True)) else 3


if __name__ == "__main__":
    sys.exit(main())
