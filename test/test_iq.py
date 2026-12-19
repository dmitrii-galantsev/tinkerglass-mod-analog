import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import iq


def frame(seq, fmt, n, payload, lost=0):
    return iq.HEADER.pack(b"IQP1", seq, fmt, 0, n, 0, lost) + bytes(payload)


class Local:
    def shell(self, cmd, timeout=15):
        return subprocess.check_output(
            ["sh", "-c", cmd], text=True, stderr=subprocess.PIPE
        ).strip()

    def pull(self, remote, local):
        shutil.copyfile(remote, local)


class TestCapture(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.cfg = {
            "dir": str(self.root / "ram"),
            "sd_dir": str(self.root / "sd"),
            "min_ms": 100,
            "max_ms": 3000,
        }
        self.ident = "abcdef0123456789"
        for k in ("dir", "sd_dir"):
            Path(self.cfg[k]).mkdir()

    def test_formats_and_sequence_wrap(self):
        f = self.root / "sample.iqp"
        f.write_bytes(
            b"".join(
                frame((65534 + i) % 65536, typ | 0x20, 3, length)
                for i, (typ, length) in enumerate(
                    [(1, 3), (2, 3), (3, 10), (4, 24), (5, 22)]
                )
            )
        )
        info = iq.inspect(f)
        self.assertEqual(info["samples"], 15)
        self.assertEqual(info["formats"]["IQ8_MRC4"], 1)
        self.assertTrue(info["continuous"])

    def test_gap_and_pause(self):
        f = self.root / "sample.iqp"
        f.write_bytes(frame(1, 0x85, 0, 0, 12) + frame(3, 5, 1, 18))
        info = iq.inspect(f)
        self.assertEqual(
            (info["lost"], info["pauses"], info["sequence_gaps"]), (12, 1, 1)
        )
        self.assertFalse(info["continuous"])

    def test_refuse_bad_inputs(self):
        f = self.root / "bad.iqp"
        for data in [
            b"",
            b"IQ",
            frame(2, 5, 4, 23),
            frame(3, 7, 3, 3),
            frame(0, 4, 6000, 0),
        ]:
            f.write_bytes(data)
            with self.assertRaises(ValueError):
                iq.inspect(f)

    def test_busy_request(self):
        root = Path(self.cfg["dir"])
        (root / (self.ident + ".status")).write_text("state=done\n")
        iq.record(Local(), self.cfg, self.ident, 500, "ram")
        with self.assertRaises(subprocess.CalledProcessError):
            iq.record(Local(), self.cfg, self.ident, 600, "sd")
        self.assertEqual(
            (root / "iqcap.req").read_text(), f"id={self.ident} ms=500 dest=ram\n"
        )

    def test_transfer_never_removes_sd_and_only_frees_verified_ram(self):
        for dest in ("sd", "ram"):
            prefix = "iq-" if dest == "sd" else ""
            base = self.root / dest / (prefix + self.ident)
            out = self.root / ("out-" + dest)
            base.with_suffix(".iqp").write_bytes(frame(0, 5, 3, 22))
            base.with_suffix(".idx").write_bytes(bytes(24))
            meta = base.with_suffix(".meta")
            meta.write_text(
                "bytes=37\nframes=1\nsamples=3\nlost=0\nresult=clean\nsynced_pct=100\n"
            )
            with self.assertRaises(ValueError):
                iq.transfer(Local(), self.cfg, self.ident, dest, out)
            self.assertTrue(meta.exists())
            meta.write_text(meta.read_text().replace("37", "38"))
            info = iq.transfer(Local(), self.cfg, self.ident, dest, out)
            self.assertTrue(info["usable"])
            self.assertEqual(meta.exists(), dest == "sd")
            self.assertTrue(Path(info["path"]).exists())
            with self.assertRaises(FileExistsError):
                iq.transfer(Local(), self.cfg, self.ident, dest, out)

    def test_ambiguous_pair(self):
        devices = '{"goggles":[{"id":"abcd","transportId":"1"},{"id":"abcd","transportId":"2"}]}'
        with (
            patch.object(iq, "run", return_value=devices),
            self.assertRaises(ValueError),
        ):
            iq.Goggles("tg", "abcd")


class Responder(threading.Thread):
    """Stands in for the picture's iqcap thread: takes iqcap.req, answers, makes the files."""

    def __init__(self, cfg, fail=None):
        super().__init__(daemon=True)
        self.cfg, self.fail, self.stop, self.seen = cfg, fail, False, []

    def say(self, ident, text):
        d = Path(self.cfg["dir"])
        (d / ".s.tmp").write_text(text)
        (d / ".s.tmp").rename(d / (ident + ".status"))

    def run(self):
        d = Path(self.cfg["dir"])
        while not self.stop:
            time.sleep(0.1)
            req = d / "iqcap.req"
            if not req.exists():
                continue
            text = req.read_text()
            req.unlink()
            f = iq.fields(text.replace(" ", "\n"))
            ident, dest = f["id"], f["dest"]
            self.seen.append(dest)
            if self.fail:
                self.say(ident, f"state=failed\nreason={self.fail}\n")
                continue
            if dest == "sd":
                base = Path(self.cfg["sd_dir"]) / ("iq-" + ident)
            else:
                base = d / ident
            for ext in (".iqp", ".idx", ".meta"):
                base.with_suffix(ext).write_bytes(b"x" * 10)
            self.say(ident, "state=done\n")


class TestFilmLoop(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.cfg = {
            "dir": str(self.root / "ram"),
            "sd_dir": str(self.root / "sd" / "TINKERGLASS" / "IQ"),
            "sd_mount": "/fake/card",
            "min_ms": 100,
            "max_ms": 3000,
            "sd_margin_bytes": 256 << 20,
        }
        Path(self.cfg["dir"]).mkdir()
        Path(self.cfg["sd_dir"]).mkdir(parents=True)
        self.mounts = self.root / "mounts"
        self.mounts.write_text("x /fake/card vfat rw 0 0\n")
        self.dev = Local()

    def launch(self, dest, keep=2, mounts=None):
        out = self.dev.shell(
            iq.film_launch_command(
                self.cfg, 500, 2, keep, dest, str(mounts or self.mounts)
            )
        )
        self.assertTrue(out.startswith("started"), out)
        self.addCleanup(lambda: iq.film_stop(self.dev, self.cfg, wait=20))

    def responder(self, **kw):
        r = Responder(self.cfg, **kw)
        r.start()
        self.addCleanup(lambda: setattr(r, "stop", True))
        return r

    def log(self):
        return (Path(self.cfg["dir"]) / "film.log").read_text()

    def test_card_captures_stop_and_nothing_else_written(self):
        r = self.responder()
        self.launch("auto")
        time.sleep(5)
        self.assertEqual(iq.film_stop(self.dev, self.cfg)["state"], "stopped")
        sd = list(Path(self.cfg["sd_dir"]).glob("iq-*.iqp"))
        self.assertGreaterEqual(len(sd), 2)
        self.assertEqual(set(r.seen), {"sd"})
        self.assertIn("ok ", self.log())
        self.assertIn("stopped: stop", self.log())
        left = {p.name for p in Path(self.cfg["dir"]).iterdir()}
        self.assertLessEqual(left, {"film.log", "film.ids"})
        self.assertEqual(
            iq.film_stop(self.dev, self.cfg)["state"], "not running"
        )

    def test_ram_ring_keeps_the_last_few(self):
        self.mounts.write_text("")
        self.responder()
        self.launch("auto", keep=2)
        time.sleep(8)
        iq.film_stop(self.dev, self.cfg)
        ram = list(Path(self.cfg["dir"]).glob("*.iqp"))
        self.assertTrue(1 <= len(ram) <= 2, ram)
        self.assertIn("no card", self.log())
        self.assertEqual(list(Path(self.cfg["sd_dir"]).iterdir()), [])

    def test_no_picture_skips_and_leaves_no_request(self):
        self.launch("auto")
        time.sleep(7)
        iq.film_stop(self.dev, self.cfg)
        self.assertIn("no picture", self.log())
        self.assertFalse((Path(self.cfg["dir"]) / "iqcap.req").exists())

    def test_full_card_ends_the_loop(self):
        self.responder(fail="sd_full")
        self.dev.shell(iq.film_launch_command(self.cfg, 500, 2, 2, "sd"))
        time.sleep(2)
        self.assertIn("card full", self.log())
        self.assertFalse((Path(self.cfg["dir"]) / "film.pid").exists())

    def test_second_start_refused(self):
        self.responder()
        self.launch("sd")
        out = self.dev.shell(iq.film_launch_command(self.cfg, 500, 2, 2, "sd"))
        self.assertTrue(out.startswith("running"), out)

    def test_pull_copies_and_never_removes_the_card_files(self):
        out = self.root / "out"
        for ident in ("00000000000000a1", "00000000000000a2"):
            base = Path(self.cfg["sd_dir"]) / ("iq-" + ident)
            base.with_suffix(".iqp").write_bytes(frame(0, 5, 3, 22))
            base.with_suffix(".idx").write_bytes(bytes(24))
            base.with_suffix(".meta").write_text(
                "bytes=38\nframes=1\nsamples=3\nlost=0\nresult=clean\nsynced_pct=100\n"
            )
        first = iq.film_pull(self.dev, self.cfg, out)
        self.assertEqual(len(first["pulled"]), 2)
        self.assertEqual(len(list(Path(self.cfg["sd_dir"]).glob("iq-*"))), 6)
        second = iq.film_pull(self.dev, self.cfg, out)
        self.assertEqual((len(second["pulled"]), len(second["already_there"])), (0, 2))
        self.assertTrue((out / "iq-00000000000000a1" / "iq-00000000000000a1.iqp").exists())

    def test_start_checks(self):
        class NoCard:
            def shell(self, cmd, timeout=15):
                return ""

        with self.assertRaises(ValueError):
            iq.film_start(NoCard(), self.cfg, 3000, 5, 2, "auto")
        with self.assertRaises(ValueError):
            iq.film_start(NoCard(), self.cfg, 5000, 30, 2, "auto")
        with self.assertRaises(RuntimeError):
            iq.film_start(NoCard(), self.cfg, 3000, 20, 2, "sd")

    def test_estimate(self):
        e = iq.film_estimate(64 * 10**9, 3000, 20, 256 << 20)
        self.assertEqual(e["bytes_per_capture"], 93_000_000)
        self.assertEqual(e["captures"], 685)
        self.assertAlmostEqual(e["minutes"], 685 * 20 / 60)
        self.assertEqual(iq.film_estimate(100, 3000, 20, 256 << 20)["captures"], 0)


class TestFilmRender(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_own_settings_come_from_the_meta_and_looks_override_film(self):
        cap = self.root / "iq-abc.iqp"
        cap.write_bytes(b"")
        cap.with_suffix(".meta").write_text(
            "result=clean\nsetting.saturation=130\nsetting.picture_calm=Colour + edges\n"
            "setting.film=Strong\nsetting.picture_tuning=Off\n"
        )
        own, meta = iq.capture_settings(cap)
        self.assertEqual(own["saturation"], "130")
        self.assertEqual(meta.name, "iq-abc.meta")
        conf = iq.fields(iq.look_conf(own, iq.FILM_LOOKS["film-soft"][1]))
        self.assertEqual(
            (conf["film"], conf["picture_tuning"], conf["saturation"], conf["picture_calm"]),
            ("Soft", "On", "130", "Colour + edges"),
        )
        stock = iq.fields(iq.look_conf(own, iq.FILM_LOOKS["stock"][1]))
        self.assertEqual(stock["picture_tuning"], "Off")
        self.assertEqual(iq.capture_settings(self.root / "none.iqp"), ({}, None))

    def test_frames(self):
        self.assertEqual(iq.pick_frames(100, None), [20, 50, 80])
        self.assertEqual(iq.pick_frames(1, None), [0])
        self.assertEqual(iq.pick_frames(10, [3, 99]), [3, 9])

    @unittest.skipUnless(shutil.which(os.environ.get("CC", "cc")), "no C compiler")
    def test_replay_builds_and_refuses_other_formats(self):
        root = Path(iq.__file__).resolve().parents[1]
        with patch.dict(os.environ, {"XDG_CACHE_HOME": str(self.root / "cache")}):
            exe = iq.build_replay(root)
            self.assertEqual(exe, iq.build_replay(root))
        f = self.root / "phase.iqp"
        f.write_bytes(frame(0, 1, 4, 4))
        p = subprocess.run([str(exe), "-i", str(f)], capture_output=True, text=True)
        self.assertEqual(p.returncode, 1)
        self.assertIn("IQ8_MRC4", p.stderr)


if __name__ == "__main__":
    unittest.main()
