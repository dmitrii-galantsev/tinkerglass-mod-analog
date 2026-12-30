import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import iq


def frame(seq, fmt, n, payload, lost=0):
    return iq.HEADER.pack(b"IQP1", seq, fmt, 0, n, 0, lost) + bytes(payload)


class Local:
    def shell(self, cmd):
        return subprocess.check_output(
            ["sh", "-c", cmd], text=True, stderr=subprocess.PIPE
        )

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


if __name__ == "__main__":
    unittest.main()
