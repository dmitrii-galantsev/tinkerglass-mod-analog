// The carrier follower for a weak signal (view/follow.c, setting weak_recovery) on synthetic video with noise: what it gains
// in the decoder, that it is out of the way at a strong signal and without one, gaps, any block size, and that the
// goggles' NEON build gives the plain one's bytes.
// Run: pnpm test (or tsx --test mods/analog/test/follow.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, test } = linuxC;
const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-follow-");
const SRC = [join(DIR, "follow_test.c"), ...["follow.c", "iqlp.c", "fm_cvbs_demod.c"].map((f) => join(DIR, "../view", f))];
const FLAGS = ["-Wall", "-Wextra", "-std=gnu11", "-DCVBS_OUT_YUV", "-ffp-contract=off"];
after(() => rmSync(BIN, { recursive: true, force: true }));

const sum = (out: string) => /checksum ([0-9a-f]+)/.exec(out)?.[1];

test("the carrier follower: gains at a weak signal, the filter's bytes at a strong one and at none, nothing swings", () => {
  const bin = join(BIN, "follow_test");
  execFileSync("cc", ["-O2", ...FLAGS, "-DCVBS_NO_NEON", "-o", bin, ...SRC, "-lm"], { stdio: "inherit" });
  const r = spawnSync(bin, { encoding: "utf8", timeout: 600000 });
  assert.equal(r.status, 0, r.stdout + r.stderr);
  assert.match(r.stdout, /follow: ok/);
});

const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the NEON follower gives the plain one's bytes", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const host = join(BIN, "bytes"), a64 = join(BIN, "bytes_a64");
  execFileSync("cc", ["-O2", ...FLAGS, "-DCVBS_NO_NEON", "-o", host, ...SRC, "-lm"], { stdio: "inherit" });
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", ...FLAGS, "-static", "-o", a64, ...SRC, "-lm"], { stdio: "inherit" });
  const h = spawnSync(host, ["bytes"], { encoding: "utf8", timeout: 120000 });
  const a = spawnSync("qemu-aarch64", [a64, "bytes"], { encoding: "utf8", timeout: 600000 });
  assert.equal(h.status, 0, h.stdout + h.stderr);
  assert.equal(a.status, 0, a.stdout + a.stderr);
  assert.ok(sum(h.stdout), h.stdout);
  assert.equal(sum(a.stdout), sum(h.stdout));
});
