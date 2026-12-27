// Two antennas' phase bytes combined on the goggles (view/pair.c) against one, on a simulated FM signal
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { existsSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { test } = linuxC;
const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-combine-");

test("packed USB frames fit the 64 KiB output buffer for every sample count and format", () => {
  const bin = join(BIN, "packed_frame_test");
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-o", bin, join(DIR, "packed_frame_test.c")], { stdio: "inherit" });
  execFileSync(bin, [], { stdio: "inherit" });
});

test("two antennas combined on the goggles: 3 dB with equal ones, nothing lost without the second", () => {
  const bin = join(BIN, "pair_test");
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-o", bin, join(DIR, "pair_test.c"), join(DIR, "../view/pair.c"), "-lm"], { stdio: "inherit" });
  const r = spawnSync(bin, { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, r.stdout + r.stderr);
  assert.match(r.stdout, /pair: ok/);
});


// The hook's two-phase loops are ARM assembly (iq_pack.h): built for ARM and run in qemu-arm, where both are installed
const haveArm = ["arm-none-eabi-gcc", "qemu-arm"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the hook's two-phase loops in ARM assembly give the bytes of their C", { skip: haveArm ? false : "needs arm-none-eabi-gcc and qemu-arm" }, () => {
  const bin = join(BIN, "ph8x2_asm");
  execFileSync("arm-none-eabi-gcc", ["-march=armv7-a", "-mthumb", "-mfloat-abi=soft", "-O2", "-ffreestanding", "-nostdlib", "-nostartfiles",
    "-static", "-o", bin, join(DIR, "ph8x2_asm.c"), "-lgcc"], { stdio: "inherit" });
  const r = spawnSync("qemu-arm", [bin], { encoding: "utf8", timeout: 60000 });
  assert.equal(r.status, 0, "assembly and C differ");
});

test("four antennas' 8-bit I/Q combined (view/mrc4.c) gain about 6 dB over one, and lose nothing to weak ones", () => {
  const bin = join(BIN, "mrc4_test");
  execFileSync("cc", ["-O2", "-std=gnu11", "-o", bin, join(DIR, "mrc4_test.c"), join(DIR, "..", "view", "mrc4.c"), "-lm"], { stdio: "inherit" });
  const r = spawnSync(bin, [], { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, r.stdout);
});

// The goggles build mrc4.c with NEON: the same phase bytes as the plain loop (a checksum of every one), in qemu-aarch64
const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the NEON combine of four antennas gives the plain loop's bytes", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const host = join(BIN, "mrc4_test"), a64 = join(BIN, "mrc4_test_a64");
  if (!existsSync(host)) execFileSync("cc", ["-O2", "-std=gnu11", "-o", host, join(DIR, "mrc4_test.c"), join(DIR, "..", "view", "mrc4.c"), "-lm"], { stdio: "inherit" });
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-std=gnu11", "-static", "-o", a64, join(DIR, "mrc4_test.c"), join(DIR, "..", "view", "mrc4.c"), "-lm"], { stdio: "inherit" });
  const sum = (out: string) => /checksum ([0-9a-f]+)/.exec(out)?.[1];
  const h = spawnSync(host, [], { encoding: "utf8", timeout: 120000 }), a = spawnSync("qemu-aarch64", [a64], { encoding: "utf8", timeout: 600000 });
  assert.ok(sum(h.stdout), h.stdout);
  assert.equal(sum(a.stdout), sum(h.stdout));
});

// The low-pass before the phase (view/iqlp.c) and mrc4_iq: the same phase bytes as mrc4_phase, 3 samples late, any
// frame size; less noise in the phase; and the NEON build's bytes are the plain one's
test("the low-pass on four antennas' combined I/Q, plain and NEON", () => {
  const host = join(BIN, "iqlp_test");
  const src = [join(DIR, "iqlp_test.c"), join(DIR, "..", "view", "iqlp.c"), join(DIR, "..", "view", "mrc4.c")];
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", "-o", host, ...src, "-lm"], { stdio: "inherit" });
  const h = spawnSync(host, [], { encoding: "utf8", timeout: 120000 });
  assert.equal(h.status, 0, h.stdout + h.stderr);
  if (!haveA64) return;
  const a64 = join(BIN, "iqlp_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-std=gnu11", "-static", "-o", a64, ...src, "-lm"], { stdio: "inherit" });
  const a = spawnSync("qemu-aarch64", [a64], { encoding: "utf8", timeout: 600000 });
  assert.equal(a.status, 0, a.stdout + a.stderr);
  const sum = (out: string) => /checksum ([0-9a-f]+)/.exec(out)?.[1];
  assert.equal(sum(a.stdout), sum(h.stdout));
});
