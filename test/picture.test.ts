// The analog picture's scaler on the host: flat colours stay exact, the two fields line up, nothing is
// written outside the picture, and a noisy sync does not change which field is which.
// Run: pnpm test (or tsx --test mods/analog/test/picture.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { hostC, linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-picture-");

before(() => {
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "picture_test"), join(DIR, "picture_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("color burst amplitude tracks its measured phasor at low deviation", () => {
  const exe = join(BIN, "burst_gain_test");
  execFileSync("cc", ["-O3", "-std=gnu11", join(DIR, "burst_gain_test.c"), "-lm", "-o", exe]);
  execFileSync(exe);
});

test("field to picture", () => {
  const r = spawnSync(join(BIN, "picture_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

// The goggles build the scaler with NEON: the same checks and checksums there, in qemu-aarch64
const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("field to picture with NEON", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const bin = join(BIN, "picture_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-std=gnu11", "-static", "-o", bin, join(DIR, "picture_test.c"), "-lm"], { stdio: "inherit" });
  const r = spawnSync("qemu-aarch64", [bin], { encoding: "utf8", timeout: 600000 });
  assert.equal(r.status, 0, `the C test failed under qemu:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
