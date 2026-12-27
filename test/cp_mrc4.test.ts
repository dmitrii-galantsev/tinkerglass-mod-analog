// Sparrow2 CP 4-antenna MRC, 8-bit I/Q in and out.
// Run: pnpm test (or tsx --test mods/analog/test/cp_mrc4.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = mkdtempSync(join(tmpdir(), "tg-cp-mrc4-"));

before(() => {
  execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "cp_mrc4_test"), join(DIR, "cp_mrc4_test.c"), "-lm"], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("cp_mrc4: +6 dB 4-antenna gain, weak-antenna immunity, exact bytes at stride 4, no wrap at full scale, nothing lost to rounding a weak signal, each antenna by its own noise, nothing lost after a burst", () => {
  const r = spawnSync(join(BIN, "cp_mrc4_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

// The loop that runs in the radio is ARM assembly: built for ARM and run in qemu-arm, where both are installed
const haveArm = ["arm-none-eabi-gcc", "qemu-arm"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("cp_mrc4: the loop in ARM assembly gives the bytes of its C", { skip: haveArm ? false : "needs arm-none-eabi-gcc and qemu-arm" }, () => {
  const bin = join(BIN, "cp_mrc4_asm");
  execFileSync("arm-none-eabi-gcc", ["-march=armv7-a", "-mthumb", "-mfloat-abi=soft", "-O2", "-ffreestanding", "-nostdlib", "-nostartfiles",
    "-static", "-o", bin, join(DIR, "cp_mrc4_asm.c"), "-lgcc"], { stdio: "inherit" });
  const r = spawnSync("qemu-arm", [bin], { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, "assembly and C differ");
});
