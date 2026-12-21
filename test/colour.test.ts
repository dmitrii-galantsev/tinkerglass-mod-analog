// The analog decoder's colour killer on synthetic NTSC and PAL signals over the FM phase stream: a burst of 0.35x
// to 0.55x of nominal (what the link leaves of an FPV camera's burst) must give colour on every line of
// the picture, and no burst must stay grey, with or without noise. Fine detail next to it must survive the colour filter.
// With much noise the weak-signal path must take most of the colour noise and grain out and keep the colour, with
// little noise it must stay off; its colour stage is the same with NEON (the goggles' build, in qemu-aarch64).
// Run: pnpm test (or tsx --test mods/analog/test/colour.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { hostC, linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-colour-");

before(() => {
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "colour_test"), join(DIR, "colour_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("a weak burst is colour on the whole picture, no burst stays grey", () => {
  const r = spawnSync(join(BIN, "colour_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the weak-signal colour stage is the same with NEON", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const bin = join(BIN, "colour_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-std=gnu11", "-static", "-o", bin, join(DIR, "colour_test.c"), "-lm"], { stdio: "inherit" });
  const r = spawnSync("qemu-aarch64", [bin, "kernel"], { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, `the C test failed under qemu:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
