// The analog decoder's click filters (one sample of frequency far outside its neighbours' range: their mean; one sample of
// phase thrown off and back: midway) and steady_black, on their own and through the decoder (a synthetic NTSC picture),
// and that a clean picture is not touched.
// Run: pnpm test (or tsx --test mods/analog/test/despike.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdtempSync, rmSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { hostC, linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = mkdtempSync(join(tmpdir(), "tg-despike-"));

before(() => {
  execFileSync("cc", [
    "-O2", "-Wall", "-Wextra", "-std=gnu11",
    "-o", join(BIN, "despike_test"), join(DIR, "despike_test.c"), "-lm",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("clicks and phase impulses are removed, back porch clicks do not move lines, clean pictures are left alone", () => {
  const r = spawnSync(join(BIN, "despike_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

// The goggles build the decoder with NEON: the same checks there (single samples and phase impulses against plain C),
// in qemu-aarch64
const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the NEON click filters give the plain code's samples", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const bin = join(BIN, "despike_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", "-std=gnu11", "-static", "-o", bin, join(DIR, "despike_test.c"), "-lm"], { stdio: "inherit" });
  const r = spawnSync("qemu-aarch64", [bin], { encoding: "utf8", timeout: 600000 });
  assert.equal(r.status, 0, `the C test failed under qemu:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});
