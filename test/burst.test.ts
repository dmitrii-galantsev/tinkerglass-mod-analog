// The NTSC colour reference that is followed over lines on a weak signal (burst_ref in view/fm_cvbs_demod.c): on made-up
// bursts it must hold the hue through a crystal's offset, sway, jumps and gaps, keep the drift bounded in noise, and
// give no colour on snow or without a burst. In the whole decoder it must steady the rows' hue against the mean of two
// bursts (CVBS_BURST_REF=0), and leave a strong signal and PAL as they were, bit for bit.
// Run: pnpm test (or tsx --test mods/analog/test/burst.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { hostC, linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = process.platform === "darwin" ? hostC : linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-burst-");

function run(bin: string, ...args: string[]): string {
  const r = spawnSync(join(BIN, bin), args, { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  return r.stdout.trim();
}

before(() => {
  for (const [bin, flags] of [["burst_test", []], ["burst_test_off", ["-DCVBS_BURST_REF=0"]]] as [string, string[]][]) {
    execFileSync("cc", ["-O2", "-Wall", "-Wextra", "-std=gnu11", ...flags, "-o", join(BIN, bin), join(DIR, "burst_test.c"), "-lm"], { stdio: "inherit" });
  }
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the reference holds through drift, sway, jumps, gaps and noise, and gives no colour without a burst", () => {
  run("burst_test");
});

test("in the decoder the rows' hue is steadier than with two lines' bursts", () => {
  const on = Number(run("burst_test", "rows")), off = Number(run("burst_test_off", "rows"));
  assert.ok(off > 8, `the signal is weak: ${off} degrees`);
  assert.ok(on < 0.5 * off, `${on} degrees, ${off} without`);
});

test("a strong signal and PAL are decoded as without it, bit for bit", () => {
  assert.equal(run("burst_test", "hash"), run("burst_test_off", "hash"));
});
