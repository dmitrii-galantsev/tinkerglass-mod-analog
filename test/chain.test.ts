// The cleaner and the decoder as view.c chains them (channel filter and phase, offset, noise steps, the decoder in pieces):
// the goggles' NEON build gives the plain C build's phase bytes and fields, on synthetic NTSC and PAL, clean, with clicks,
// strong and weak, in frames of odd sizes, with each click filter, without the channel filter and with the carrier
// follower.
// Run: pnpm test (or tsx --test mods/analog/test/chain.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { mkdirSync, rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-chain-");
const IN = join(BIN, "in");
const SRC = [join(DIR, "chain_test.c"), ...["iqlp.c", "follow.c", "offset.c", "fm_cvbs_demod.c"].map((f) => join(DIR, "../view", f))];
// No fused multiply-adds: the decoder's float code then rounds alike on both machines
const FLAGS = ["-Wall", "-Wextra", "-std=gnu11", "-DCVBS_OUT_YUV", "-ffp-contract=off"];
const STREAMS = ["ntsc", "pal"].flatMap((s) => ["phase", "clicks", "strong", "weak"].map((k) => `${s}_${k}`));
const RUNS: [string, string[]][] = STREAMS.flatMap((s): [string, string[]][] => [
  [s, []],
  [s, ["-z"]],
  ...(s.endsWith("clicks") ? [[s, ["-k", "1", "-z"]], [s, ["-k", "0"]]] as [string, string[]][] : []),
  ...(s.endsWith("strong") || s.endsWith("weak") ? [[s, ["-L", "0", "-z"]], [s, ["-p", "1"]], [s, ["-p", "1", "-L", "0"]], [s, ["-p", "2"]], [s, ["-p", "2", "-z"]], [s, ["-p", "2", "-L", "0"]], [s, ["-F", "-z"]], [s, ["-F", "-p", "2"]]] as [string, string[]][] : []),
]);

function run(bin: string[], stream: string, opts: string[]): string {
  const r = spawnSync(bin[0], [...bin.slice(1), "run", join(IN, stream), ...opts], { encoding: "utf8", timeout: 120000 });
  assert.equal(r.status, 0, `${stream} ${opts.join(" ")} failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  return r.stdout.trim();
}

before(() => {
  // plain C also where the host is an aarch64 machine itself
  execFileSync("cc", ["-O2", ...FLAGS, "-DCVBS_NO_NEON", "-o", join(BIN, "chain_test"), ...SRC, "-lm"], { stdio: "inherit" });
  mkdirSync(IN);
  execFileSync(join(BIN, "chain_test"), ["gen", IN], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the plain chain decodes the synthetic streams: standard, lines, colour where the signal is clean", () => {
  for (const s of STREAMS) {
    const out = run([join(BIN, "chain_test")], s, []);
    const m = /^fields (\d+) lines (\d+) (NTSC|PAL) colour (\d)/.exec(out);
    assert.ok(m, out);
    assert.equal(m[3], s.startsWith("pal") ? "PAL" : "NTSC", `${s}: ${out}`);
    assert.ok(Number(m[2]) > 4000, `${s}: ${out}`);
    if (s.endsWith("phase") || s.endsWith("strong")) assert.equal(m[4], "1", `${s} has no colour: ${out}`);
  }
});

// view.c's cleaner hands a frame to the decoder a piece at a time, and measures the offset after it
const IQ = STREAMS.filter((s) => s.endsWith("strong") || s.endsWith("weak"));
test("a frame cleaned in pieces gives the same bytes as one cleaned whole", () => {
  for (const s of IQ) {
    for (const opts of [[], ["-z"], ["-L", "0"], ["-F"], ["-F", "-z"]]) {
      assert.equal(run([join(BIN, "chain_test")], s, [...opts, "-p", "1"]), run([join(BIN, "chain_test")], s, opts), `${s} ${opts.join(" ")}`);
    }
  }
});

test("with the offset measured after the frame, the same fields are found", () => {
  // one step of the phase in a few blocks: in noise a line sync is then found or missed elsewhere
  const counts = (out: string) => /^fields (\d+) lines (\d+) (NTSC|PAL) colour (\d)/.exec(out)!.slice(1);
  for (const s of IQ) {
    const whole = counts(run([join(BIN, "chain_test")], s, [])), late = counts(run([join(BIN, "chain_test")], s, ["-p", "2"]));
    assert.deepEqual([late[0], late[2], late[3]], [whole[0], whole[2], whole[3]], s);
    assert.ok(Math.abs(Number(late[1]) - Number(whole[1])) <= 20, `${s}: ${late[1]} lines, ${whole[1]} with the offset measured first`);
  }
});

// The goggles build these with NEON: the same bytes there, in qemu-aarch64
const haveA64 = ["aarch64-linux-gnu-gcc", "qemu-aarch64"].every((t) => spawnSync("sh", ["-c", `command -v ${t}`]).status === 0);
test("the NEON chain gives the plain chain's phase bytes and fields", { skip: haveA64 ? false : "needs aarch64-linux-gnu-gcc and qemu-aarch64" }, () => {
  const a64 = join(BIN, "chain_test_a64");
  execFileSync("aarch64-linux-gnu-gcc", ["-O3", ...FLAGS, "-static", "-o", a64, ...SRC, "-lm"], { stdio: "inherit" });
  for (const [s, opts] of RUNS) {
    assert.equal(run(["qemu-aarch64", a64], s, opts), run([join(BIN, "chain_test")], s, opts), `${s} ${opts.join(" ")}`);
  }
});
