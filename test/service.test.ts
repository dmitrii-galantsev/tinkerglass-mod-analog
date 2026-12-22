// The service that looks after the radio, on the host with a pretended radio: crashes, hangs, a stop
// at any moment and a killed service all end with the radio back in its stock state.
// Run: pnpm test (or tsx --test mods/analog/test/service.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { readFileSync, rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-service-");

before(() => {
  for (const [src, out] of [["service_test.c", "service_test"], ["pick_test.c", "pick_test"]]) {
    execFileSync("cc", [
      "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE", "-I", join(DIR, "../../../device/sdk"),
      "-o", join(BIN, out), join(DIR, src),
      ...(src === "pick_test.c" ? [join(DIR, "../view/logstamp.c")] : []), "-lpthread",
    ], { stdio: "inherit" });
  }
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the radio always ends up stock", () => {
  const r = spawnSync(join(BIN, "service_test"), { encoding: "utf8", timeout: 60_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("a pick reaches the picture child in a fifth of the poll period", () => {
  const r = spawnSync(join(BIN, "pick_test"), { encoding: "utf8", timeout: 30_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
  assert.match(r.stderr ?? "", /^\[\d+\.\d{3}\] service pick: set-mode line written to picture child spawned: \d+ ms$/m);
  assert.match(r.stderr ?? "", /^\[\d+\.\d{3}\] service: t=\d+ back to digital$/m);
});

test("the Audience is declared: bin, menu entry after the ones C code counts, settings, contract values", () => {
  const mod = JSON.parse(readFileSync(join(DIR, "../mod.json"), "utf8"));
  const contract = JSON.parse(readFileSync(join(DIR, "../contract.json"), "utf8")).audience;
  assert.deepEqual(mod.build.bins.audience, { src: ["audience_ui.c"], use: ["ui"] });
  const entries: { run: string; label: string }[] = mod.menu;
  assert.equal(entries[0].run, "channels");
  assert.equal(entries[1].run, "quickbar");               // "analog.<n>" in quickkey.c, quickbar.c, stock_ui.c
  assert.deepEqual(entries.filter((e) => e.run === "audience").map((e) => e.label), ["Audience"]);
  // the mod's page lists entries by priority, lower first: the channel list stays the first row
  const priority = (run: string) => (entries.find((e) => e.run === run) as { priority?: number }).priority ?? 500;
  assert.ok(priority("audience") > priority("channels"), "the Audience is listed above the channel list");
  assert.equal(mod.sections.audience.label, "Audience");
  const c = mod.config;
  assert.deepEqual(c.audience_channels.options, ["Live", "Detected", "Raceband", "Fatshark", "Boscam A", "Boscam B", "Boscam E"]);
  assert.equal(c.audience_channels.default, "Live");
  assert.deepEqual(c.audience_tiles.options, ["1", "2", "4", "8"]);
  assert.equal(c.audience_tiles.default, "4");
  assert.deepEqual(c.audience_dwell.options, ["Snapshot", "Smooth"]);
  assert.equal(c.audience_dwell.default, "Snapshot");
  assert.equal(c.audience_colour.type, "bool");
  assert.equal(c.audience_colour.default, true);
  for (const k of ["audience_channels", "audience_tiles", "audience_dwell", "audience_colour"]) assert.equal(c[k].section, "audience", k);
  assert.equal(mod.version, "0.8.1+tg.28");
  assert.deepEqual(contract, {
    $comment: contract.$comment, socket: "audience.sock", status: "audience.status", magic: 0x54474155, version: 1,
    tiles_max: 8, width: 320, height: 240, clients_max: 4, min_hop_ms: 100, dwell_ms: 90, dwell_smooth_ms: 120, mosaic_fps: 5,
  });
});
