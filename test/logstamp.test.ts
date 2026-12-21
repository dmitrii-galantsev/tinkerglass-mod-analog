// service.log lines carry the monotonic clock: the service's, the picture's and everything the libraries print.
// Run: pnpm test (or tsx --test mods/analog/test/logstamp.test.ts)
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { readFileSync, rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { linuxC } from "../../../host/testing.ts";
import { fileURLToPath } from "node:url";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-analog-logstamp-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-std=gnu11", "-D_GNU_SOURCE", "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "logstamp_test"), join(DIR, "logstamp_test.c"), "-lpthread",
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("every service.log line is whole and stamped when it was made, from any writer", () => {
  const r = spawnSync(join(BIN, "logstamp_test"), { encoding: "utf8", timeout: 30_000 });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

test("DJI's lines have their own file from the contract; the Logs screen keeps showing ours", () => {
  const c = JSON.parse(readFileSync(join(DIR, "../contract.json"), "utf8")).service_log;
  const m = JSON.parse(readFileSync(join(DIR, "../mod.json"), "utf8"));
  assert.deepEqual(JSON.stringify(m).match(/"file": ?"service[^"]*"/g)?.map((x) => x.replace(/.*: ?"|"/g, "")), [c.file]);
  assert.notEqual(c.dji_file, c.file);
  assert.ok(c.dji_bytes < 262144);
});
