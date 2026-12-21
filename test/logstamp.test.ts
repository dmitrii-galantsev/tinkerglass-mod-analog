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

test("the service's own process is the one that stamps (analog_view serve)", () => {
  const view = readFileSync(join(DIR, "../view/view.c"), "utf8");
  assert.match(view, /"serve"\)\) \{\s*logstamp_start\(\);\s*const int r = service\(/);
  assert.match(view, /logstamp_stop\(\);/);
});

test("both picture/scan and N3 panel recovery use the child pipes", () => {
  const service = readFileSync(join(DIR, "../view/service.c"), "utf8");
  assert.deepEqual([...service.matchAll(/logstamp_child\(\);\s*(exec[vl])\(/g)].map(m => m[1]), ["execv", "execl"]);
});

test("every mode's stdout is line-buffered, so the libraries' lines are not flushed in 4 KiB blocks", () => {
  const view = readFileSync(join(DIR, "../view/view.c"), "utf8");
  assert.match(view, /int main\(int argc, char \*\*argv\) \{\s*logstamp_lines\(\);/);
});

test("the file is opened for appending, and whole lines go out in one write", () => {
  assert.match(readFileSync(join(DIR, "../entry.c"), "utf8"), /g_out, O_WRONLY \| O_CREAT \| O_TRUNC \| O_APPEND/);
  for (const f of ["service.c", "load.c"]) assert.doesNotMatch(readFileSync(join(DIR, "../view", f), "utf8"), /fputc\('\\n', stderr\)/);
});

test("DJI's lines have their own file from the contract; the Logs screen keeps showing ours", () => {
  const c = JSON.parse(readFileSync(join(DIR, "../contract.json"), "utf8")).service_log;
  const m = JSON.parse(readFileSync(join(DIR, "../mod.json"), "utf8"));
  assert.deepEqual(JSON.stringify(m).match(/"file": ?"service[^"]*"/g)?.map((x) => x.replace(/.*: ?"|"/g, "")), [c.file]);
  assert.notEqual(c.dji_file, c.file);
  assert.ok(c.dji_bytes < 262144);
});
