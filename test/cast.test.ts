// view/cast.c on the host: Screen Cast's frame ring over run/analog/cast.sock (contract "cast").
import assert from "node:assert/strict";
import { execFileSync, spawnSync } from "node:child_process";
import { readFileSync, rmSync } from "node:fs";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { linuxC } from "../../../host/testing.ts";
import { tmpDir } from "../../../host/leftovers.ts";

const { after, before, test } = linuxC;

const DIR = resolve(dirname(fileURLToPath(import.meta.url)));
const BIN = tmpDir("tg-cast-");

before(() => {
  execFileSync("cc", [
    "-O1", "-Wall", "-Wextra", "-Werror", "-std=gnu11", "-pthread", "-I", join(DIR, "../view"), "-I", join(DIR, "../../../device/sdk"),
    "-o", join(BIN, "cast_test"), join(DIR, "cast_test.c"), join(DIR, "../view/cast.c"),
  ], { stdio: "inherit" });
});
after(() => rmSync(BIN, { recursive: true, force: true }));

test("the ring is handed over, a field arrives as NV12 at its pace, a removed name comes back, nothing leaks", () => {
  const r = spawnSync(join(BIN, "cast_test"), { encoding: "utf8" });
  assert.equal(r.status, 0, `the C test failed:\n${r.stdout ?? ""}${r.stderr ?? ""}`);
});

// The ring is a sequence lock shared with Screen Cast's reader (bridge/analog.c). A host on x86 never
// reorders these stores, so no run here can catch a missing fence; the order in the source is what is checked.
test("the writer fences after marking a slot busy, before the frame's bytes, and publishes the seq last", () => {
  const src = readFileSync(join(DIR, "../view/cast.c"), "utf8");
  const body = src.slice(src.indexOf("void cast_publish("));
  const at = (re: RegExp) => {
    const m = re.exec(body);
    assert.ok(m, `${re} in cast_publish`);
    return m.index;
  };
  const busy = at(/atomic_store_explicit\(&s->seq, 0,/);
  const fence = at(/atomic_thread_fence\(memory_order_release\)/);
  const pts = at(/s->pts_us = pts_us;/);
  const pixels = at(/from_field\(f,/);
  const done = at(/atomic_store_explicit\(&s->seq, seq, memory_order_release\)/);
  assert.ok(busy < fence && fence < pts && fence < pixels && pixels < done, "seq 0, release fence, the frame, then its seq");
});
