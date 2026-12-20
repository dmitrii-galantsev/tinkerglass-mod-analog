// SPDX-License-Identifier: AGPL-3.0-or-later
import { readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { genModHeader } from "../../../host/cli/src/gen.ts";

/** One goggles model's generated header, whatever model the last build was for. */
export function contractOf(bin: string, platform: "zv902" | "zv300"): string {
  const path = join(bin, `${platform}.h`);
  const contract = JSON.parse(readFileSync(new URL("../contract.json", import.meta.url), "utf8"));
  writeFileSync(path, genModHeader("analog", contract, platform));
  return path;
}

export const g3Contract = (bin: string): string => contractOf(bin, "zv902");
