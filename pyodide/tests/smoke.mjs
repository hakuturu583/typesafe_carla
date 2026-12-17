// End-to-end slice in Pyodide (Node): typesafe_carla.carla -> LibCarla's
// client -> in-process transport -> mini-carla, all in one wasm module.
//
//   node pyodide/tests/smoke.mjs <wheel>
// Needs the `pyodide` npm package (the version the wheel was built for).
// Prints slice.py's JSON line (compare_native.py compares it with a native run).
import { loadPyodide } from "pyodide";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const wheel = process.argv[2];
const py = await loadPyodide({ stdout: (s) => console.log(s), stderr: (s) => console.error(s) });
// No micropip (and no network): unpack the wheel into site-packages, which
// also loads its shared libraries.
py.unpackArchive(new Uint8Array(readFileSync(wheel)), "wheel");
const here = dirname(fileURLToPath(import.meta.url));
py.runPython(readFileSync(join(here, "slice.py"), "utf8"));
