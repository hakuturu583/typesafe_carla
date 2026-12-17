// Runs a Python script in Pyodide (Node) against the Pyodide build:
// typesafe_carla.carla -> LibCarla's client -> in-process transport ->
// mini-carla, all in one wasm module.
//
//   node pyodide/tests/smoke.mjs <wheel> [--with <wheel>]... [--env NAME=VALUE]... [script.py]
//
// The script defaults to slice.py beside this file; it prints its result
// as a JSON line (compare_native.py compares it with a native run).
// `--with` unpacks another wheel first (the package's pure-Python
// dependencies, typing-extensions: there is no network for micropip).
// Needs the `pyodide` npm package (the version the wheel was built for).
import { loadPyodide } from "pyodide";
import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

const args = process.argv.slice(2);
const wheels = [args[0]];
const env = {};
let script = join(dirname(fileURLToPath(import.meta.url)), "slice.py");
for (let i = 1; i < args.length; i++) {
  if (args[i] === "--with") {
    wheels.push(args[++i]);
  } else if (args[i] === "--env") {
    const [k, ...v] = args[++i].split("=");
    env[k] = v.join("=");
  } else {
    script = args[i];
  }
}

const py = await loadPyodide({ stdout: (s) => console.log(s), stderr: (s) => console.error(s) });
// No micropip (and no network): unpack the wheels into site-packages, which
// also loads their shared libraries.
for (const w of wheels) {
  py.unpackArchive(new Uint8Array(readFileSync(w)), "wheel");
}
py.globals.set("tsc_env", py.toPy(env));
py.runPython("import os; os.environ.update(tsc_env); del tsc_env");
py.runPython(readFileSync(script, "utf8"), { filename: script });
