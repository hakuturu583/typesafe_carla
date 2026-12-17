# Parity with the Codon-built package

`fixtures/trace_1.0.json` is `trace.py`'s output from typesafe-carla 0.15.2,
the last release whose CPython package was built with Codon (`_carla.so`),
against mini-carla 0.15.2 (`--sync --fixed-delta 0.05`, CARLA ref 1.0).
`fixtures/bench_codon_0.15.2.json` is `bench.py`'s, on the machine the
migration was done on (microseconds per call).

```sh
python tests/parity/run_trace.py --mini-carla <mini-carla> --out new.json
python tests/parity/compare.py tests/parity/fixtures/trace_1.0.json new.json
python tests/parity/run_trace.py --mini-carla <mini-carla> --script bench.py
```

`compare.py` lists every difference; the ones the typed package makes on
purpose (an API the Codon package lacked) are listed in it, each with why.

The fixture's sensor sections hold every message a listener received (it was
regenerated when `trace.py` stopped losing them to a `NameError` in its
callback); they are compared for the frames both runs have.

`pyodide/tests/compare_native.py` runs `trace.py` natively and in Pyodide and
compares the two with `compare.py --pyodide`: exact, except for lists in
`std::unordered_map` order (`UNORDERED`, compared as multisets) and floats
derived from libm (`LIBM_TOLERANCE`: 4 ulps; 2 float32 ulps observed). Both
tables say why.
