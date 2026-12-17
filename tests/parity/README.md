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
