/* The side module's CPython face. typesafe_carla.carla reaches the C ABI
 * (ffi.h) and mini-carla's in-process server (mc_inproc_*) through ctypes
 * (`_loader.py`: ctypes.CDLL of this module), so the module itself defines
 * no functions. It is a CPython extension module only so that Pyodide
 * loads it like any other package binary, and it keeps every entry point
 * ctypes needs in the link: the C ABI is linked whole (--whole-archive),
 * mini-carla's in-process API is referenced below. */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <stddef.h>
#include <stdint.h>

/* simulator/capi/src/lib.rs */
extern int32_t mc_inproc_start(uint16_t, const char *, uint64_t, const char *, double, uint8_t **, size_t *);
extern int32_t mc_inproc_serve_map(uint16_t, const char *, const char *, uint8_t **, size_t *);
extern int32_t mc_inproc_stop(uint16_t);
extern void mc_inproc_free(uint8_t *, size_t);

/* Referenced, so the linker keeps them; ctypes looks them up by name. */
__attribute__((used)) static const void *const kInProcessApi[] = {
    (const void *)mc_inproc_start,
    (const void *)mc_inproc_serve_map,
    (const void *)mc_inproc_stop,
    (const void *)mc_inproc_free,
};

static struct PyModuleDef module = {
    PyModuleDef_HEAD_INIT, "_native",
    "LibCarla's client, typesafe_carla's C ABI and mini-carla in-process (used through ctypes).",
    -1, NULL,
};

PyMODINIT_FUNC PyInit__native(void) { return PyModule_Create(&module); }
