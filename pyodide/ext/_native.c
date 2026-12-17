/* PROTOTYPE binding: a hand-written CPython extension over the C ABI for the
 * end-to-end slice (client, world, settings, blueprint, spawn, tick,
 * transform, control, map, waypoint). The real binding layer is generated
 * from bindings/*.yaml and ffi.h by a new pycarla backend (docs: pyodide/README.md). */
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <string.h>

#include "typesafe_carla/ffi.h"

static PyObject *tsc_raise(tsc_status_t st) {
  const char *msg = tsc_last_error_message();
  PyErr_Format(PyExc_RuntimeError, "typesafe_carla: status %d: %s", (int)st, msg ? msg : "");
  return NULL;
}

#define CHECK(call) do { tsc_status_t _st = (call); if (_st != TSC_OK) return tsc_raise(_st); } while (0)

static void release_capsule(PyObject *cap) {
  void *h = PyCapsule_GetPointer(cap, PyCapsule_GetName(cap));
  tsc_handle_release((tsc_handle_t *)h);
}

static PyObject *wrap(void *h, const char *kind) {
  if (h == NULL) Py_RETURN_NONE;
  return PyCapsule_New(h, kind, release_capsule);
}

static void *unwrap(PyObject *cap, const char *kind) {
  return PyCapsule_GetPointer(cap, kind);
}

static PyObject *transform_tuple(const tsc_transform_t *t) {
  return Py_BuildValue("(dddddd)", t->location.x, t->location.y, t->location.z,
                       t->rotation.pitch, t->rotation.yaw, t->rotation.roll);
}

static PyObject *py_client_create(PyObject *self, PyObject *args) {
  const char *host; Py_ssize_t host_len; int port;
  if (!PyArg_ParseTuple(args, "s#i", &host, &host_len, &port)) return NULL;
  tsc_client_t *c = NULL;
  CHECK(tsc_client_create(host, (size_t)host_len, (uint16_t)port, 0, &c));
  return wrap(c, "tsc_client");
}

static PyObject *py_client_server_version(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_client_t *c = unwrap(cap, "tsc_client"); if (!c) return NULL;
  tsc_string_t s = {0};
  CHECK(tsc_client_get_server_version(c, &s));
  PyObject *r = PyUnicode_FromStringAndSize(s.data, (Py_ssize_t)s.size);
  tsc_string_free(&s);
  return r;
}

static PyObject *py_client_get_world(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_client_t *c = unwrap(cap, "tsc_client"); if (!c) return NULL;
  tsc_world_t *w = NULL;
  CHECK(tsc_client_get_world(c, &w));
  return wrap(w, "tsc_world");
}

static PyObject *py_world_set_sync(PyObject *self, PyObject *args) {
  PyObject *cap; int sync; double delta;
  if (!PyArg_ParseTuple(args, "Oid", &cap, &sync, &delta)) return NULL;
  tsc_world_t *w = unwrap(cap, "tsc_world"); if (!w) return NULL;
  tsc_world_settings_t st;
  CHECK(tsc_world_get_settings(w, &st));
  st.synchronous_mode = sync;
  st.has_fixed_delta_seconds = delta > 0;
  st.fixed_delta_seconds = delta;
  uint64_t frame = 0;
  CHECK(tsc_world_apply_settings(w, &st, 10.0, &frame));
  return PyLong_FromUnsignedLongLong(frame);
}

static PyObject *py_world_find_blueprint(PyObject *self, PyObject *args) {
  PyObject *cap; const char *id; Py_ssize_t id_len;
  if (!PyArg_ParseTuple(args, "Os#", &cap, &id, &id_len)) return NULL;
  tsc_world_t *w = unwrap(cap, "tsc_world"); if (!w) return NULL;
  tsc_blueprint_library_t *lib = NULL;
  CHECK(tsc_world_get_blueprint_library(w, &lib));
  tsc_actor_blueprint_t *bp = NULL;
  tsc_status_t st = tsc_blueprint_library_find(lib, id, (size_t)id_len, &bp);
  tsc_handle_release((tsc_handle_t *)lib);
  if (st != TSC_OK) return tsc_raise(st);
  return wrap(bp, "tsc_blueprint");
}

static int parse_transform(PyObject *o, tsc_transform_t *t) {
  return PyArg_ParseTuple(o, "dddddd", &t->location.x, &t->location.y, &t->location.z,
                          &t->rotation.pitch, &t->rotation.yaw, &t->rotation.roll);
}

static PyObject *py_world_spawn(PyObject *self, PyObject *args) {
  PyObject *wcap, *bcap, *tf;
  if (!PyArg_ParseTuple(args, "OOO", &wcap, &bcap, &tf)) return NULL;
  tsc_world_t *w = unwrap(wcap, "tsc_world"); if (!w) return NULL;
  tsc_actor_blueprint_t *bp = unwrap(bcap, "tsc_blueprint"); if (!bp) return NULL;
  tsc_transform_t t; if (!parse_transform(tf, &t)) return NULL;
  tsc_actor_t *a = NULL;
  CHECK(tsc_world_spawn_actor(w, bp, &t, NULL, TSC_ATTACHMENT_RIGID, &a));
  return wrap(a, "tsc_actor");
}

static PyObject *py_world_tick(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_world_t *w = unwrap(cap, "tsc_world"); if (!w) return NULL;
  uint64_t frame = 0;
  CHECK(tsc_world_tick(w, 10.0, &frame));
  return PyLong_FromUnsignedLongLong(frame);
}

static PyObject *py_actor_id(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_actor_t *a = unwrap(cap, "tsc_actor"); if (!a) return NULL;
  uint32_t id = 0;
  CHECK(tsc_actor_get_id(a, &id));
  return PyLong_FromUnsignedLong(id);
}

static PyObject *py_actor_get_transform(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_actor_t *a = unwrap(cap, "tsc_actor"); if (!a) return NULL;
  tsc_transform_t t;
  CHECK(tsc_actor_get_transform(a, &t));
  return transform_tuple(&t);
}

static PyObject *py_vehicle_apply_control(PyObject *self, PyObject *args) {
  PyObject *cap; double throttle, steer, brake;
  if (!PyArg_ParseTuple(args, "Oddd", &cap, &throttle, &steer, &brake)) return NULL;
  tsc_actor_t *a = unwrap(cap, "tsc_actor"); if (!a) return NULL;
  tsc_vehicle_t *v = NULL;
  CHECK(tsc_actor_as_vehicle(a, &v));
  tsc_vehicle_control_t c = {throttle, steer, brake, 0, 0, 0, 0};
  tsc_status_t st = tsc_vehicle_apply_control(v, &c);
  tsc_handle_release((tsc_handle_t *)v);
  if (st != TSC_OK) return tsc_raise(st);
  Py_RETURN_NONE;
}

static PyObject *py_world_get_map(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_world_t *w = unwrap(cap, "tsc_world"); if (!w) return NULL;
  tsc_map_t *m = NULL;
  CHECK(tsc_world_get_map(w, &m));
  return wrap(m, "tsc_map");
}

static PyObject *py_map_name(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_map_t *m = unwrap(cap, "tsc_map"); if (!m) return NULL;
  tsc_string_t s = {0};
  CHECK(tsc_map_get_name(m, &s));
  PyObject *r = PyUnicode_FromStringAndSize(s.data, (Py_ssize_t)s.size);
  tsc_string_free(&s);
  return r;
}

static PyObject *py_map_spawn_points(PyObject *self, PyObject *args) {
  PyObject *cap; if (!PyArg_ParseTuple(args, "O", &cap)) return NULL;
  tsc_map_t *m = unwrap(cap, "tsc_map"); if (!m) return NULL;
  size_t n = 0;
  CHECK(tsc_map_get_spawn_points(m, NULL, 0, &n));
  tsc_transform_t *buf = PyMem_Calloc(n ? n : 1, sizeof(tsc_transform_t));
  size_t got = 0;
  tsc_status_t st = tsc_map_get_spawn_points(m, buf, n, &got);
  if (st != TSC_OK) { PyMem_Free(buf); return tsc_raise(st); }
  PyObject *list = PyList_New((Py_ssize_t)got);
  for (size_t i = 0; i < got; ++i) PyList_SET_ITEM(list, (Py_ssize_t)i, transform_tuple(&buf[i]));
  PyMem_Free(buf);
  return list;
}

static PyObject *py_map_get_waypoint(PyObject *self, PyObject *args) {
  PyObject *cap; tsc_location_t loc;
  if (!PyArg_ParseTuple(args, "O(ddd)", &cap, &loc.x, &loc.y, &loc.z)) return NULL;
  tsc_map_t *m = unwrap(cap, "tsc_map"); if (!m) return NULL;
  tsc_waypoint_t *wp = NULL;
  CHECK(tsc_map_get_waypoint(m, &loc, 1, 0x2 /* Driving */, &wp));
  if (wp == NULL) Py_RETURN_NONE;
  tsc_waypoint_info_t info;
  tsc_status_t st = tsc_waypoint_get_info(wp, &info);
  tsc_handle_release((tsc_handle_t *)wp);
  if (st != TSC_OK) return tsc_raise(st);
  return Py_BuildValue("{s:K,s:I,s:I,s:i,s:i,s:d,s:d,s:N}", "id", (unsigned long long)info.id,
                       "road_id", info.road_id, "section_id", info.section_id, "lane_id", info.lane_id,
                       "is_junction", info.is_junction, "s", info.s, "lane_width", info.lane_width,
                       "transform", transform_tuple(&info.transform));
}

static PyMethodDef methods[] = {
  {"client_create", py_client_create, METH_VARARGS, NULL},
  {"client_server_version", py_client_server_version, METH_VARARGS, NULL},
  {"client_get_world", py_client_get_world, METH_VARARGS, NULL},
  {"world_set_sync", py_world_set_sync, METH_VARARGS, NULL},
  {"world_find_blueprint", py_world_find_blueprint, METH_VARARGS, NULL},
  {"world_spawn", py_world_spawn, METH_VARARGS, NULL},
  {"world_tick", py_world_tick, METH_VARARGS, NULL},
  {"world_get_map", py_world_get_map, METH_VARARGS, NULL},
  {"actor_id", py_actor_id, METH_VARARGS, NULL},
  {"actor_get_transform", py_actor_get_transform, METH_VARARGS, NULL},
  {"vehicle_apply_control", py_vehicle_apply_control, METH_VARARGS, NULL},
  {"map_name", py_map_name, METH_VARARGS, NULL},
  {"map_spawn_points", py_map_spawn_points, METH_VARARGS, NULL},
  {"map_get_waypoint", py_map_get_waypoint, METH_VARARGS, NULL},
  {NULL, NULL, 0, NULL}};

static struct PyModuleDef module = {PyModuleDef_HEAD_INIT, "_native", NULL, -1, methods};

PyMODINIT_FUNC PyInit__native(void) { return PyModule_Create(&module); }
