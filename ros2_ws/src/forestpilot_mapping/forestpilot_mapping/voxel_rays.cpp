#define PY_SSIZE_T_CLEAN
#include <Python.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <unordered_set>
#include <vector>

namespace
{

using Point = std::array<double, 3>;
using Index = std::array<long long, 3>;
using OwnedObject = std::unique_ptr<PyObject, decltype(&Py_DecRef)>;
constexpr double kTolerance = 1e-12;
constexpr auto kRowBytes = static_cast<Py_ssize_t>(3 * sizeof(double));

struct IndexHash
{
  std::size_t operator()(const Index & index) const noexcept
  {
    // Mix each axis before combining it so neighboring voxels spread across buckets.
    const auto x = static_cast<std::uint64_t>(index[0]) * 0x9e3779b185ebca87ULL;
    const auto y = static_cast<std::uint64_t>(index[1]) * 0xc2b2ae3d27d4eb4fULL;
    const auto z = static_cast<std::uint64_t>(index[2]) * 0x165667b19e3779f9ULL;
    return static_cast<std::size_t>(x ^ y ^ z);
  }
};

class PointBuffer
{
public:
  PointBuffer() = default;
  PointBuffer(const PointBuffer &) = delete;
  PointBuffer & operator=(const PointBuffer &) = delete;

  ~PointBuffer()
  {
    if (view.obj) {
      PyBuffer_Release(&view);
    }
  }

  bool acquire(PyObject * object)
  {
    if (PyObject_GetBuffer(object, &view, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT) < 0) {
      return false;
    }
    if (view.ndim != 2 || !view.shape || view.shape[1] != 3 ||
      view.itemsize != static_cast<Py_ssize_t>(sizeof(double)) ||
      !view.format || std::strcmp(view.format, "d") != 0 || view.len % kRowBytes != 0 ||
      view.shape[0] != view.len / kRowBytes)
    {
      PyErr_SetString(PyExc_ValueError, "points must be a contiguous Nx3 buffer of native float64 values");
      return false;
    }
    return true;
  }

  Py_ssize_t size() const {return view.shape[0];}

  Point point(Py_ssize_t row) const
  {
    Point value;
    const auto * data = static_cast<const char *>(view.buf);
    std::memcpy(value.data(), data + row * kRowBytes, kRowBytes);
    return value;
  }

private:
  Py_buffer view{};
};

bool in_bounds(const Index & index, const Index & size)
{
  return 0 <= index[0] && index[0] < size[0] &&
         0 <= index[1] && index[1] < size[1] &&
         0 <= index[2] && index[2] < size[2];
}

OwnedObject python_key(const Index & index)
{
  return OwnedObject(Py_BuildValue("(LLL)", index[0], index[1], index[2]), Py_DecRef);
}

bool mark_hits(const PointBuffer & endpoints, const Index & size, PyObject * cells, PyObject * occupied)
{
  std::unordered_set<Index, IndexHash> hits;
  for (Py_ssize_t row = 0; row < endpoints.size(); ++row) {
    const Point point = endpoints.point(row);
    if (0 <= point[0] && point[0] < size[0] &&
      0 <= point[1] && point[1] < size[1] &&
      0 <= point[2] && point[2] < size[2])
    {
      hits.insert({static_cast<long long>(point[0]), static_cast<long long>(point[1]),
        static_cast<long long>(point[2])});
    }
  }
  // Preserve the dictionary insertion order used to build the RViz point lists.
  std::vector<Index> ordered_hits(hits.begin(), hits.end());
  std::sort(ordered_hits.begin(), ordered_hits.end());
  for (const auto & index : ordered_hits) {
    const auto key = python_key(index);
    if (!key || PyDict_SetItem(cells, key.get(), occupied) < 0) {
      return false;
    }
  }
  return true;
}

// Return 1 when an occupied voxel occludes the rest of the ray, or -1 on Python error.
int mark_cell(PyObject * cells, const Index & index, PyObject * free, PyObject * occupied)
{
  const auto key = python_key(index);
  if (!key) {
    return -1;
  }
  PyObject * state = PyDict_GetItemWithError(cells, key.get());
  if (!state) {
    return PyErr_Occurred() ? -1 : PyDict_SetItem(cells, key.get(), free);
  }
  if (state == free) {
    return 0;
  }
  if (state == occupied) {
    return 1;
  }
  // Keep the value alive if a Python comparison mutates the dictionary.
  const OwnedObject retained(Py_NewRef(state), Py_DecRef);
  return PyObject_RichCompareBool(retained.get(), occupied, Py_EQ);
}

template<typename Visit>
int trace(const Point & start, const Point & end, const Index & size, Visit visit)
{
  if (start == end || !std::all_of(end.begin(), end.end(), [](double value) {return std::isfinite(value);})) {
    return 0;
  }
  Index index, step;
  Point advance, crossing;
  constexpr auto infinity = std::numeric_limits<double>::infinity();
  for (std::size_t axis = 0; axis < start.size(); ++axis) {
    index[axis] = static_cast<long long>(start[axis]);
    const double delta = end[axis] - start[axis];
    step[axis] = (delta > 0) - (delta < 0);
    advance[axis] = delta == 0 ? infinity : std::abs(1 / delta);
    crossing[axis] = delta == 0 ? infinity :
      (static_cast<double>(index[axis] + (step[axis] > 0)) - start[axis]) / delta;
  }

  // Match the exploration ray iterator's tie and positive-length rules.
  double distance = 0;
  while (in_bounds(index, size)) {
    const double next = std::min({crossing[0], crossing[1], crossing[2]});
    if (std::min(next, 1.0) > distance + kTolerance) {
      const auto result = visit(index);
      if (result != 0) {
        return result;
      }
    }
    if (next >= 1.0) {
      break;
    }
    for (std::size_t axis = 0; axis < crossing.size(); ++axis) {
      if (crossing[axis] <= next + kTolerance) {
        index[axis] += step[axis];
        crossing[axis] += advance[axis];
      }
    }
    distance = next;
  }
  return 0;
}

bool valid_origin(const Point & start, const Index & size)
{
  for (std::size_t axis = 0; axis < start.size(); ++axis) {
    if (size[axis] <= 0 || size[axis] > std::numeric_limits<uint32_t>::max() ||
      !std::isfinite(start[axis]) || start[axis] < 0 ||
      start[axis] >= static_cast<double>(size[axis]))
    {
      PyErr_SetString(PyExc_ValueError, "ray origin must be inside a valid bounded grid");
      return false;
    }
  }
  return true;
}

PyObject * ray_is_free(PyObject *, PyObject * args)
{
  Point start, end;
  Index size;
  PyObject * cells;
  if (!PyArg_ParseTuple(
      args, "(ddd)(ddd)(LLL)O:ray_is_free", &start[0], &start[1], &start[2], &end[0], &end[1],
      &end[2], &size[0], &size[1], &size[2], &cells) || !valid_origin(start, size))
  {
    return nullptr;
  }
  if (!PyAnySet_Check(cells)) {
    PyErr_SetString(PyExc_TypeError, "free cells must be a set or frozenset");
    return nullptr;
  }
  for (std::size_t axis = 0; axis < end.size(); ++axis) {
    if (!(0 <= end[axis] && end[axis] < size[axis])) {
      Py_RETURN_FALSE;
    }
  }
  const int result = trace(start, end, size, [cells](const Index & index) {
      const auto key = python_key(index);
      const int contains = key ? PySet_Contains(cells, key.get()) : -1;
      return contains < 0 ? -1 : 1 - contains;
    });
  if (result < 0) {
    return nullptr;
  }
  return PyBool_FromLong(result == 0);
}

PyObject * integrate(PyObject *, PyObject * args)
{
  Point start;
  Index size;
  PyObject * endpoints;
  PyObject * rays;
  PyObject * cells;
  PyObject * free;
  PyObject * occupied;
  if (!PyArg_ParseTuple(
      args, "(ddd)OO(LLL)O!OO:integrate", &start[0], &start[1], &start[2], &endpoints, &rays,
      &size[0], &size[1], &size[2], &PyDict_Type, &cells, &free, &occupied) || !valid_origin(start, size))
  {
    return nullptr;
  }
  PointBuffer hit_points, ray_ends;
  if (!hit_points.acquire(endpoints) || !ray_ends.acquire(rays)) {
    return nullptr;
  }
  try {
    if (!mark_hits(hit_points, size, cells, occupied)) {
      return nullptr;
    }
  } catch (const std::bad_alloc &) {
    return PyErr_NoMemory();
  }
  for (Py_ssize_t row = 0; row < ray_ends.size(); ++row) {
    if (trace(start, ray_ends.point(row), size, [cells, free, occupied](const Index & index) {
        return mark_cell(cells, index, free, occupied);
      }) < 0)
    {
      return nullptr;
    }
  }
  Py_RETURN_NONE;
}

PyMethodDef methods[] = {
  {"integrate", integrate, METH_VARARGS, "Apply all occupied hits, then trace the selected rays."},
  {"ray_is_free", ray_is_free, METH_VARARGS, "Check that every positive-length ray crossing is in the free set."},
  {nullptr, nullptr, 0, nullptr},
};

PyModuleDef module = {
  PyModuleDef_HEAD_INIT, "_voxel_rays", "Native batched voxel traversal.",
  -1, methods, nullptr, nullptr, nullptr, nullptr,
};

}  // namespace

PyMODINIT_FUNC PyInit__voxel_rays()
{
  return PyModule_Create(&module);
}
