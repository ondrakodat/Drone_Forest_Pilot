#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

#include <forestpilot_interfaces/msg/occupancy_grid3_d.hpp>
#include <forestpilot_interfaces/msg/occupancy_voxel.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace py = pybind11;

namespace
{

using Index = std::array<std::uint32_t, 3>;
using Coordinates = std::array<double, 3>;
using Point = geometry_msgs::msg::Point;
using Marker = visualization_msgs::msg::Marker;
using Occupancy = forestpilot_interfaces::msg::OccupancyGrid3D;
using Voxel = forestpilot_interfaces::msg::OccupancyVoxel;

Occupancy decode_occupancy(const py::bytes & data)
{
  char * input;
  Py_ssize_t length;
  if (PyBytes_AsStringAndSize(data.ptr(), &input, &length) != 0) {
    throw py::error_already_set();
  }
  if (length == 0) {
    throw std::invalid_argument("empty serialized occupancy");
  }
  rclcpp::SerializedMessage serialized(static_cast<std::size_t>(length));
  auto & buffer = serialized.get_rcl_serialized_message();
  std::memcpy(buffer.buffer, input, static_cast<std::size_t>(length));
  buffer.buffer_length = static_cast<std::size_t>(length);
  Occupancy message;
  try {
    rclcpp::Serialization<Occupancy>().deserialize_message(&serialized, &message);
  } catch (const std::runtime_error & error) {
    throw std::invalid_argument(std::string("invalid serialized occupancy: ") + error.what());
  }
  return message;
}

py::dict observed_cells(const Occupancy & message, const py::object & free, const py::object & occupied)
{
  py::dict cells;
  const auto & size = message.size;
  for (const auto & voxel : message.voxels) {
    const auto & [x, y, z] = voxel.index;
    if (x >= size[0] || y >= size[1] || z >= size[2]) {
      throw std::invalid_argument("out-of-bounds voxel");
    }
    const auto key = py::make_tuple(x, y, z);
    if (cells.contains(key)) {
      throw std::invalid_argument("duplicate voxel");
    }
    if (voxel.state != Voxel::FREE && voxel.state != Voxel::OCCUPIED) {
      throw std::invalid_argument("invalid state for voxel");
    }
    cells[key] = voxel.state == Voxel::FREE ? free : occupied;
  }
  return cells;
}

Point point_from(const Coordinates & xyz)
{
  Point point;
  point.x = xyz[0];
  point.y = xyz[1];
  point.z = xyz[2];
  return point;
}

class MapProducts
{
public:
  MapProducts(
    const Coordinates & origin, const Index & size, double resolution, std::uint32_t level)
  : origin_(origin), level_(level)
  {
    if (level >= size[2]) {
      throw std::invalid_argument("slice level is outside the occupancy map");
    }
    occupancy_.origin = point_from(origin);
    occupancy_.size = size;
    occupancy_.resolution = resolution;
    auto & info = slice_.info;
    info.width = size[0];
    info.height = size[1];
    info.resolution = static_cast<float>(resolution);
    info.origin.position = point_from({origin[0], origin[1], center(2, level)});
    info.origin.orientation.w = 1.0;

    markers_.markers.resize(3);
    auto & free = markers_.markers[0];
    auto & occupied = markers_.markers[1];
    auto & bounds = markers_.markers[2];
    free.ns = "free";
    occupied.ns = "occupied";
    free.type = occupied.type = Marker::CUBE_LIST;
    free.scale.x = free.scale.y = free.scale.z = resolution;
    occupied.scale = free.scale;
    free.color.set__r(0.16F).set__g(0.72F).set__b(0.80F).set__a(0.12F);
    occupied.color.set__r(1.0F).set__g(0.57F).set__b(0.20F).set__a(0.92F);
    bounds.ns = "bounds";
    bounds.type = Marker::LINE_LIST;
    bounds.scale.x = 0.035;
    bounds.color.set__r(0.5F).set__g(0.59F).set__b(0.66F).set__a(0.7F);
    const Coordinates upper{
      origin[0] + size[0] * resolution, origin[1] + size[1] * resolution,
      origin[2] + size[2] * resolution};
    for (unsigned corner = 0; corner < 8; ++corner) {
      const Coordinates start{
        (corner & 4) ? upper[0] : origin[0], (corner & 2) ? upper[1] : origin[1],
        (corner & 1) ? upper[2] : origin[2]};
      for (std::size_t axis = 0; axis < start.size(); ++axis) {
        if (!(corner & (4 >> axis))) {
          auto end = start;
          end[axis] = upper[axis];
          bounds.points.push_back(point_from(start));
          bounds.points.push_back(point_from(end));
        }
      }
    }
  }

  void prepare(
    const py::dict & cells, const std::string & frame, std::int32_t sec, std::uint32_t nanosec,
    std::uint64_t revision)
  {
    if (!ready_ || !states_.equal(cells)) {
      rebuild(cells);
    }
    std_msgs::msg::Header header;
    header.frame_id = frame;
    header.stamp.sec = sec;
    header.stamp.nanosec = nanosec;
    occupancy_.header = header;
    occupancy_.revision = revision;
    for (auto & marker : markers_.markers) {
      marker.header = header;
    }
    slice_.header = header;
  }

  py::bytes snapshot() {return serialize(occupancy_);}
  py::bytes markers() {return serialize(markers_);}
  py::bytes slice() {return serialize(slice_);}

private:
  double center(std::size_t axis, std::uint32_t index) const
  {
    return origin_[axis] + (index + 0.5) * occupancy_.resolution;
  }

  void rebuild(const py::dict & cells)
  {
    ready_ = false;
    auto & free = markers_.markers[0];
    auto & occupied = markers_.markers[1];
    const auto & size = occupancy_.size;
    occupancy_.voxels.clear();
    occupancy_.voxels.reserve(cells.size());
    free.points.clear();
    occupied.points.clear();
    slice_.data.assign(static_cast<std::size_t>(size[0]) * size[1], -1);
    for (const auto & [key, state] : cells) {
      const auto index = key.cast<Index>();
      const auto value = state.cast<std::uint8_t>();
      if (index[0] >= size[0] || index[1] >= size[1] || index[2] >= size[2] ||
        (value != Voxel::FREE && value != Voxel::OCCUPIED))
      {
        throw std::invalid_argument("invalid voxel index or state");
      }
      auto & voxel = occupancy_.voxels.emplace_back();
      voxel.index = index;
      voxel.state = value;
      const bool hit = value == Voxel::OCCUPIED;
      (hit ? occupied : free).points.push_back(point_from({
        center(0, index[0]), center(1, index[1]), center(2, index[2])}));
      if (index[2] == level_) {
        slice_.data[static_cast<std::size_t>(index[1]) * size[0] + index[0]] = hit ? 100 : 0;
      }
    }
    std::sort(occupancy_.voxels.begin(), occupancy_.voxels.end(), [](const auto & a, const auto & b) {
      return a.index < b.index;
    });
    free.action = free.points.empty() ? Marker::DELETE : Marker::ADD;
    occupied.action = occupied.points.empty() ? Marker::DELETE : Marker::ADD;
    states_ = py::reinterpret_steal<py::dict>(PyDict_Copy(cells.ptr()));
    if (!states_) {
      throw py::error_already_set();
    }
    ready_ = true;
  }

  template<typename Message>
  py::bytes serialize(const Message & message)
  {
    rclcpp::Serialization<Message>().serialize_message(&message, &buffer_);
    const auto & serialized = buffer_.get_rcl_serialized_message();
    return py::bytes(reinterpret_cast<const char *>(serialized.buffer), serialized.buffer_length);
  }

  Coordinates origin_;
  std::uint32_t level_;
  bool ready_ = false;
  py::dict states_;
  Occupancy occupancy_;
  visualization_msgs::msg::MarkerArray markers_;
  nav_msgs::msg::OccupancyGrid slice_;
  rclcpp::SerializedMessage buffer_;
};

}  // namespace

PYBIND11_MODULE(forestpilot_mapping_transport, module)
{
  py::class_<Occupancy>(module, "SerializedOccupancy")
  .def_readonly("revision", &Occupancy::revision)
  .def_readonly("resolution", &Occupancy::resolution)
  .def_readonly("size", &Occupancy::size)
  .def_property_readonly("frame", [](const Occupancy & message) {return message.header.frame_id;})
  .def_property_readonly("stamp", [](const Occupancy & message) {
      return py::make_tuple(message.header.stamp.sec, message.header.stamp.nanosec);
    })
  .def_property_readonly("origin", [](const Occupancy & message) {
      return py::make_tuple(message.origin.x, message.origin.y, message.origin.z);
    })
  .def_property_readonly("voxel_count", [](const Occupancy & message) {return message.voxels.size();})
  .def("observed_cells", &observed_cells);
  module.def("decode_occupancy", &decode_occupancy);

  py::class_<MapProducts>(module, "MapProducts")
  .def(py::init<const Coordinates &, const Index &, double, std::uint32_t>())
  .def("prepare", &MapProducts::prepare)
  .def("snapshot", &MapProducts::snapshot)
  .def("markers", &MapProducts::markers)
  .def("slice", &MapProducts::slice);
}
