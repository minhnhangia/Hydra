/* -----------------------------------------------------------------------------
 * Floor-aware view settings for the scene graph visualizer (see floor_view.h).
 * -------------------------------------------------------------------------- */
#include "hydra_visualizer/view/floor_view.h"

#include <config_utilities/config.h>
#include <config_utilities/types/enum.h>
#include <config_utilities/validation.h>
#include <spark_dsg/node_attributes.h>
#include <spark_dsg/node_symbol.h>
#include <spark_dsg/scene_graph_types.h>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

#include "hydra_visualizer/color/color_parsing.h"

namespace hydra::visualizer {

using namespace spark_dsg;

namespace {

constexpr int kMaxParentDepth = 6;

//! Floor id a node was tagged with by the backend (metadata "floor_id")
std::optional<NodeId> floorTag(const NodeAttributes& attrs) {
  const auto& contents = attrs.metadata.get();
  if (!contents.is_object() || !contents.contains("floor_id") ||
      !contents["floor_id"].is_number()) {
    return std::nullopt;
  }

  return contents["floor_id"].get<NodeId>();
}

//! "F1" (not NodeSymbol::str()'s "F(1)"): what the config and the panel use
std::string symbolName(NodeId id) {
  const NodeSymbol symbol(id);
  return std::string(1, symbol.category()) + std::to_string(symbol.categoryId());
}

//! Parse "F1" or "F(1)"
std::optional<NodeId> parseSymbol(std::string name) {
  name.erase(std::remove_if(name.begin(),
                            name.end(),
                            [](char c) { return c == '(' || c == ')' || c == ' '; }),
             name.end());
  if (name.size() < 2 || !std::isalpha(static_cast<unsigned char>(name[0]))) {
    return std::nullopt;
  }

  try {
    size_t used = 0;
    const auto index = std::stoull(name.substr(1), &used);
    if (used != name.size() - 1) {
      return std::nullopt;
    }
    return NodeSymbol(name[0], index);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

}  // namespace

void declare_config(ViewConfig& config) {
  using namespace config;
  name("ViewConfig");
  enum_field(config.layout,
             "layout",
             {{Layout::STACKED, "stacked"},
              {Layout::IN_MESH, "in_mesh"},
              {Layout::EXPLODED, "exploded"}});
  field(config.mesh_alpha, "mesh_alpha");
  enum_field(config.mesh_color,
             "mesh_color",
             {{MeshColorMode::SOURCE, "source"},
              {MeshColorMode::SEMANTIC, "semantic"},
              {MeshColorMode::FLOOR, "floor"},
              {MeshColorMode::ROOM, "room"},
              {MeshColorMode::UNIFORM, "uniform"}});
  field(config.floors, "floors");
  field(config.cutaway_m, "cutaway_m", "m");
  field(config.explode_gap_m, "explode_gap_m", "m");
  field(config.node_scale, "node_scale");
  field(config.band_margin_m, "band_margin_m", "m");
  field(config.mesh_band_margin_m, "mesh_band_margin_m", "m");
  field(config.room_height_m, "room_height_m", "m");
  field(config.floor_height_m, "floor_height_m", "m");
  field(config.building_height_m, "building_height_m", "m");
  field(config.room_color_radius_m, "room_color_radius_m", "m");
  field(config.uniform_color, "uniform_color");

  checkInRange(config.mesh_alpha, 0.0, 1.0, "mesh_alpha");
  check(config.cutaway_m, GE, 0.0, "cutaway_m");
  check(config.explode_gap_m, GE, 0.0, "explode_gap_m");
  check(config.node_scale, GT, 0.0, "node_scale");
  check(config.band_margin_m, GE, 0.0, "band_margin_m");
  check(config.mesh_band_margin_m, GE, 0.0, "mesh_band_margin_m");
  check(config.room_color_radius_m, GT, 0.0, "room_color_radius_m");
}

std::string layoutName(Layout layout) {
  switch (layout) {
    case Layout::IN_MESH:
      return "in_mesh";
    case Layout::EXPLODED:
      return "exploded";
    case Layout::STACKED:
    default:
      return "stacked";
  }
}

FloorView::FloorView(const SceneGraph& graph, const ViewConfig& config) : config_(config) {
  // floors: every node with floor attributes, ordered by height
  for (const auto& layer : graph.all_layers()) {
    for (const auto& node : layer.nodes()) {
      const auto attrs = node.tryAttributes<FloorNodeAttributes>();
      if (attrs) {
        floors_.push_back({node.id, attrs->floor_z});
      }
    }
  }

  std::sort(floors_.begin(), floors_.end(), [](const auto& a, const auto& b) {
    return a.z < b.z;
  });

  std::vector<NodeId> wanted;
  for (const auto& name : config_.floors) {
    const auto id = parseSymbol(name);
    if (id) {
      wanted.push_back(*id);
    }
  }

  for (size_t i = 0; i < floors_.size(); ++i) {
    auto& floor = floors_[i];
    floor_index_[floor.id] = i;
    floor.shift = config_.layout == Layout::EXPLODED ? i * config_.explode_gap_m : 0.0;
    floor.visible = config_.floors.empty() ||
                    std::find(wanted.begin(), wanted.end(), floor.id) != wanted.end();
  }

  const auto buildings = graph.getLayerKey(DsgLayers::BUILDINGS);
  if (buildings && graph.hasLayer(buildings->layer, buildings->partition)) {
    for (const auto& node : graph.getLayer(buildings->layer, buildings->partition).nodes()) {
      if (!node.tryAttributes<FloorNodeAttributes>()) {
        buildings_[node.id] = true;
      }
    }
  }

  // node -> floor(s); extent of every floor and of the whole graph
  constexpr double inf = std::numeric_limits<double>::infinity();
  std::vector<Eigen::Vector2d> floor_min(floors_.size(), Eigen::Vector2d::Constant(inf));
  std::vector<Eigen::Vector2d> floor_max(floors_.size(), Eigen::Vector2d::Constant(-inf));
  Eigen::Vector3d all_min = Eigen::Vector3d::Constant(inf);
  Eigen::Vector3d all_max = Eigen::Vector3d::Constant(-inf);
  for (const auto& layer : graph.all_layers()) {
    for (const auto& node : layer.nodes()) {
      if (!floors_.empty() && !node_floors_.count(node.id)) {
        resolve(graph, node, 0);
      }

      const auto& pos = node.attributes().position;
      if (!pos.allFinite()) {
        continue;
      }

      all_min = all_min.cwiseMin(pos);
      all_max = all_max.cwiseMax(pos);
      const auto resolved = nodeFloors(node);
      if (resolved.lower && resolved.lower == resolved.upper &&
          !node.tryAttributes<FloorNodeAttributes>()) {
        auto& lo = floor_min[*resolved.lower];
        auto& hi = floor_max[*resolved.lower];
        lo = lo.cwiseMin(pos.head<2>());
        hi = hi.cwiseMax(pos.head<2>());
      }
    }
  }

  if (all_min.allFinite()) {
    min_ = all_min;
    max_ = all_max;
  }

  for (size_t i = 0; i < floors_.size(); ++i) {
    if (floor_min[i].allFinite()) {
      floors_[i].min = floor_min[i];
      floors_[i].max = floor_max[i];
    }
  }
}

std::optional<size_t> FloorView::resolve(const SceneGraph& graph,
                                         const SceneGraphNode& node,
                                         int depth) {
  const auto known = node_floors_.find(node.id);
  if (known != node_floors_.end()) {
    return known->second.lower;
  }

  if (buildings_.count(node.id)) {
    node_floors_[node.id] = {};
    return std::nullopt;
  }

  NodeFloors result;
  const auto index_of = [this](NodeId id) -> std::optional<size_t> {
    const auto iter = floor_index_.find(id);
    return iter == floor_index_.end() ? std::nullopt : std::optional<size_t>(iter->second);
  };

  if (node.tryAttributes<FloorNodeAttributes>()) {
    result.lower = index_of(node.id);
  } else if (const auto connector = node.tryAttributes<ConnectorNodeAttributes>()) {
    result.lower = index_of(connector->lower_floor);
    result.upper = index_of(connector->upper_floor);
    if (!result.lower) {
      result.lower = result.upper;
    }
  } else if (const auto tag = floorTag(node.attributes())) {
    result.lower = index_of(*tag);
  }

  if (!result.lower && depth < kMaxParentDepth) {
    const auto parent = node.getParent();
    const auto parent_node = parent ? graph.findNode(*parent) : nullptr;
    if (parent_node && !buildings_.count(parent_node->id)) {
      result.lower = resolve(graph, *parent_node, depth + 1);
    }
  }

  if (!result.lower) {
    result.lower = band(node.attributes().position.z());
  }

  if (!result.upper) {
    result.upper = result.lower;
  }

  node_floors_[node.id] = result;
  return result.lower;
}

std::optional<size_t> FloorView::band(double z) const {
  return bandWithMargin(z, config_.band_margin_m);
}

std::optional<size_t> FloorView::bandWithMargin(double z, double margin) const {
  if (floors_.empty() || !std::isfinite(z)) {
    return std::nullopt;
  }

  // the last floor whose band starts at or below z; below the first band: first floor
  size_t index = 0;
  for (size_t i = 1; i < floors_.size(); ++i) {
    if (z >= floors_[i].z - margin) {
      index = i;
    }
  }

  return index;
}

NodeFloors FloorView::nodeFloors(const SceneGraphNode& node) const {
  const auto iter = node_floors_.find(node.id);
  return iter == node_floors_.end() ? NodeFloors{} : iter->second;
}

bool FloorView::visible(const SceneGraphNode& node) const {
  if (config_.floors.empty() || floors_.empty()) {
    return true;
  }

  const auto floors = nodeFloors(node);
  if (!floors.lower) {
    return true;  // buildings and nodes without a floor
  }

  return floors_[*floors.lower].visible || (floors.upper && floors_[*floors.upper].visible);
}

Eigen::Vector3d FloorView::position(const SceneGraphNode& node) const {
  const auto& attrs = node.attributes();
  Eigen::Vector3d pos = attrs.position;
  if (floors_.empty()) {
    return pos;
  }

  if (buildings_.count(node.id)) {
    pos.z() = floors_.back().z + config_.building_height_m + floors_.back().shift;
    return pos;
  }

  const auto floors = nodeFloors(node);
  if (!floors.lower) {
    return pos;
  }

  const auto& lower = floors_[*floors.lower];
  const auto& upper = floors_[floors.upper.value_or(*floors.lower)];
  if (node.tryAttributes<FloorNodeAttributes>()) {
    pos.z() = lower.z + config_.floor_height_m;
  } else if (const auto connector = node.tryAttributes<ConnectorNodeAttributes>()) {
    if (connector->z_top > connector->z_bottom) {
      pos.z() = 0.5 * (connector->z_bottom + connector->z_top);
    }
    pos.z() += 0.5 * (lower.shift + upper.shift);
    return pos;
  } else if (node.tryAttributes<RoomNodeAttributes>()) {
    pos.z() = lower.z + config_.room_height_m;
  }

  pos.z() += lower.shift;
  return pos;
}

std::optional<size_t> FloorView::faceFloor(const Eigen::Vector3f& a,
                                           const Eigen::Vector3f& b,
                                           const Eigen::Vector3f& c) const {
  const double centroid = (a.z() + b.z() + c.z()) / 3.0;
  return bandWithMargin(centroid, config_.mesh_band_margin_m);
}

std::optional<FacePlacement> FloorView::placeFace(const Eigen::Vector3f& a,
                                                  const Eigen::Vector3f& b,
                                                  const Eigen::Vector3f& c) const {
  const auto index = faceFloor(a, b, c);
  if (!index) {
    return FacePlacement{};
  }

  const auto& floor = floors_[*index];
  if (!config_.floors.empty() && !floor.visible) {
    return std::nullopt;
  }

  if (config_.cutaway_m > 0.0) {
    const double lowest = std::min({a.z(), b.z(), c.z()});
    if (lowest > floor.z + config_.cutaway_m) {
      return std::nullopt;
    }
  }

  const double shift = config_.layout == Layout::EXPLODED ? floor.shift : 0.0;
  return FacePlacement{*index, shift};
}

YAML::Node FloorView::summary() const {
  YAML::Node root;
  root["layout"] = layoutName(config_.layout);
  root["node_scale"] = config_.node_scale;
  root["mesh_alpha"] = config_.mesh_alpha;
  YAML::Node floors(YAML::NodeType::Sequence);
  for (const auto& floor : floors_) {
    YAML::Node info;
    info["id"] = symbolName(floor.id);
    info["z"] = floor.z;
    info["shift"] = floor.shift;
    info["visible"] = floor.visible;
    info["min"] = std::vector<double>{floor.min.x(), floor.min.y()};
    info["max"] = std::vector<double>{floor.max.x(), floor.max.y()};
    floors.push_back(info);
  }

  root["floors"] = floors;
  YAML::Node bounds;
  bounds["min"] = std::vector<double>{min_.x(), min_.y(), min_.z()};
  bounds["max"] = std::vector<double>{max_.x(), max_.y(), max_.z()};
  root["bounds"] = bounds;
  return root;
}

RoomLookup::RoomLookup(const SceneGraph& graph, const FloorView& view)
    : view_(view), cell_(view.config().room_color_radius_m) {
  for (const auto& layer : graph.all_layers()) {
    for (const auto& room : layer.nodes()) {
      if (!room.tryAttributes<RoomNodeAttributes>()) {
        continue;
      }

      for (const auto child_id : room.children()) {
        const auto child = graph.findNode(child_id);
        if (!child) {
          continue;
        }

        const auto& pos = child->attributes().position;
        const auto band = view_.band(pos.z());
        if (!band || !pos.allFinite()) {
          continue;
        }

        const auto ix = static_cast<int64_t>(std::floor(pos.x() / cell_));
        const auto iy = static_cast<int64_t>(std::floor(pos.y() / cell_));
        grid_[cellKey(*band, ix, iy)].push_back({pos.head<2>(), room.id});
        ++num_places_;
      }
    }
  }
}

int64_t RoomLookup::cellKey(int64_t band, int64_t ix, int64_t iy) const {
  // 2^20 cells per axis (centred), 2^12 bands: plenty for buildings
  constexpr int64_t half = 1 << 19;
  return (band << 40) | (((ix + half) & 0xFFFFF) << 20) | ((iy + half) & 0xFFFFF);
}

std::optional<NodeId> RoomLookup::room(const Eigen::Vector3f& point,
                                       std::optional<size_t> floor) const {
  const auto band = floor ? floor : view_.band(point.z());
  if (!band || grid_.empty()) {
    return std::nullopt;
  }

  const Eigen::Vector2d xy = point.head<2>().cast<double>();
  const auto ix = static_cast<int64_t>(std::floor(xy.x() / cell_));
  const auto iy = static_cast<int64_t>(std::floor(xy.y() / cell_));
  double best = cell_ * cell_;
  std::optional<NodeId> result;
  for (int64_t dx = -1; dx <= 1; ++dx) {
    for (int64_t dy = -1; dy <= 1; ++dy) {
      const auto iter = grid_.find(cellKey(*band, ix + dx, iy + dy));
      if (iter == grid_.end()) {
        continue;
      }

      for (const auto& entry : iter->second) {
        const double dist = (entry.xy - xy).squaredNorm();
        if (dist <= best) {
          best = dist;
          result = entry.room;
        }
      }
    }
  }

  return result;
}

}  // namespace hydra::visualizer
