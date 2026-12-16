/* -----------------------------------------------------------------------------
 * The RViz panel's logic without Qt or RViz (see panel_model.h).
 * -------------------------------------------------------------------------- */
#include "hydra_visualizer_rviz/panel_model.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <sstream>

namespace hydra::visualizer_rviz {

namespace {

template <typename T>
T valueOr(const YAML::Node& node, const T& fallback) {
  if (!node || node.IsNull()) {
    return fallback;
  }

  try {
    return node.as<T>();
  } catch (const YAML::Exception&) {
    return fallback;
  }
}

template <size_t N>
std::array<double, N> arrayOr(const YAML::Node& node, const std::array<double, N>& fallback) {
  if (!node || !node.IsSequence() || node.size() != N) {
    return fallback;
  }

  std::array<double, N> result = fallback;
  for (size_t i = 0; i < N; ++i) {
    result[i] = valueOr<double>(node[i], fallback[i]);
  }
  return result;
}

bool isFieldInfo(const YAML::Node& node) {
  return node.IsMap() && node["type"] && node["fields"] && node["fields"].IsSequence();
}

YAML::Node infoToValues(const YAML::Node& info) {
  YAML::Node values(YAML::NodeType::Map);
  for (const auto& field : info["fields"]) {
    const auto type = valueOr<std::string>(field["type"], "");
    if (type == "field") {
      values[valueOr<std::string>(field["name"], "")] = field["value"];
    } else if (type == "config" && isFieldInfo(field)) {
      const auto name = valueOr<std::string>(field["field_name"], "");
      if (!name.empty()) {
        values[name] = infoToValues(field);
      }
    }
  }

  return values;
}

}  // namespace

std::optional<ViewInfo> parseViewInfo(const std::string& text) {
  YAML::Node root;
  try {
    root = YAML::Load(text);
  } catch (const YAML::Exception&) {
    return std::nullopt;
  }

  if (!root.IsMap()) {
    return std::nullopt;
  }

  ViewInfo info;
  info.layout = valueOr<std::string>(root["layout"], info.layout);
  info.stack_height = valueOr<double>(root["stack_height"], 0.0);
  for (const auto& node : root["floors"]) {
    FloorEntry floor;
    floor.id = valueOr<std::string>(node["id"], "");
    floor.z = valueOr<double>(node["z"], 0.0);
    floor.shift = valueOr<double>(node["shift"], 0.0);
    floor.visible = valueOr<bool>(node["visible"], true);
    floor.min = arrayOr<2>(node["min"], floor.min);
    floor.max = arrayOr<2>(node["max"], floor.max);
    if (!floor.id.empty()) {
      info.floors.push_back(floor);
    }
  }

  info.min = arrayOr<3>(root["bounds"]["min"], info.min);
  info.max = arrayOr<3>(root["bounds"]["max"], info.max);
  if (root["layers"] && root["layers"].IsMap()) {
    for (const auto& item : root["layers"]) {
      info.layers[item.first.as<std::string>()] = valueOr<std::string>(item.second, "");
    }
  }

  for (const auto& node : root["interlayer"]) {
    info.interlayer.push_back(valueOr<std::string>(node, ""));
  }

  return info;
}

YAML::Node configValues(const YAML::Node& message) {
  if (isFieldInfo(message)) {
    return infoToValues(message);
  }

  return message;
}

std::string layerLabel(const std::string& key) {
  static const std::map<std::string, std::string> names{{"2", "Objects"},
                                                        {"2p97", "Agent trajectory"},
                                                        {"3", "Places (GVD)"},
                                                        {"3p1", "Mesh places"},
                                                        {"3p2", "Traversability"},
                                                        {"4", "Rooms"},
                                                        {"4p1", "Connectors"},
                                                        {"5", "Floors"},
                                                        {"6", "Building"}};
  const auto iter = names.find(key);
  if (iter != names.end()) {
    return iter->second + " (" + key + ")";
  }

  if (key.size() > 2 && key[0] == '2' && key[1] == 'p') {
    return "Agents (" + key + ")";
  }

  return "Layer " + key;
}

int layerOrder(const std::string& key) {
  // layer descending, primary partition before the others
  const auto p = key.find('p');
  const int layer = std::atoi(key.substr(0, p).c_str());
  const int partition = p == std::string::npos ? 0 : std::atoi(key.substr(p + 1).c_str());
  return -layer * 1000 + std::min(partition, 999);
}

std::string flowYaml(const YAML::Node& node) {
  YAML::Emitter out;
  out.SetMapFormat(YAML::Flow);
  out.SetSeqFormat(YAML::Flow);
  out << node;
  return out.c_str();
}

std::optional<Preset> parsePreset(const YAML::Node& node, std::string* error) {
  const auto fail = [&](const std::string& message) -> std::optional<Preset> {
    if (error) {
      *error = message;
    }
    return std::nullopt;
  };

  if (!node.IsMap()) {
    return fail("not a map");
  }

  Preset preset;
  preset.name = valueOr<std::string>(node["name"], "");
  if (preset.name.empty()) {
    return fail("no name");
  }

  preset.description = valueOr<std::string>(node["description"], "");
  preset.camera = valueOr<std::string>(node["camera"], "");
  static const std::vector<std::string> cameras{
      "", "building", "building_top", "floor", "floor_top"};
  if (std::find(cameras.begin(), cameras.end(), preset.camera) == cameras.end()) {
    return fail("unknown camera '" + preset.camera + "'");
  }

  if (node["view"]) {
    if (!node["view"].IsMap()) {
      return fail("view is not a map");
    }

    preset.view = YAML::Clone(node["view"]);
    if (preset.view["floors"] && preset.view["floors"].IsScalar()) {
      if (preset.view["floors"].as<std::string>() != "current") {
        return fail("floors must be a list or 'current'");
      }
      preset.current_floor = true;
      preset.view.remove("floors");
    }
  }

  if (node["layers"]) {
    if (!node["layers"].IsMap()) {
      return fail("layers is not a map");
    }

    for (const auto& item : node["layers"]) {
      preset.layers[item.first.as<std::string>()] = valueOr<bool>(item.second, true);
    }
  }

  if (node["labels"]) {
    preset.labels = valueOr<bool>(node["labels"], true);
  }

  if (node["interlayer"]) {
    preset.interlayer = valueOr<bool>(node["interlayer"], true);
  }

  return preset;
}

std::vector<Preset> loadPresets(const std::vector<std::string>& dirs,
                                std::vector<std::string>* errors) {
  namespace fs = std::filesystem;
  std::vector<fs::path> files;
  for (const auto& dir : dirs) {
    std::error_code ec;
    if (dir.empty() || !fs::is_directory(dir, ec)) {
      continue;
    }

    for (const auto& entry : fs::directory_iterator(dir, ec)) {
      if (entry.path().extension() == ".yaml") {
        files.push_back(entry.path());
      }
    }
  }

  std::sort(files.begin(), files.end(), [](const auto& a, const auto& b) {
    return a.filename() < b.filename();
  });

  std::vector<Preset> presets;
  for (const auto& file : files) {
    std::string error;
    try {
      const auto preset = parsePreset(YAML::LoadFile(file.string()), &error);
      if (preset) {
        // a later directory overrides a preset of the same name
        const auto same = std::find_if(presets.begin(), presets.end(), [&](const auto& p) {
          return p.name == preset->name;
        });
        if (same != presets.end()) {
          *same = *preset;
        } else {
          presets.push_back(*preset);
        }
        continue;
      }
    } catch (const YAML::Exception& e) {
      error = e.what();
    }

    if (errors) {
      errors->push_back(file.string() + ": " + error);
    }
  }

  return presets;
}

CameraPose frameBox(const std::array<double, 3>& min,
                    const std::array<double, 3>& max,
                    bool top_down,
                    double fov_rad) {
  CameraPose pose;
  std::array<double, 3> size{0.0, 0.0, 0.0};
  for (size_t i = 0; i < 3; ++i) {
    pose.focal[i] = 0.5 * (min[i] + max[i]);
    size[i] = std::max(0.0, max[i] - min[i]);
  }

  // distance at which a sphere around the box fills the view, plus a margin
  const double radius = 0.5 * std::sqrt(size[0] * size[0] + size[1] * size[1] +
                                        (top_down ? 0.0 : size[2] * size[2]));
  pose.distance = std::max(2.0, 1.1 * radius / std::tan(0.5 * fov_rad));
  if (top_down) {
    pose.pitch = 1.5697;  // just short of straight down (the Orbit view's limit)
    pose.yaw = 1.5708;    // x to the right, y up
  } else {
    pose.pitch = 0.55;
    pose.yaw = size[0] >= size[1] ? 0.9 : 2.3;  // look across the long side
  }

  return pose;
}

std::pair<std::array<double, 3>, std::array<double, 3>> buildingBox(const ViewInfo& info) {
  auto min = info.min;
  auto max = info.max;
  double top = max[2];
  for (const auto& floor : info.floors) {
    if (floor.max[0] > floor.min[0] || floor.max[1] > floor.min[1]) {
      min[0] = std::min(min[0], floor.min[0]);
      min[1] = std::min(min[1], floor.min[1]);
      max[0] = std::max(max[0], floor.max[0]);
      max[1] = std::max(max[1], floor.max[1]);
    }
    top = std::max(top, floor.z + floor.shift + 3.0);
  }

  max[2] = top + info.stack_height;
  return {min, max};
}

std::pair<std::array<double, 3>, std::array<double, 3>> floorBox(const ViewInfo& info,
                                                                  size_t index) {
  if (index >= info.floors.size()) {
    return buildingBox(info);
  }

  const auto& floor = info.floors[index];
  const bool has_extent = floor.max[0] > floor.min[0] || floor.max[1] > floor.min[1];
  std::array<double, 3> min{has_extent ? floor.min[0] : info.min[0],
                            has_extent ? floor.min[1] : info.min[1],
                            floor.z + floor.shift};
  std::array<double, 3> max{has_extent ? floor.max[0] : info.max[0],
                            has_extent ? floor.max[1] : info.max[1],
                            floor.z + floor.shift + 2.5};
  return {min, max};
}

}  // namespace hydra::visualizer_rviz
