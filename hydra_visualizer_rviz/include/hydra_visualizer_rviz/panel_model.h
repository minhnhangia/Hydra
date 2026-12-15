/* -----------------------------------------------------------------------------
 * The RViz panel's logic without Qt or RViz: parsing the visualizer's view_info and
 * dynamic config messages, presets and camera framing. Kept apart so it is unit tested.
 *
 * Contract with hydra_visualizer (DsgVisualizer):
 *   <ns>/view_info      latched std_msgs/String, YAML: floors, bounds, layers, ...
 *   <ns>/<key>/get      latched std_msgs/String, YAML: the config (field info or values)
 *   <ns>/<key>/set      config_utilities_msgs/SetConfig, YAML in (partial), info out
 * with keys `view`, `scene_graph_layer<k>` (e.g. scene_graph_layer3p1) and
 * `scene_graph_interlayer_<parent>_to_<child>`.
 * -------------------------------------------------------------------------- */
#pragma once
#include <yaml-cpp/yaml.h>

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace hydra::visualizer_rviz {

struct FloorEntry {
  std::string id;
  double z = 0.0;
  double shift = 0.0;
  bool visible = true;
  std::array<double, 2> min{0.0, 0.0};
  std::array<double, 2> max{0.0, 0.0};
};

//! What the visualizer reports on <ns>/view_info
struct ViewInfo {
  std::string layout = "stacked";
  std::vector<FloorEntry> floors;
  std::array<double, 3> min{0.0, 0.0, 0.0};
  std::array<double, 3> max{0.0, 0.0, 0.0};
  //! Layer key ("3p1") -> dynamic config key ("scene_graph_layer3p1")
  std::map<std::string, std::string> layers;
  std::vector<std::string> interlayer;
  //! Highest layer offset of the stacked layout (0 in the other layouts)
  double stack_height = 0.0;
};

std::optional<ViewInfo> parseViewInfo(const std::string& text);

/**
 * @brief Plain values from a config message.
 *
 * <key>/get and <key>/set answer with config_utilities field info ({type: config,
 * fields: [{type: field, name, value}, ...]}) or, after an update, with plain values;
 * both come back as plain values.
 */
YAML::Node configValues(const YAML::Node& message);

//! Readable name of a layer key ("4" -> "Rooms")
std::string layerLabel(const std::string& key);

//! Sort key so layers list top-down (building first, objects last)
int layerOrder(const std::string& key);

//! One YAML line (flow style) for a SetConfig request
std::string flowYaml(const YAML::Node& node);

struct Preset {
  std::string name;
  std::string description;
  //! Partial `view` config
  YAML::Node view;
  //! Layer key -> shown; layers not listed are left as they are
  std::map<std::string, bool> layers;
  std::optional<bool> labels;
  std::optional<bool> interlayer;
  //! "", building, building_top, floor, floor_top
  std::string camera;
  //! floors: current -> keep the panel's floor choice (one floor if all are shown)
  bool current_floor = false;
};

//! Presets in *.yaml files of the given directories, sorted by file name
std::vector<Preset> loadPresets(const std::vector<std::string>& dirs,
                                std::vector<std::string>* errors = nullptr);

std::optional<Preset> parsePreset(const YAML::Node& node, std::string* error = nullptr);

//! Orbit camera pose (RViz Orbit view controller: focal point, distance, pitch, yaw)
struct CameraPose {
  std::array<double, 3> focal{0.0, 0.0, 0.0};
  double distance = 10.0;
  double pitch = 0.6;
  double yaw = 0.8;
};

//! Frame an axis-aligned box from an oblique angle or from straight above
CameraPose frameBox(const std::array<double, 3>& min,
                    const std::array<double, 3>& max,
                    bool top_down,
                    double fov_rad = 0.785);

//! Box of the drawn building (floors' extent, nodes' heights, stacked layers on top)
std::pair<std::array<double, 3>, std::array<double, 3>> buildingBox(const ViewInfo& info);

//! Box of one floor as drawn (its extent, its band, its shift in the exploded layout)
std::pair<std::array<double, 3>, std::array<double, 3>> floorBox(const ViewInfo& info,
                                                                  size_t index);

}  // namespace hydra::visualizer_rviz
