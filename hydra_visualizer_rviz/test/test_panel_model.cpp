/* -----------------------------------------------------------------------------
 * Tests for the RViz panel's Qt-free logic.
 * -------------------------------------------------------------------------- */
#include <gtest/gtest.h>

#include <cmath>

#include "hydra_visualizer_rviz/panel_model.h"

namespace hydra::visualizer_rviz {

namespace {

const char* kViewInfo = R"(
layout: in_mesh
floors:
  - {id: F0, z: 0.0, shift: 0, visible: true, min: [-10, -5], max: [10, 5]}
  - {id: F1, z: 3.2, shift: 0, visible: false, min: [-9, -4], max: [9, 4]}
bounds: {min: [-11, -6, 0], max: [11, 6, 6]}
layers: {4: scene_graph_layer4, 3p1: scene_graph_layer3p1}
interlayer: [scene_graph_interlayer_layer5_to_layer4]
stack_height: 0
)";

}  // namespace

TEST(PanelModel, parsesViewInfo) {
  const auto info = parseViewInfo(kViewInfo);
  ASSERT_TRUE(info);
  EXPECT_EQ(info->layout, "in_mesh");
  ASSERT_EQ(info->floors.size(), 2u);
  EXPECT_EQ(info->floors[1].id, "F1");
  EXPECT_DOUBLE_EQ(info->floors[1].z, 3.2);
  EXPECT_FALSE(info->floors[1].visible);
  EXPECT_DOUBLE_EQ(info->floors[0].max[0], 10.0);
  EXPECT_EQ(info->layers.at("3p1"), "scene_graph_layer3p1");
  ASSERT_EQ(info->interlayer.size(), 1u);
  EXPECT_DOUBLE_EQ(info->max[2], 6.0);
}

TEST(PanelModel, rejectsBrokenViewInfo) {
  EXPECT_FALSE(parseViewInfo("[unclosed"));
  EXPECT_FALSE(parseViewInfo("just text"));
  const auto empty = parseViewInfo("{}");
  ASSERT_TRUE(empty);
  EXPECT_TRUE(empty->floors.empty());
}

TEST(PanelModel, configValuesFromFieldInfo) {
  // the shape config_utilities' getInfo() answers with
  const auto info = YAML::Load(R"(
type: config
name: LayerConfig
fields:
  - {type: field, name: visualize, value: false, default: false}
  - type: config
    name: LayerConfig::Text
    field_name: text
    fields:
      - {type: field, name: draw, value: true, default: false}
)");
  const auto values = configValues(info);
  EXPECT_FALSE(values["visualize"].as<bool>());
  EXPECT_TRUE(values["text"]["draw"].as<bool>());

  // plain values (sent after updates) pass through
  const auto plain = configValues(YAML::Load("{visualize: true}"));
  EXPECT_TRUE(plain["visualize"].as<bool>());
}

TEST(PanelModel, layerLabelsAndOrder) {
  EXPECT_EQ(layerLabel("4"), "Rooms (4)");
  EXPECT_EQ(layerLabel("4p1"), "Connectors (4p1)");
  EXPECT_EQ(layerLabel("2p98"), "Agents (2p98)");
  EXPECT_EQ(layerLabel("9"), "Layer 9");
  EXPECT_LT(layerOrder("6"), layerOrder("5"));
  EXPECT_LT(layerOrder("4"), layerOrder("4p1"));
  EXPECT_LT(layerOrder("4p1"), layerOrder("3"));
}

TEST(PanelModel, flowYamlIsOneLine) {
  YAML::Node node;
  node["floors"].push_back("F1");
  node["mesh_alpha"] = 0.3;
  const auto text = flowYaml(node);
  EXPECT_EQ(text.find('\n'), std::string::npos);
  const auto back = YAML::Load(text);
  EXPECT_EQ(back["floors"][0].as<std::string>(), "F1");
  EXPECT_DOUBLE_EQ(back["mesh_alpha"].as<double>(), 0.3);
}

TEST(PanelModel, parsesPresets) {
  std::string error;
  const auto preset = parsePreset(YAML::Load(R"(
name: Plan
view: {layout: in_mesh, floors: current, cutaway_m: 1.8}
layers: {"4": true, "2p*": false}
labels: false
camera: floor_top
)"),
                                  &error);
  ASSERT_TRUE(preset) << error;
  EXPECT_TRUE(preset->current_floor);
  EXPECT_FALSE(preset->view["floors"]);  // resolved by the panel
  EXPECT_EQ(preset->view["layout"].as<std::string>(), "in_mesh");
  EXPECT_FALSE(preset->layers.at("2p*"));
  EXPECT_EQ(preset->labels, false);
  EXPECT_FALSE(preset->interlayer);

  EXPECT_FALSE(parsePreset(YAML::Load("{view: {}}"), &error));  // no name
  EXPECT_FALSE(parsePreset(YAML::Load("{name: x, camera: sideways}"), &error));
  EXPECT_FALSE(parsePreset(YAML::Load("{name: x, view: {floors: some}}"), &error));
}

TEST(PanelModel, shippedPresetsLoad) {
  std::vector<std::string> errors;
  const auto presets = loadPresets({PRESET_DIR}, &errors);
  EXPECT_TRUE(errors.empty()) << errors.front();
  ASSERT_EQ(presets.size(), 4u);
  EXPECT_EQ(presets.front().name, "Hierarchy overview");
  for (const auto& preset : presets) {
    EXPECT_FALSE(preset.description.empty()) << preset.name;
  }
}

TEST(PanelModel, frameBoxCentresAndFits) {
  const auto oblique = frameBox({-10, -5, 0}, {10, 5, 6}, false);
  EXPECT_DOUBLE_EQ(oblique.focal[0], 0.0);
  EXPECT_DOUBLE_EQ(oblique.focal[2], 3.0);
  EXPECT_GT(oblique.distance, 11.0);  // farther than the half diagonal
  EXPECT_LT(oblique.pitch, 1.0);

  const auto top = frameBox({-10, -5, 0}, {10, 5, 6}, true);
  EXPECT_GT(top.pitch, 1.5);
  EXPECT_LT(top.pitch, M_PI / 2);

  const auto point = frameBox({1, 1, 1}, {1, 1, 1}, false);
  EXPECT_GE(point.distance, 2.0);
}

TEST(PanelModel, boxesFollowTheLayout) {
  auto info = *parseViewInfo(kViewInfo);
  const auto [bmin, bmax] = buildingBox(info);
  EXPECT_DOUBLE_EQ(bmin[0], -11.0);
  EXPECT_GE(bmax[2], 6.0);

  info.stack_height = 40.0;
  EXPECT_GE(buildingBox(info).second[2], 46.0);  // stacked layers on top

  info.floors[1].shift = 4.0;
  const auto [fmin, fmax] = floorBox(info, 1);
  EXPECT_DOUBLE_EQ(fmin[2], 7.2);
  EXPECT_DOUBLE_EQ(fmin[0], -9.0);
  EXPECT_GT(fmax[2], fmin[2]);
  EXPECT_EQ(floorBox(info, 7).first, buildingBox(info).first);  // out of range
}

}  // namespace hydra::visualizer_rviz
