/* -----------------------------------------------------------------------------
 * RViz panel for hydra_visualizer: layout (layers above / inside the mesh / storeys
 * apart), mesh opacity and colour, floor isolation, ceiling cutaway, layer toggles,
 * node size, presets and camera shortcuts.
 *
 * A thin client: every control writes the visualizer's dynamic configs through their
 * <ns>/<key>/set services and follows the latched <ns>/<key>/get topics, so the panel
 * always shows the node's real state (see panel_model.h for the contract).
 * -------------------------------------------------------------------------- */
#pragma once

#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSlider>
#include <QToolButton>
#include <config_utilities_msgs/srv/set_config.hpp>
#include <map>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <set>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

#include "hydra_visualizer_rviz/panel_model.h"

namespace hydra::visualizer_rviz {

class DsgViewPanel : public rviz_common::Panel {
  Q_OBJECT
  friend class PanelTestAccess;  // feeds view_info in the offscreen render test

 public:
  explicit DsgViewPanel(QWidget* parent = nullptr);
  ~DsgViewPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config& config) override;
  void save(rviz_common::Config config) const override;

 private:
  using SetConfig = config_utilities_msgs::srv::SetConfig;
  using StringMsg = std_msgs::msg::String;

  void buildUi();
  void connectToNode();
  void subscribeConfig(const std::string& key);

  // ROS -> UI (always on the Qt thread)
  void onViewInfo(const std::string& text);
  void onConfig(const std::string& key, const std::string& text);
  void syncView(const YAML::Node& values);
  void rebuildFloors();
  void rebuildLayers();

  // UI -> ROS
  void setConfig(const std::string& key, const YAML::Node& values);
  void setView(const YAML::Node& values);
  void sendFloors();
  void sendCutaway();
  void setLabels(bool shown);
  void setInterlayer(bool shown);
  void applyPreset(int index);
  void applyCamera(const std::string& which);
  void reloadPresets();
  void setStatus(const QString& text, bool error = false);

  double nodeScaleFromSlider(int value) const;
  int sliderFromNodeScale(double scale) const;

  // ROS
  rclcpp::Node::SharedPtr node_;
  std::string ns_ = "/hydra_dsg_visualizer";
  std::string preset_dir_;
  rclcpp::Subscription<StringMsg>::SharedPtr info_sub_;
  std::map<std::string, rclcpp::Subscription<StringMsg>::SharedPtr> config_subs_;
  std::map<std::string, rclcpp::Client<SetConfig>::SharedPtr> clients_;

  // state from the visualizer
  std::optional<ViewInfo> info_;
  YAML::Node view_values_;
  std::map<std::string, YAML::Node> layer_values_;  // config key -> values
  std::set<std::string> label_layers_;               // layer config keys with labels
  std::map<std::string, bool> interlayer_defaults_;  // interlayer key -> draw at start
  std::vector<Preset> presets_;
  std::optional<std::string> pending_camera_;
  bool syncing_ = false;

  // widgets
  QLabel* status_ = nullptr;
  QComboBox* preset_combo_ = nullptr;
  QButtonGroup* layout_group_ = nullptr;
  QToolButton* stacked_ = nullptr;
  QToolButton* in_mesh_ = nullptr;
  QToolButton* exploded_ = nullptr;
  QDoubleSpinBox* gap_ = nullptr;
  QSlider* opacity_ = nullptr;
  QLabel* opacity_label_ = nullptr;
  QComboBox* mesh_color_ = nullptr;
  QWidget* floors_box_ = nullptr;
  QHBoxLayout* floors_row_ = nullptr;
  std::vector<QToolButton*> floor_checks_;
  QLabel* no_floors_ = nullptr;
  QCheckBox* cutaway_ = nullptr;
  QDoubleSpinBox* cutaway_m_ = nullptr;
  QWidget* layers_box_ = nullptr;
  QGridLayout* layers_grid_ = nullptr;
  std::map<std::string, QCheckBox*> layer_checks_;  // layer key -> checkbox
  QCheckBox* labels_ = nullptr;
  QCheckBox* interlayer_ = nullptr;
  QSlider* node_size_ = nullptr;
  QLabel* node_size_label_ = nullptr;
};

}  // namespace hydra::visualizer_rviz
