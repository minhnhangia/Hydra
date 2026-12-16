/* -----------------------------------------------------------------------------
 * RViz panel for hydra_visualizer (see dsg_view_panel.h).
 * -------------------------------------------------------------------------- */
#include "hydra_visualizer_rviz/dsg_view_panel.h"

#include <OgreVector3.h>

#include <QFrame>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QScrollArea>
#include <QTabWidget>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <rviz_common/display_context.hpp>
#include <rviz_common/properties/vector_property.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>

namespace hydra::visualizer_rviz {

namespace {

const char* kOrbit = "rviz_default_plugins/Orbit";
const char* kLayerPrefix = "scene_graph_layer";
const char* kInterlayerPrefix = "scene_graph_interlayer_";

const std::vector<std::pair<std::string, QString>> kLayouts{
    {"stacked", "Above mesh"}, {"in_mesh", "In mesh"}, {"exploded", "Exploded"}};

const std::vector<std::pair<std::string, QString>> kMeshColors{
    {"source", "Mesh colours"},
    {"semantic", "Semantic labels"},
    {"floor", "By floor"},
    {"room", "By room"},
    {"uniform", "Grey"}};

bool startsWith(const std::string& text, const std::string& prefix) {
  return text.rfind(prefix, 0) == 0;
}

bool boolAt(const YAML::Node& node, bool fallback) {
  try {
    return node && node.IsScalar() ? node.as<bool>() : fallback;
  } catch (const YAML::Exception&) {
    return fallback;
  }
}

double doubleAt(const YAML::Node& node, double fallback) {
  try {
    return node && node.IsScalar() ? node.as<double>() : fallback;
  } catch (const YAML::Exception&) {
    return fallback;
  }
}

std::string stringAt(const YAML::Node& node, const std::string& fallback) {
  try {
    return node && node.IsScalar() ? node.as<std::string>() : fallback;
  } catch (const YAML::Exception&) {
    return fallback;
  }
}

//! A small checkable button: one of a row of toggles (layouts, floors)
QToolButton* toggleButton(const QString& text, const QString& tip) {
  auto button = new QToolButton();
  button->setText(text);
  button->setToolTip(tip);
  button->setCheckable(true);
  button->setAutoRaise(false);
  button->setToolButtonStyle(Qt::ToolButtonTextOnly);
  button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  return button;
}

//! A bold caption for a row of controls
QLabel* caption(const QString& text) {
  auto label = new QLabel(text);
  label->setStyleSheet("font-weight: bold");
  return label;
}

//! A tab page with a form-like grid
//! A tab page; scrolls when the dock is short, so the tabs never force the panel's height
QWidget* page(QLayout* layout) {
  auto widget = new QWidget();
  layout->setContentsMargins(6, 6, 6, 6);
  widget->setLayout(layout);
  auto scroll = new QScrollArea();
  scroll->setWidget(widget);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  return scroll;
}

}  // namespace

DsgViewPanel::DsgViewPanel(QWidget* parent) : rviz_common::Panel(parent) { buildUi(); }

DsgViewPanel::~DsgViewPanel() {
  info_sub_.reset();
  config_subs_.clear();
  clients_.clear();
}

void DsgViewPanel::buildUi() {
  auto root = new QVBoxLayout(this);
  root->setContentsMargins(4, 4, 4, 4);
  root->setSpacing(4);
  // selected toggles in the highlight colour, so the current layout / floors stand out
  setStyleSheet(
      "QToolButton { padding: 2px 3px; border: 1px solid palette(mid);"
      " background: palette(button); }"
      "QToolButton:hover { border-color: palette(highlight); }"
      "QToolButton:checked { background: palette(highlight);"
      " color: palette(highlighted-text); border-color: palette(highlight); }"
      "QToolButton#settings { border: none; background: transparent; }");
  auto rows = new QGridLayout();
  rows->setHorizontalSpacing(6);
  rows->setVerticalSpacing(4);
  rows->setColumnStretch(1, 1);
  root->addLayout(rows);

  // preset (+ settings button for the visualizer namespace)
  auto presets = new QHBoxLayout();
  preset_combo_ = new QComboBox();
  preset_combo_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  auto apply = new QPushButton("Apply");
  apply->setToolTip("Apply the preset: layout, mesh, layers and camera at once");
  auto settings = new QToolButton();
  settings->setText(QString::fromUtf8("\u2699"));
  settings->setToolTip("Visualizer namespace");
  settings->setObjectName("settings");
  presets->addWidget(preset_combo_, 1);
  presets->addWidget(apply);
  presets->addWidget(settings);
  rows->addWidget(caption("Preset"), 0, 0);
  rows->addLayout(presets, 0, 1);

  // layout: three toggles; the storey gap only in the exploded layout
  auto layout = new QHBoxLayout();
  layout->setSpacing(0);
  layout_group_ = new QButtonGroup(this);
  layout_group_->setExclusive(true);
  stacked_ = toggleButton(kLayouts[0].second, "Each layer lifted above the mesh (Hydra's default)");
  in_mesh_ = toggleButton(kLayouts[1].second,
                          "Every node inside the mesh, at a fixed height above its floor");
  exploded_ = toggleButton(kLayouts[2].second, "In mesh, with the storeys pulled apart");
  layout_group_->addButton(stacked_, 0);
  layout_group_->addButton(in_mesh_, 1);
  layout_group_->addButton(exploded_, 2);
  gap_ = new QDoubleSpinBox();
  gap_->setRange(0.0, 30.0);
  gap_->setSingleStep(0.5);
  gap_->setSuffix(" m");
  gap_->setToolTip("Extra gap between storeys in the exploded layout");
  layout->addWidget(stacked_);
  layout->addWidget(in_mesh_);
  layout->addWidget(exploded_);
  layout->addSpacing(4);
  layout->addWidget(gap_);
  rows->addWidget(caption("Layout"), 1, 0);
  rows->addLayout(layout, 1, 1);

  // floors: one toggle per floor, filled from view_info
  auto floors = new QHBoxLayout();
  floors->setSpacing(0);
  floors_box_ = new QWidget();
  floors_row_ = new QHBoxLayout(floors_box_);
  floors_row_->setContentsMargins(0, 0, 0, 0);
  floors_row_->setSpacing(0);
  auto all = new QToolButton();
  all->setText("All");
  all->setToolTip("Show every floor");
  floors->addWidget(floors_box_, 1);
  floors->addSpacing(4);
  floors->addWidget(all);
  rows->addWidget(caption("Floors"), 2, 0);
  rows->addLayout(floors, 2, 1);

  // camera shortcuts
  auto camera = new QHBoxLayout();
  camera->setSpacing(0);
  const std::vector<std::tuple<QString, std::string, QString>> cameras{
      {"Building", "building", "Frame the whole building from an angle"},
      {"Top", "building_top", "The whole building from straight above"},
      {"Floor", "floor", "Frame the selected floor (the lowest shown) from an angle"},
      {"Floor plan", "floor_top", "The selected floor from straight above"}};
  for (const auto& [label, which, tip] : cameras) {
    auto button = new QToolButton();
    button->setText(label);
    button->setToolTip(tip);
    button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    camera->addWidget(button);
    connect(button, &QToolButton::clicked, this, [this, which = which]() {
      applyCamera(which);
    });
  }
  rows->addWidget(caption("Camera"), 3, 0);
  rows->addLayout(camera, 3, 1);

  // details in tabs
  auto tabs = new QTabWidget();
  tabs->setDocumentMode(true);

  auto mesh = new QGridLayout();
  opacity_ = new QSlider(Qt::Horizontal);
  opacity_->setRange(0, 100);
  opacity_->setToolTip("Mesh opacity (applied when the slider is released)");
  opacity_label_ = new QLabel("100 %");
  opacity_label_->setMinimumWidth(40);
  mesh_color_ = new QComboBox();
  for (const auto& [value, label] : kMeshColors) {
    mesh_color_->addItem(label, QString::fromStdString(value));
  }
  cutaway_ = new QCheckBox("Cut away above");
  cutaway_->setToolTip("Hide the mesh higher than this above each floor (see inside rooms)");
  cutaway_m_ = new QDoubleSpinBox();
  cutaway_m_->setRange(0.3, 5.0);
  cutaway_m_->setSingleStep(0.1);
  cutaway_m_->setValue(1.8);
  cutaway_m_->setSuffix(" m");
  mesh->addWidget(new QLabel("Opacity"), 0, 0);
  mesh->addWidget(opacity_, 0, 1);
  mesh->addWidget(opacity_label_, 0, 2);
  mesh->addWidget(new QLabel("Colour"), 1, 0);
  mesh->addWidget(mesh_color_, 1, 1, 1, 2);
  mesh->addWidget(cutaway_, 2, 0, 1, 2);
  mesh->addWidget(cutaway_m_, 2, 2);
  mesh->setColumnStretch(1, 1);
  mesh->setRowStretch(3, 1);
  tabs->addTab(page(mesh), "Mesh");

  auto layers = new QVBoxLayout();
  layers_box_ = new QWidget();
  layers_grid_ = new QGridLayout(layers_box_);
  layers_grid_->setContentsMargins(0, 0, 0, 0);
  layers_grid_->setVerticalSpacing(2);
  labels_ = new QCheckBox("Labels");
  interlayer_ = new QCheckBox("Hierarchy edges");
  interlayer_->setToolTip("Edges between layers (parent - child)");
  auto extras = new QHBoxLayout();
  extras->addWidget(labels_);
  extras->addWidget(interlayer_);
  extras->addStretch(1);
  auto size = new QHBoxLayout();
  node_size_ = new QSlider(Qt::Horizontal);
  node_size_->setRange(0, 40);
  node_size_->setToolTip("Scales nodes, edges and labels of every layer");
  node_size_label_ = new QLabel("1.0x");
  node_size_label_->setMinimumWidth(40);
  size->addWidget(new QLabel("Node size"));
  size->addWidget(node_size_, 1);
  size->addWidget(node_size_label_);
  auto line = new QFrame();
  line->setFrameShape(QFrame::HLine);
  line->setFrameShadow(QFrame::Sunken);
  layers->addWidget(layers_box_);
  layers->addWidget(line);
  layers->addLayout(extras);
  layers->addLayout(size);
  layers->addStretch(1);
  tabs->addTab(page(layers), "Layers");
  root->addWidget(tabs, 1);

  status_ = new QLabel("waiting for the visualizer...");
  status_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  root->addWidget(status_);

  // signals
  connect(settings, &QToolButton::clicked, this, [this]() {
    bool ok = false;
    const auto text = QInputDialog::getText(this,
                                            "Scene Graph View",
                                            "Namespace of the hydra_visualizer node:",
                                            QLineEdit::Normal,
                                            QString::fromStdString(ns_),
                                            &ok);
    if (ok && !text.trimmed().isEmpty()) {
      ns_ = text.trimmed().toStdString();
      connectToNode();
      Q_EMIT configChanged();
    }
  });
  connect(preset_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
    preset_combo_->setToolTip(i >= 0 && i < static_cast<int>(presets_.size())
                                  ? QString::fromStdString(presets_[i].description)
                                  : QString());
  });
  connect(apply, &QPushButton::clicked, this, [this]() {
    applyPreset(preset_combo_->currentIndex());
  });
  connect(layout_group_, QOverload<int>::of(&QButtonGroup::idClicked), this, [this](int id) {
    gap_->setVisible(id == 2);
    YAML::Node values;
    values["layout"] = kLayouts.at(id).first;
    setView(values);
  });
  connect(gap_, &QDoubleSpinBox::editingFinished, this, [this]() {
    YAML::Node values;
    values["explode_gap_m"] = gap_->value();
    setView(values);
  });
  connect(opacity_, &QSlider::valueChanged, this, [this](int value) {
    opacity_label_->setText(QString("%1 %").arg(value));
    if (!opacity_->isSliderDown() && !syncing_) {
      YAML::Node values;
      values["mesh_alpha"] = value / 100.0;
      setView(values);
    }
  });
  connect(opacity_, &QSlider::sliderReleased, this, [this]() {
    YAML::Node values;
    values["mesh_alpha"] = opacity_->value() / 100.0;
    setView(values);
  });
  connect(mesh_color_, QOverload<int>::of(&QComboBox::activated), this, [this](int index) {
    YAML::Node values;
    values["mesh_color"] = mesh_color_->itemData(index).toString().toStdString();
    setView(values);
  });
  connect(all, &QToolButton::clicked, this, [this]() {
    for (auto check : floor_checks_) {
      const QSignalBlocker blocker(check);
      check->setChecked(true);
    }
    sendFloors();
  });
  connect(cutaway_, &QCheckBox::toggled, this, [this](bool) { sendCutaway(); });
  connect(cutaway_m_, &QDoubleSpinBox::editingFinished, this, [this]() {
    if (cutaway_->isChecked()) {
      sendCutaway();
    }
  });
  connect(labels_, &QCheckBox::clicked, this, [this](bool shown) { setLabels(shown); });
  connect(interlayer_, &QCheckBox::clicked, this, [this](bool shown) {
    setInterlayer(shown);
  });
  connect(node_size_, &QSlider::valueChanged, this, [this](int value) {
    node_size_label_->setText(QString::number(nodeScaleFromSlider(value), 'f', 2) + "x");
    if (!node_size_->isSliderDown() && !syncing_) {
      YAML::Node values;
      values["node_scale"] = nodeScaleFromSlider(value);
      setView(values);
    }
  });
  connect(node_size_, &QSlider::sliderReleased, this, [this]() {
    YAML::Node values;
    values["node_scale"] = nodeScaleFromSlider(node_size_->value());
    setView(values);
  });

  // start from the defaults until the visualizer reports its state
  YAML::Node defaults;
  defaults["layout"] = "stacked";
  defaults["mesh_alpha"] = 1.0;
  defaults["node_scale"] = 1.0;
  defaults["explode_gap_m"] = 4.0;
  syncView(defaults);
}

void DsgViewPanel::onInitialize() {
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    setStatus("no ROS node in RViz", true);
    return;
  }

  node_ = abstraction->get_raw_node();
  reloadPresets();
  connectToNode();
}

void DsgViewPanel::load(const rviz_common::Config& config) {
  rviz_common::Panel::load(config);
  QString ns, presets;
  if (config.mapGetString("Namespace", &ns) && !ns.isEmpty()) {
    ns_ = ns.toStdString();
  }

  if (config.mapGetString("Preset Directory", &presets)) {
    preset_dir_ = presets.toStdString();
  }

  if (node_) {
    reloadPresets();
    connectToNode();
  }
}

void DsgViewPanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  config.mapSetValue("Namespace", QString::fromStdString(ns_));
  config.mapSetValue("Preset Directory", QString::fromStdString(preset_dir_));
}

void DsgViewPanel::connectToNode() {
  if (!node_) {
    return;
  }

  info_sub_.reset();
  config_subs_.clear();
  clients_.clear();
  info_.reset();
  layer_values_.clear();
  label_layers_.clear();
  interlayer_defaults_.clear();
  if (!ns_.empty() && ns_.front() != '/') {
    ns_ = "/" + ns_;
  }
  while (ns_.size() > 1 && ns_.back() == '/') {
    ns_.pop_back();
  }

  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  info_sub_ = node_->create_subscription<StringMsg>(
      ns_ + "/view_info", qos, [this](const StringMsg::ConstSharedPtr& msg) {
        const auto text = msg->data;
        QMetaObject::invokeMethod(
            this, [this, text]() { onViewInfo(text); }, Qt::QueuedConnection);
      });
  subscribeConfig("view");
  setStatus(QString("waiting for %1/view_info ...").arg(QString::fromStdString(ns_)));
}

void DsgViewPanel::subscribeConfig(const std::string& key) {
  if (!node_ || config_subs_.count(key)) {
    return;
  }

  const auto qos = rclcpp::QoS(1).transient_local().reliable();
  config_subs_[key] = node_->create_subscription<StringMsg>(
      ns_ + "/" + key + "/get", qos, [this, key](const StringMsg::ConstSharedPtr& msg) {
        const auto text = msg->data;
        QMetaObject::invokeMethod(
            this, [this, key, text]() { onConfig(key, text); }, Qt::QueuedConnection);
      });
}

void DsgViewPanel::onViewInfo(const std::string& text) {
  auto info = parseViewInfo(text);
  if (!info) {
    setStatus("could not read view_info", true);
    return;
  }

  const bool floors_changed =
      !info_ || info_->floors.size() != info->floors.size() ||
      !std::equal(info->floors.begin(),
                  info->floors.end(),
                  info_->floors.begin(),
                  [](const auto& a, const auto& b) { return a.id == b.id; });
  const bool layers_changed = !info_ || info_->layers != info->layers;
  const bool first = !info_;
  info_ = std::move(info);

  if (floors_changed) {
    rebuildFloors();
  }

  if (layers_changed) {
    rebuildLayers();
  }

  for (const auto& [key, config_key] : info_->layers) {
    subscribeConfig(config_key);
  }

  for (const auto& key : info_->interlayer) {
    subscribeConfig(key);
  }

  if (first) {
    setStatus(QString("connected: %1 floors, %2 layers")
                  .arg(info_->floors.size())
                  .arg(info_->layers.size()));
  }

  if (pending_camera_) {
    const auto which = *pending_camera_;
    pending_camera_.reset();
    applyCamera(which);
  }
}

void DsgViewPanel::onConfig(const std::string& key, const std::string& text) {
  YAML::Node values;
  try {
    values = configValues(YAML::Load(text));
  } catch (const YAML::Exception&) {
    return;
  }

  if (key == "view") {
    view_values_ = values;
    syncView(values);
    return;
  }

  if (startsWith(key, kLayerPrefix)) {
    const bool first = !layer_values_.count(key);
    layer_values_[key] = values;
    const bool text = boolAt(values["text"]["draw"], false);
    if (first && text) {
      label_layers_.insert(key);
    }

    for (const auto& [layer, config_key] : info_ ? info_->layers
                                                 : std::map<std::string, std::string>{}) {
      const auto check = layer_checks_.find(layer);
      if (config_key == key && check != layer_checks_.end()) {
        const QSignalBlocker blocker(check->second);
        check->second->setChecked(boolAt(values["visualize"], true));
      }
    }

    bool any_label = false;
    for (const auto& label_key : label_layers_) {
      const auto iter = layer_values_.find(label_key);
      any_label |= iter != layer_values_.end() && boolAt(iter->second["text"]["draw"], false);
    }
    const QSignalBlocker blocker(labels_);
    labels_->setChecked(any_label);
    return;
  }

  if (startsWith(key, kInterlayerPrefix)) {
    const bool draw = boolAt(values["draw"], true);
    if (!interlayer_defaults_.count(key)) {
      interlayer_defaults_[key] = draw;
    }

    layer_values_[key] = values;
    bool any = false;
    for (const auto& [edge_key, shown] : interlayer_defaults_) {
      const auto iter = layer_values_.find(edge_key);
      any |= iter != layer_values_.end() && boolAt(iter->second["draw"], true);
    }
    const QSignalBlocker blocker(interlayer_);
    interlayer_->setChecked(any);
  }
}

void DsgViewPanel::syncView(const YAML::Node& values) {
  syncing_ = true;
  const auto layout = stringAt(values["layout"], "stacked");
  for (size_t i = 0; i < kLayouts.size(); ++i) {
    if (kLayouts[i].first == layout) {
      const QSignalBlocker blocker(layout_group_);
      layout_group_->button(i)->setChecked(true);
    }
  }
  gap_->setVisible(layout == "exploded");

  {
    const QSignalBlocker blocker(gap_);
    gap_->setValue(doubleAt(values["explode_gap_m"], gap_->value()));
  }

  if (!opacity_->isSliderDown()) {
    const QSignalBlocker blocker(opacity_);
    const int alpha = static_cast<int>(std::lround(100.0 * doubleAt(values["mesh_alpha"], 1.0)));
    opacity_->setValue(alpha);
    opacity_label_->setText(QString("%1 %").arg(alpha));
  }

  {
    const auto color = QString::fromStdString(stringAt(values["mesh_color"], "source"));
    const QSignalBlocker blocker(mesh_color_);
    const int index = mesh_color_->findData(color);
    mesh_color_->setCurrentIndex(index >= 0 ? index : 0);
  }

  std::set<std::string> shown;
  if (values["floors"] && values["floors"].IsSequence()) {
    for (const auto& floor : values["floors"]) {
      shown.insert(stringAt(floor, ""));
    }
  }

  for (auto check : floor_checks_) {
    const QSignalBlocker blocker(check);
    check->setChecked(shown.empty() || shown.count(check->text().toStdString()));
  }

  const double cutaway = doubleAt(values["cutaway_m"], 0.0);
  {
    const QSignalBlocker a(cutaway_);
    const QSignalBlocker b(cutaway_m_);
    cutaway_->setChecked(cutaway > 0.0);
    if (cutaway > 0.0) {
      cutaway_m_->setValue(cutaway);
    }
  }

  if (!node_size_->isSliderDown()) {
    const QSignalBlocker blocker(node_size_);
    const double scale = doubleAt(values["node_scale"], 1.0);
    node_size_->setValue(sliderFromNodeScale(scale));
    node_size_label_->setText(QString::number(scale, 'f', 2) + "x");
  }

  syncing_ = false;
}

void DsgViewPanel::rebuildFloors() {
  for (auto check : floor_checks_) {
    floors_row_->removeWidget(check);
    check->deleteLater();
  }
  floor_checks_.clear();
  if (no_floors_) {
    floors_row_->removeWidget(no_floors_);
    no_floors_->deleteLater();
    no_floors_ = nullptr;
  }

  if (!info_) {
    return;
  }

  for (const auto& floor : info_->floors) {
    auto check = toggleButton(QString::fromStdString(floor.id),
                              QString("Show floor %1 (at %2 m)")
                                  .arg(QString::fromStdString(floor.id))
                                  .arg(floor.z, 0, 'f', 2));
    check->setChecked(floor.visible);
    floors_row_->addWidget(check);
    connect(check, &QToolButton::toggled, this, [this](bool) { sendFloors(); });
    floor_checks_.push_back(check);
  }

  if (floor_checks_.empty()) {
    no_floors_ = new QLabel("this graph has no floors");
    no_floors_->setStyleSheet("color: gray");
    floors_row_->addWidget(no_floors_);
  }
}

void DsgViewPanel::rebuildLayers() {
  for (auto& [key, check] : layer_checks_) {
    layers_grid_->removeWidget(check);
    check->deleteLater();
  }
  layer_checks_.clear();

  if (!info_) {
    return;
  }

  std::vector<std::string> keys;
  for (const auto& [key, config_key] : info_->layers) {
    keys.push_back(key);
  }
  std::sort(keys.begin(), keys.end(), [](const auto& a, const auto& b) {
    return layerOrder(a) < layerOrder(b);
  });

  for (size_t i = 0; i < keys.size(); ++i) {
    const auto key = keys[i];
    auto check = new QCheckBox(QString::fromStdString(layerLabel(key)));
    check->setChecked(true);
    layers_grid_->addWidget(check, i / 2, i % 2);
    connect(check, &QCheckBox::clicked, this, [this, key](bool shown) {
      if (!info_ || !info_->layers.count(key)) {
        return;
      }
      YAML::Node values;
      values["visualize"] = shown;
      setConfig(info_->layers.at(key), values);
    });
    layer_checks_[key] = check;
  }
}

void DsgViewPanel::setConfig(const std::string& key, const YAML::Node& values) {
  if (!node_) {
    return;
  }

  auto& client = clients_[key];
  if (!client) {
    client = node_->create_client<SetConfig>(ns_ + "/" + key + "/set");
  }

  if (!client->service_is_ready()) {
    setStatus(QString("%1/%2/set is not available: is the visualizer running?")
                  .arg(QString::fromStdString(ns_), QString::fromStdString(key)),
              true);
    return;
  }

  auto request = std::make_shared<SetConfig::Request>();
  request->data = flowYaml(values);
  client->async_send_request(
      request, [this, key](rclcpp::Client<SetConfig>::SharedFuture future) {
        std::string error;
        try {
          const auto reply = YAML::Load(future.get()->data);
          if (reply.IsMap() && reply["error"]) {
            error = reply["error"].as<std::string>();
          }
        } catch (const std::exception& e) {
          error = e.what();
        }

        QMetaObject::invokeMethod(
            this,
            [this, key, error]() {
              if (error.empty()) {
                setStatus(QString("updated %1").arg(QString::fromStdString(key)));
              } else {
                setStatus(QString::fromStdString(key + ": " + error), true);
              }
            },
            Qt::QueuedConnection);
      });
  setStatus(QString("updating %1 ...").arg(QString::fromStdString(key)));
}

void DsgViewPanel::setView(const YAML::Node& values) {
  if (!syncing_) {
    setConfig("view", values);
  }
}

void DsgViewPanel::sendFloors() {
  std::vector<std::string> shown;
  for (auto check : floor_checks_) {
    if (check->isChecked()) {
      shown.push_back(check->text().toStdString());
    }
  }

  if (shown.empty() || shown.size() == floor_checks_.size()) {
    shown.clear();
    for (auto check : floor_checks_) {
      const QSignalBlocker blocker(check);
      check->setChecked(true);
    }
  }

  YAML::Node values;
  values["floors"] = shown;
  if (shown.empty()) {
    values["floors"] = YAML::Node(YAML::NodeType::Sequence);
  }
  setView(values);
}

void DsgViewPanel::sendCutaway() {
  YAML::Node values;
  values["cutaway_m"] = cutaway_->isChecked() ? cutaway_m_->value() : 0.0;
  setView(values);
}

void DsgViewPanel::setLabels(bool shown) {
  auto keys = label_layers_;
  if (keys.empty() && info_) {
    for (const auto& layer : {"2", "4", "4p1", "5", "6"}) {
      if (info_->layers.count(layer)) {
        keys.insert(info_->layers.at(layer));
      }
    }
  }

  YAML::Node values;
  values["text"]["draw"] = shown;
  for (const auto& key : keys) {
    setConfig(key, values);
  }
}

void DsgViewPanel::setInterlayer(bool shown) {
  for (const auto& [key, default_draw] : interlayer_defaults_) {
    YAML::Node values;
    values["draw"] = shown && default_draw;
    setConfig(key, values);
  }
}

void DsgViewPanel::applyPreset(int index) {
  if (index < 0 || index >= static_cast<int>(presets_.size())) {
    return;
  }

  const auto& preset = presets_[index];
  YAML::Node view = preset.view ? YAML::Clone(preset.view) : YAML::Node(YAML::NodeType::Map);
  if (preset.current_floor) {
    std::vector<std::string> shown;
    for (auto check : floor_checks_) {
      if (check->isChecked()) {
        shown.push_back(check->text().toStdString());
      }
    }
    if (shown.size() == floor_checks_.size() && !shown.empty()) {
      shown = {shown.front()};  // all shown: the lowest floor
    }
    view["floors"] = shown;
  }

  if (view.size() > 0) {
    setConfig("view", view);
  }

  if (info_) {
    for (const auto& [pattern, shown] : preset.layers) {
      const bool wildcard = !pattern.empty() && pattern.back() == '*';
      const auto prefix = wildcard ? pattern.substr(0, pattern.size() - 1) : pattern;
      for (const auto& [key, config_key] : info_->layers) {
        if (wildcard ? startsWith(key, prefix) : key == pattern) {
          YAML::Node values;
          values["visualize"] = shown;
          setConfig(config_key, values);
        }
      }
    }
  }

  if (preset.labels) {
    setLabels(*preset.labels);
  }

  if (preset.interlayer) {
    setInterlayer(*preset.interlayer);
  }

  if (!preset.camera.empty()) {
    // frame after the visualizer reports the new layout (view_info), or soon anyway
    pending_camera_ = preset.camera;
    QTimer::singleShot(1500, this, [this]() {
      if (pending_camera_) {
        const auto which = *pending_camera_;
        pending_camera_.reset();
        applyCamera(which);
      }
    });
  }

  setStatus(QString("preset: %1").arg(QString::fromStdString(preset.name)));
}

void DsgViewPanel::applyCamera(const std::string& which) {
  if (!info_) {
    pending_camera_ = which;
    return;
  }

  const bool top = which.size() > 4 && which.substr(which.size() - 4) == "_top";
  std::pair<std::array<double, 3>, std::array<double, 3>> box;
  if (startsWith(which, "floor")) {
    size_t index = 0;
    for (size_t i = 0; i < floor_checks_.size() && i < info_->floors.size(); ++i) {
      if (floor_checks_[i]->isChecked()) {
        index = i;
        break;
      }
    }
    box = floorBox(*info_, index);
  } else {
    box = buildingBox(*info_);
  }

  const auto pose = frameBox(box.first, box.second, top);
  auto manager = getDisplayContext()->getViewManager();
  if (!manager) {
    return;
  }

  if (!manager->getCurrent() || manager->getCurrent()->getClassId() != kOrbit) {
    manager->setCurrentViewControllerType(kOrbit);
  }

  auto controller = manager->getCurrent();
  if (!controller || controller->getClassId() != kOrbit) {
    setStatus("camera: could not switch to the Orbit view", true);
    return;
  }

  auto focal = dynamic_cast<rviz_common::properties::VectorProperty*>(
      controller->subProp("Focal Point"));
  if (focal) {
    focal->setVector(Ogre::Vector3(pose.focal[0], pose.focal[1], pose.focal[2]));
  }
  controller->subProp("Distance")->setValue(pose.distance);
  controller->subProp("Pitch")->setValue(pose.pitch);
  controller->subProp("Yaw")->setValue(pose.yaw);
  setStatus(QString("camera: %1").arg(QString::fromStdString(which)));
}

void DsgViewPanel::reloadPresets() {
  std::vector<std::string> dirs;
  try {
    dirs.push_back(ament_index_cpp::get_package_share_directory("hydra_visualizer_rviz") +
                   "/presets");
  } catch (const std::exception&) {
  }
  if (!preset_dir_.empty()) {
    dirs.push_back(preset_dir_);
  }

  std::vector<std::string> errors;
  presets_ = loadPresets(dirs, &errors);
  const QSignalBlocker blocker(preset_combo_);
  preset_combo_->clear();
  for (const auto& preset : presets_) {
    preset_combo_->addItem(QString::fromStdString(preset.name));
  }
  for (int i = 0; i < static_cast<int>(presets_.size()); ++i) {
    preset_combo_->setItemData(
        i, QString::fromStdString(presets_[i].description), Qt::ToolTipRole);
  }
  preset_combo_->setToolTip(presets_.empty() ? "no presets found"
                                             : QString::fromStdString(presets_[0].description));
  if (!errors.empty()) {
    setStatus(QString::fromStdString("preset error: " + errors.front()), true);
  }
}

void DsgViewPanel::setStatus(const QString& text, bool error) {
  status_->setText(QString::fromUtf8(error ? "\u26a0 " : "") + text);
  status_->setToolTip(text);
  status_->setStyleSheet(error ? "color: #c0392b" : "color: gray");
}

double DsgViewPanel::nodeScaleFromSlider(int value) const {
  return std::pow(2.0, (value - 20) / 10.0);  // 0.25x .. 4x, 1x in the middle
}

int DsgViewPanel::sliderFromNodeScale(double scale) const {
  const int value = static_cast<int>(std::lround(20 + 10 * std::log2(std::max(scale, 1e-3))));
  return std::clamp(value, 0, 40);
}

}  // namespace hydra::visualizer_rviz

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(hydra::visualizer_rviz::DsgViewPanel, rviz_common::Panel)
