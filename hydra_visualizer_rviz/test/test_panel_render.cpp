/* -----------------------------------------------------------------------------
 * Build the panel offscreen with a sample view_info and check its controls.
 * With PANEL_PNG=<file> set, also saves a picture of it (for reviewing the layout).
 * -------------------------------------------------------------------------- */
#include <gtest/gtest.h>

#include <QApplication>
#include <QTabWidget>
#include <QToolButton>

#include "hydra_visualizer_rviz/dsg_view_panel.h"

namespace hydra::visualizer_rviz {

class PanelTestAccess {
 public:
  static void viewInfo(DsgViewPanel& panel, const std::string& text) {
    panel.onViewInfo(text);
  }
  static void view(DsgViewPanel& panel, const std::string& text) {
    panel.syncView(YAML::Load(text));
  }
  static size_t floors(const DsgViewPanel& panel) { return panel.floor_checks_.size(); }
  static size_t layers(const DsgViewPanel& panel) { return panel.layer_checks_.size(); }
  static bool gapShown(const DsgViewPanel& panel) { return !panel.gap_->isHidden(); }
};

TEST(PanelRender, buildsFromViewInfo) {
  qputenv("QT_QPA_PLATFORM", "offscreen");
  int argc = 1;
  char name[] = "test_panel_render";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);

  DsgViewPanel panel;
  PanelTestAccess::viewInfo(panel, R"(
layout: exploded
floors:
  - {id: F0, z: 0.0, shift: 0, visible: true, min: [-10, -5], max: [10, 5]}
  - {id: F1, z: 3.2, shift: 4, visible: true, min: [-9, -4], max: [9, 4]}
  - {id: F2, z: 6.4, shift: 8, visible: true, min: [-9, -4], max: [9, 4]}
  - {id: F3, z: 9.6, shift: 12, visible: true, min: [-9, -4], max: [9, 4]}
  - {id: F4, z: 12.8, shift: 16, visible: true, min: [-9, -4], max: [9, 4]}
bounds: {min: [-11, -6, 0], max: [11, 6, 20]}
layers: {2: l2, 3p1: l3p1, 3p2: l3p2, 4: l4, 4p1: l4p1, 5: l5, 6: l6}
interlayer: []
)");
  EXPECT_EQ(PanelTestAccess::floors(panel), 5u);
  EXPECT_EQ(PanelTestAccess::layers(panel), 7u);

  PanelTestAccess::view(panel, "{layout: stacked, mesh_alpha: 0.4}");
  EXPECT_FALSE(PanelTestAccess::gapShown(panel));
  PanelTestAccess::view(panel, "{layout: exploded, mesh_alpha: 0.4, cutaway_m: 1.5}");
  EXPECT_TRUE(PanelTestAccess::gapShown(panel));
  EXPECT_EQ(panel.findChildren<QTabWidget*>().size(), 1);

  const auto path = qgetenv("PANEL_PNG");
  if (!path.isEmpty()) {
    panel.resize(panel.minimumSizeHint().width(), panel.sizeHint().height());
    panel.show();
    app.processEvents();
    EXPECT_TRUE(panel.grab().save(QString::fromUtf8(path)));
    panel.findChildren<QTabWidget*>()[0]->setCurrentIndex(1);
    app.processEvents();
    EXPECT_TRUE(panel.grab().save(QString::fromUtf8(path).replace(".png", "_layers.png")));
    std::printf("minimum size %d x %d\n", panel.minimumSizeHint().width(),
                panel.minimumSizeHint().height());
  }
}

}  // namespace hydra::visualizer_rviz
