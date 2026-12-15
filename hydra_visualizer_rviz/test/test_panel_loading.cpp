/* -----------------------------------------------------------------------------
 * Load the panel through pluginlib, as RViz does, and build its widgets offscreen.
 * Needs the package installed (the plugin description is found via the ament index).
 * -------------------------------------------------------------------------- */
#include <gtest/gtest.h>

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QButtonGroup>
#include <QSlider>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/panel.hpp>

TEST(PanelLoading, createsThroughPluginlib) {
  qputenv("QT_QPA_PLATFORM", "offscreen");
  int argc = 1;
  char name[] = "test_panel_loading";
  char* argv[] = {name, nullptr};
  QApplication app(argc, argv);

  pluginlib::ClassLoader<rviz_common::Panel> loader("rviz_common", "rviz_common::Panel");
  const auto classes = loader.getDeclaredClasses();
  ASSERT_NE(std::find(classes.begin(), classes.end(), "hydra_visualizer_rviz/DsgViewPanel"),
            classes.end());

  std::shared_ptr<rviz_common::Panel> panel;
  ASSERT_NO_THROW(panel = loader.createSharedInstance("hydra_visualizer_rviz/DsgViewPanel"));
  ASSERT_TRUE(panel);
  ASSERT_EQ(panel->findChildren<QButtonGroup*>().size(), 1);
  EXPECT_EQ(panel->findChildren<QButtonGroup*>()[0]->buttons().size(), 3);  // the layouts
  EXPECT_EQ(panel->findChildren<QSlider*>().size(), 2);       // opacity, node size
  // 4 shipped presets in the combo, 5 mesh colours
  int presets = -1, colours = -1;
  for (auto combo : panel->findChildren<QComboBox*>()) {
    (combo->count() == 5 ? colours : presets) = combo->count();
  }
  EXPECT_EQ(colours, 5);
  panel.reset();
}
