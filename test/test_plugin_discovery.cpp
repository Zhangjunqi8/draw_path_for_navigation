#include <gtest/gtest.h>

#include <cstdlib>
#include <memory>

#include <QApplication>

#ifdef DRAW_PATH_WITH_NAV2
  #include "nav2_core/global_planner.hpp"
#endif
#include "pluginlib/class_loader.hpp"
#include "rviz_common/panel.hpp"
#include "rviz_common/tool.hpp"

TEST(PluginDiscovery, LoadsRvizTool)
{
  pluginlib::ClassLoader<rviz_common::Tool> loader(
    "rviz_common", "rviz_common::Tool");
  EXPECT_NO_THROW({
    const auto instance = loader.createSharedInstance(
      "draw_path/HandDrawnPathTool");
    EXPECT_NE(instance, nullptr);
  });
}

TEST(PluginDiscovery, LoadsRvizPanel)
{
  // Creating a Panel constructs QWidget objects, which requires a QApplication.
  // The offscreen platform lets this discovery test run without an X server.
#ifdef _WIN32
  _putenv_s("QT_QPA_PLATFORM", "offscreen");
#else
  setenv("QT_QPA_PLATFORM", "offscreen", 0);
#endif
  int argc = 1;
  char program[] = "test_plugin_discovery";
  char * argv[] = {program, nullptr};
  QApplication application(argc, argv);

  pluginlib::ClassLoader<rviz_common::Panel> loader(
    "rviz_common", "rviz_common::Panel");
  EXPECT_NO_THROW({
    const auto instance = loader.createSharedInstance(
      "draw_path/PathEditorPanel");
    EXPECT_NE(instance, nullptr);
  });
}

#ifdef DRAW_PATH_WITH_NAV2
TEST(PluginDiscovery, LoadsNav2Planner)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");
  EXPECT_NO_THROW({
    const auto instance = loader.createSharedInstance(
      "draw_path/GuidedGlobalPlanner");
    EXPECT_NE(instance, nullptr);
  });
}
#endif
