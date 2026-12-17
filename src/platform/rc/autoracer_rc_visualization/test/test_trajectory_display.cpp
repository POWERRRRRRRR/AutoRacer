#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <QApplication>
#include <QLabel>

#include "autoracer_rc_visualization/trajectory_display.hpp"
#include "pluginlib/class_loader.hpp"
#include "rviz_common/display.hpp"
#include "rviz_common/panel.hpp"

namespace autoracer_rc_visualization
{
namespace
{

autoware_planning_msgs::msg::Trajectory valid_trajectory()
{
  autoware_planning_msgs::msg::Trajectory message;
  message.header.frame_id = "map";
  message.points.resize(3U);
  message.points[0].pose.position.x = 0.0;
  message.points[1].pose.position.x = 1.0;
  message.points[2].pose.position.x = 2.0;
  return message;
}

TEST(TrajectoryDisplayContract, AcceptsOnlyCompleteFiniteTrajectory)
{
  std::vector<geometry_msgs::msg::Point> positions;
  std::string error;

  auto message = valid_trajectory();
  EXPECT_TRUE(extract_trajectory_positions(message, positions, error));
  ASSERT_EQ(positions.size(), 3U);
  EXPECT_DOUBLE_EQ(positions.back().x, 2.0);
  EXPECT_TRUE(error.empty());

  message.header.frame_id.clear();
  EXPECT_FALSE(extract_trajectory_positions(message, positions, error));
  EXPECT_TRUE(positions.empty());

  message = valid_trajectory();
  message.points.resize(1U);
  EXPECT_FALSE(extract_trajectory_positions(message, positions, error));

  message = valid_trajectory();
  message.points[1].pose.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(extract_trajectory_positions(message, positions, error));
  EXPECT_TRUE(positions.empty());
}

TEST(TrajectoryDisplayContract, PluginIsDiscoverableAsAnRvizDisplay)
{
  pluginlib::ClassLoader<rviz_common::Display> loader(
    "rviz_common", "rviz_common::Display");
  EXPECT_TRUE(loader.isClassAvailable("autoracer_rc_visualization/Trajectory"));
  const auto display =
    loader.createSharedInstance("autoracer_rc_visualization/Trajectory");
  EXPECT_NE(display, nullptr);
}

TEST(TrajectoryDisplayContract, RuntimePanelIsDiscoverableAndConstructible)
{
  int argc = 1;
  char application_name[] = "autoracer_rc_visualization_test";
  char * argv[] = {application_name, nullptr};
  QApplication application(argc, argv);

  pluginlib::ClassLoader<rviz_common::Panel> loader(
    "rviz_common", "rviz_common::Panel");
  EXPECT_TRUE(loader.isClassAvailable("autoracer_rc_visualization/RuntimePanel"));
  const auto panel =
    loader.createSharedInstance("autoracer_rc_visualization/RuntimePanel");
  ASSERT_NE(panel, nullptr);
  QString visible;
  for (const auto * label : panel->findChildren<QLabel *>()) {
    visible += label->text();
  }
  EXPECT_TRUE(visible.contains(QStringLiteral("2D Pose Estimate")));
  EXPECT_TRUE(visible.contains(QStringLiteral("车头方向")));
  EXPECT_TRUE(visible.contains(QStringLiteral("回到终端")));
  EXPECT_TRUE(visible.contains(QStringLiteral("Runtime")));
  EXPECT_TRUE(visible.contains(QStringLiteral("GNSS / RTK")));
  EXPECT_TRUE(visible.contains(QStringLiteral("G90 细节")));
  EXPECT_FALSE(visible.contains(QStringLiteral("topic")));
}

}  // namespace
}  // namespace autoracer_rc_visualization
