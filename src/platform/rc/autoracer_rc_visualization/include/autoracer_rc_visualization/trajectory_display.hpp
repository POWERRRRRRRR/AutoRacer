#ifndef AUTORACER_RC_VISUALIZATION__TRAJECTORY_DISPLAY_HPP_
#define AUTORACER_RC_VISUALIZATION__TRAJECTORY_DISPLAY_HPP_

#include <memory>
#include <string>
#include <vector>

#include "autoware_planning_msgs/msg/trajectory.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "rviz_common/message_filter_display.hpp"

namespace rviz_common
{
namespace properties
{
class ColorProperty;
class FloatProperty;
}  // namespace properties
}  // namespace rviz_common

namespace rviz_rendering
{
class BillboardLine;
}  // namespace rviz_rendering

namespace autoracer_rc_visualization
{

bool extract_trajectory_positions(
  const autoware_planning_msgs::msg::Trajectory & message,
  std::vector<geometry_msgs::msg::Point> & positions,
  std::string & error);

class TrajectoryDisplay : public
  rviz_common::MessageFilterDisplay<autoware_planning_msgs::msg::Trajectory>
{
  Q_OBJECT

public:
  TrajectoryDisplay();
  ~TrajectoryDisplay() override;

  void reset() override;

protected:
  void onInitialize() override;
  void processMessage(
    autoware_planning_msgs::msg::Trajectory::ConstSharedPtr message) override;

private Q_SLOTS:
  void updateStyle();

private:
  std::unique_ptr<rviz_rendering::BillboardLine> line_;
  rviz_common::properties::ColorProperty * color_property_{nullptr};
  rviz_common::properties::FloatProperty * alpha_property_{nullptr};
  rviz_common::properties::FloatProperty * line_width_property_{nullptr};
};

}  // namespace autoracer_rc_visualization

#endif  // AUTORACER_RC_VISUALIZATION__TRAJECTORY_DISPLAY_HPP_
