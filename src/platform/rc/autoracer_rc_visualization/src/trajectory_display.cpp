#include "autoracer_rc_visualization/trajectory_display.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

#include <OgreQuaternion.h>
#include <OgreVector3.h>
#include <QColor>
#include <QString>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/properties/color_property.hpp"
#include "rviz_common/properties/float_property.hpp"
#include "rviz_common/properties/status_property.hpp"
#include "rviz_rendering/objects/billboard_line.hpp"

namespace autoracer_rc_visualization
{

bool extract_trajectory_positions(
  const autoware_planning_msgs::msg::Trajectory & message,
  std::vector<geometry_msgs::msg::Point> & positions,
  std::string & error)
{
  positions.clear();
  error.clear();
  if (message.header.frame_id.empty()) {
    error = "trajectory frame_id is empty";
    return false;
  }
  if (message.points.size() < 2U) {
    error = "trajectory has fewer than two points";
    return false;
  }
  if (message.points.size() > std::numeric_limits<std::uint32_t>::max()) {
    error = "trajectory is too large to render";
    return false;
  }

  positions.reserve(message.points.size());
  for (const auto & point : message.points) {
    const auto & position = point.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
      !std::isfinite(position.z))
    {
      positions.clear();
      error = "trajectory contains a non-finite position";
      return false;
    }
    positions.push_back(position);
  }
  return true;
}

TrajectoryDisplay::TrajectoryDisplay()
{
  color_property_ = new rviz_common::properties::ColorProperty(
    "Color", QColor(255, 210, 40), "Trajectory line color.",
    this, SLOT(updateStyle()), this);
  alpha_property_ = new rviz_common::properties::FloatProperty(
    "Alpha", 1.0F, "Trajectory line opacity.",
    this, SLOT(updateStyle()), this);
  alpha_property_->setMin(0.0F);
  alpha_property_->setMax(1.0F);
  line_width_property_ = new rviz_common::properties::FloatProperty(
    "Line Width", 0.08F, "Trajectory line width in meters.",
    this, SLOT(updateStyle()), this);
  line_width_property_->setMin(0.01F);
  line_width_property_->setMax(1.0F);
}

TrajectoryDisplay::~TrajectoryDisplay() = default;

void TrajectoryDisplay::onInitialize()
{
  MFDClass::onInitialize();
  line_ = std::make_unique<rviz_rendering::BillboardLine>(
    context_->getSceneManager(), scene_node_);
  line_->setNumLines(1U);
  updateStyle();
}

void TrajectoryDisplay::reset()
{
  MFDClass::reset();
  if (line_) {
    line_->clear();
  }
}

void TrajectoryDisplay::processMessage(
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr message)
{
  if (!message || !line_) {
    return;
  }

  std::vector<geometry_msgs::msg::Point> positions;
  std::string error;
  if (!extract_trajectory_positions(*message, positions, error)) {
    line_->clear();
    setStatus(
      rviz_common::properties::StatusProperty::Error,
      "Trajectory", QString::fromStdString(error));
    context_->queueRender();
    return;
  }

  Ogre::Vector3 frame_position;
  Ogre::Quaternion frame_orientation;
  if (!context_->getFrameManager()->getTransform(
      message->header, frame_position, frame_orientation))
  {
    line_->clear();
    setStatus(
      rviz_common::properties::StatusProperty::Error,
      "Transform", "Could not transform trajectory into the fixed frame.");
    context_->queueRender();
    return;
  }

  deleteStatus(QStringLiteral("Transform"));
  line_->clear();
  line_->setNumLines(1U);
  line_->setMaxPointsPerLine(static_cast<std::uint32_t>(positions.size()));
  line_->setPosition(frame_position);
  line_->setOrientation(frame_orientation);
  updateStyle();
  for (const auto & position : positions) {
    line_->addPoint(Ogre::Vector3(
      static_cast<Ogre::Real>(position.x),
      static_cast<Ogre::Real>(position.y),
      static_cast<Ogre::Real>(position.z)));
  }

  setStatus(
    rviz_common::properties::StatusProperty::Ok,
    "Trajectory", QStringLiteral("%1 valid points").arg(positions.size()));
  context_->queueRender();
}

void TrajectoryDisplay::updateStyle()
{
  if (!line_) {
    return;
  }
  const QColor color = color_property_->getColor();
  line_->setColor(
    static_cast<float>(color.redF()),
    static_cast<float>(color.greenF()),
    static_cast<float>(color.blueF()),
    alpha_property_->getFloat());
  line_->setLineWidth(line_width_property_->getFloat());
  if (context_ != nullptr) {
    context_->queueRender();
  }
}

}  // namespace autoracer_rc_visualization

PLUGINLIB_EXPORT_CLASS(autoracer_rc_visualization::TrajectoryDisplay, rviz_common::Display)
