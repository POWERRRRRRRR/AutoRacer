#include "autoracer_rc_visualization/rc_runtime_panel.hpp"

#include <cmath>
#include <functional>
#include <string>

#include <QFont>
#include <QFormLayout>
#include <QLabel>
#include <QString>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace autoracer_rc_visualization
{
namespace
{

constexpr double kRadiansToDegrees = 57.2957795130823208768;

QString unavailable_text(const DataState state, const double age_sec)
{
  switch (state) {
    case DataState::Missing:
      return QStringLiteral("无数据");
    case DataState::Stale:
      return QStringLiteral("过期 (%1 s)").arg(age_sec, 0, 'f', 1);
    case DataState::Invalid:
      return QStringLiteral("无效数据");
    case DataState::Fresh:
      break;
  }
  return QString();
}

QString scalar_text(
  const Reading<double> & reading,
  const double scale,
  const QString & unit,
  const int decimals)
{
  if (reading.state != DataState::Fresh) {
    return unavailable_text(reading.state, reading.age_sec);
  }
  return QStringLiteral("%1 %2").arg(reading.value * scale, 0, 'f', decimals).arg(unit);
}

template<typename Integer>
QString enum_text(
  const Reading<Integer> & reading,
  const std::function<std::string(Integer)> & formatter)
{
  if (reading.state != DataState::Fresh) {
    return unavailable_text(reading.state, reading.age_sec);
  }
  return QString::fromStdString(formatter(reading.value));
}

QLabel * make_value_label(QWidget * parent)
{
  auto * label = new QLabel(parent);
  label->setTextFormat(Qt::PlainText);
  label->setWordWrap(true);
  label->setTextInteractionFlags(Qt::TextSelectableByMouse);
  label->setText(QStringLiteral("无数据"));
  return label;
}

}  // namespace

RcRuntimePanel::RcRuntimePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setMinimumWidth(330);

  auto * title = new QLabel(QStringLiteral("AutoRacer RC · 手动初始定位"), this);
  QFont title_font = title->font();
  title_font.setBold(true);
  title_font.setPointSize(title_font.pointSize() + 1);
  title->setFont(title_font);
  auto * instructions = new QLabel(
    QStringLiteral(
      "发车前保持手动模式和静止，等待地图和路线出现。\n"
      "1. 选上方的 2D Pose Estimate。\n"
      "2. 从车辆位置向车头方向拖动鼠标，松开。\n"
      "3. 回到终端查看准备结果。"), this);
  instructions->setWordWrap(true);
  instructions->setTextFormat(Qt::PlainText);

  localization_value_ = make_value_label(this);
  pose_value_ = make_value_label(this);
  speed_value_ = make_value_label(this);
  steering_value_ = make_value_label(this);
  route_value_ = make_value_label(this);
  runtime_value_ = make_value_label(this);
  vehicle_value_ = make_value_label(this);
  gnss_value_ = make_value_label(this);
  gnss_detail_value_ = make_value_label(this);

  auto * form = new QFormLayout();
  form->setRowWrapPolicy(QFormLayout::WrapLongRows);
  form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  form->addRow(QStringLiteral("定位"), localization_value_);
  form->addRow(QStringLiteral("位置"), pose_value_);
  form->addRow(QStringLiteral("速度"), speed_value_);
  form->addRow(QStringLiteral("轮胎转角"), steering_value_);
  form->addRow(QStringLiteral("路线"), route_value_);
  form->addRow(QStringLiteral("Runtime"), runtime_value_);
  form->addRow(QStringLiteral("模式 / 档位"), vehicle_value_);
  form->addRow(QStringLiteral("GNSS / RTK"), gnss_value_);
  form->addRow(QStringLiteral("G90 细节"), gnss_detail_value_);

  auto * note = new QLabel(
    QStringLiteral("状态仅供查看。能否启动请以终端提示为准。"), this);
  note->setWordWrap(true);
  note->setStyleSheet(QStringLiteral("color: #8a8a8a;"));

  auto * layout = new QVBoxLayout(this);
  layout->addWidget(title);
  layout->addWidget(instructions);
  layout->addSpacing(4);
  layout->addLayout(form);
  layout->addStretch(1);
  layout->addWidget(note);
  setLayout(layout);

  refresh_timer_ = new QTimer(this);
  refresh_timer_->setInterval(200);
  connect(refresh_timer_, &QTimer::timeout, this, &RcRuntimePanel::refresh);
}

RcRuntimePanel::~RcRuntimePanel()
{
  if (refresh_timer_ != nullptr) {
    refresh_timer_->stop();
  }
  monitor_.reset();
}

void RcRuntimePanel::onInitialize()
{
  const auto node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!node_abstraction) {
    runtime_value_->setText(QStringLiteral("RViz ROS 节点不可用"));
    return;
  }

  monitor_ = RuntimeMonitor::create(node_abstraction->get_raw_node());
  refresh();
  refresh_timer_->start();
}

void RcRuntimePanel::refresh()
{
  if (!monitor_) {
    return;
  }

  const RuntimeSnapshot snapshot = monitor_->snapshot();
  localization_value_->setText(enum_text<std::uint16_t>(
    snapshot.localization_state, localization_state_name));

  if (snapshot.pose.state == DataState::Fresh) {
    pose_value_->setText(
      QStringLiteral("x %1 m · y %2 m · yaw %3°")
      .arg(snapshot.pose.value.x_m, 0, 'f', 2)
      .arg(snapshot.pose.value.y_m, 0, 'f', 2)
      .arg(snapshot.pose.value.yaw_deg, 0, 'f', 1));
  } else {
    pose_value_->setText(unavailable_text(snapshot.pose.state, snapshot.pose.age_sec));
  }

  speed_value_->setText(
    QStringLiteral("Hall 实测 %1\n最终目标 %2")
    .arg(scalar_text(snapshot.actual_speed_mps, 1.0, QStringLiteral("m/s"), 2))
    .arg(scalar_text(snapshot.target_speed_mps, 1.0, QStringLiteral("m/s"), 2)));
  steering_value_->setText(
    QStringLiteral("固件估计 %1\n最终目标 %2")
    .arg(scalar_text(
      snapshot.actual_steering_rad, kRadiansToDegrees, QStringLiteral("°"), 1))
    .arg(scalar_text(
      snapshot.target_steering_rad, kRadiansToDegrees, QStringLiteral("°"), 1)));

  route_value_->setText(enum_text<std::uint8_t>(snapshot.route_state, route_state_name));

  if (snapshot.runtime.state == DataState::Fresh) {
    const auto & runtime = snapshot.runtime.value;
    runtime_value_->setText(
      QStringLiteral("%1 · READY %2\n%3")
      .arg(QString::fromStdString(runtime.state))
      .arg(runtime.ready ? QStringLiteral("是") : QStringLiteral("否"))
      .arg(QString::fromStdString(runtime.reason)));
  } else {
    runtime_value_->setText(
      unavailable_text(snapshot.runtime.state, snapshot.runtime.age_sec));
  }

  const QString mode = enum_text<std::uint8_t>(snapshot.control_mode, control_mode_name);
  const QString gear = enum_text<std::uint8_t>(snapshot.gear, gear_name);
  vehicle_value_->setText(QStringLiteral("%1 · %2").arg(mode).arg(gear));

  if (snapshot.gnss.state == DataState::Fresh) {
    const auto & gnss = snapshot.gnss.value;
    gnss_value_->setText(
      QStringLiteral("%1 · Core 可用 %2\n%3")
      .arg(QString::fromStdString(gnss.receiver_rtk_state))
      .arg(QString::fromStdString(gnss.core_gnss_usable))
      .arg(QString::fromStdString(gnss.message)));
    gnss_detail_value_->setText(
      QStringLiteral("GGA %1 (%2 s) · THS %3 (%4 s) · GST %5 s")
      .arg(QString::fromStdString(gnss.gga_quality))
      .arg(QString::fromStdString(gnss.last_gga_age_sec))
      .arg(QString::fromStdString(gnss.heading_mode))
      .arg(QString::fromStdString(gnss.heading_age_sec))
      .arg(QString::fromStdString(gnss.gst_age_sec)));
  } else {
    const QString unavailable = unavailable_text(snapshot.gnss.state, snapshot.gnss.age_sec);
    gnss_value_->setText(unavailable);
    gnss_detail_value_->setText(unavailable);
  }
}

}  // namespace autoracer_rc_visualization

PLUGINLIB_EXPORT_CLASS(autoracer_rc_visualization::RcRuntimePanel, rviz_common::Panel)
