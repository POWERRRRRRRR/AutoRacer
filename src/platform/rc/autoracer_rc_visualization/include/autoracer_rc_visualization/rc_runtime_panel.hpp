#ifndef AUTORACER_RC_VISUALIZATION__RC_RUNTIME_PANEL_HPP_
#define AUTORACER_RC_VISUALIZATION__RC_RUNTIME_PANEL_HPP_

#include <memory>

#include "autoracer_rc_visualization/runtime_monitor.hpp"
#include "rviz_common/panel.hpp"

class QLabel;
class QTimer;
class QWidget;

namespace autoracer_rc_visualization
{

class RcRuntimePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RcRuntimePanel(QWidget * parent = nullptr);
  ~RcRuntimePanel() override;

  void onInitialize() override;

private:
  void refresh();

  std::shared_ptr<RuntimeMonitor> monitor_;
  QTimer * refresh_timer_{nullptr};
  QLabel * localization_value_{nullptr};
  QLabel * pose_value_{nullptr};
  QLabel * speed_value_{nullptr};
  QLabel * steering_value_{nullptr};
  QLabel * route_value_{nullptr};
  QLabel * runtime_value_{nullptr};
  QLabel * vehicle_value_{nullptr};
  QLabel * gnss_value_{nullptr};
  QLabel * gnss_detail_value_{nullptr};
};

}  // namespace autoracer_rc_visualization

#endif  // AUTORACER_RC_VISUALIZATION__RC_RUNTIME_PANEL_HPP_
