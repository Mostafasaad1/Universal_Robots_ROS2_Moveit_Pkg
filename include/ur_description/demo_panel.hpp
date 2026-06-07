#ifndef UR_DESCRIPTION_DEMO_PANEL_HPP
#define UR_DESCRIPTION_DEMO_PANEL_HPP

#ifndef Q_MOC_RUN
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rviz_common/panel.hpp>
#endif

#include <QPushButton>
#include <QVBoxLayout>
#include <QHBoxLayout>

namespace ur_description_gui
{

class DemoPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit DemoPanel(QWidget* parent = nullptr);
  ~DemoPanel() override;

  void onInitialize() override;

protected Q_SLOTS:
  void onPlayClicked();
  void onStopClicked();
  void onRestartClicked();

private:
  void callTriggerService(const std::string& service_name);

  // UI Elements
  QPushButton* btn_play_;
  QPushButton* btn_stop_;
  QPushButton* btn_restart_;

  // ROS 2 Node and Clients
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_play_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_stop_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_restart_;
};

} // namespace ur_description_gui

#endif // UR_DESCRIPTION_DEMO_PANEL_HPP
