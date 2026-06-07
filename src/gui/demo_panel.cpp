#include "ur_description/demo_panel.hpp"
#include <rviz_common/display_context.hpp>
#include <QTimer>
#include <QMessageBox>
#include <QHBoxLayout>

namespace ur_description_gui
{

DemoPanel::DemoPanel(QWidget* parent)
  : rviz_common::Panel(parent)
{
  // Outer vertical layout — pins the button row to the top
  QVBoxLayout* main_layout = new QVBoxLayout;
  main_layout->setContentsMargins(4, 4, 4, 4);

  // Horizontal row of buttons
  QHBoxLayout* btn_row = new QHBoxLayout;
  btn_row->setSpacing(4);

  btn_play_ = new QPushButton("Play");
  btn_play_->setFixedHeight(24);
  btn_row->addWidget(btn_play_);

  btn_stop_ = new QPushButton("Stop");
  btn_stop_->setFixedHeight(24);
  btn_row->addWidget(btn_stop_);

  btn_restart_ = new QPushButton("Restart");
  btn_restart_->setFixedHeight(24);
  btn_row->addWidget(btn_restart_);

  main_layout->addLayout(btn_row);
  main_layout->addStretch();   // push buttons to the top
  setLayout(main_layout);

  connect(btn_play_, SIGNAL(clicked()), this, SLOT(onPlayClicked()));
  connect(btn_stop_, SIGNAL(clicked()), this, SLOT(onStopClicked()));
  connect(btn_restart_, SIGNAL(clicked()), this, SLOT(onRestartClicked()));
}

DemoPanel::~DemoPanel()
{
}

void DemoPanel::onInitialize()
{
  auto node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (node_abstraction) {
    node_ = node_abstraction->get_raw_node();
    
    client_play_ = node_->create_client<std_srvs::srv::Trigger>("/demo/play");
    client_stop_ = node_->create_client<std_srvs::srv::Trigger>("/demo/stop");
    client_restart_ = node_->create_client<std_srvs::srv::Trigger>("/demo/restart");
  }
}

void DemoPanel::onPlayClicked()
{
  callTriggerService("/demo/play");
}

void DemoPanel::onStopClicked()
{
  callTriggerService("/demo/stop");
}

void DemoPanel::onRestartClicked()
{
  callTriggerService("/demo/restart");
}

void DemoPanel::callTriggerService(const std::string& service_name)
{
  if (!node_) return;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client;
  if (service_name == "/demo/play") client = client_play_;
  else if (service_name == "/demo/stop") client = client_stop_;
  else if (service_name == "/demo/restart") client = client_restart_;
  else return;

  if (!client->wait_for_service(std::chrono::seconds(1))) {
    QMessageBox::warning(this, "Service Call Failed", ("Service " + service_name + " is not available.").c_str());
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  client->async_send_request(request, [this, service_name](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
    try {
      auto response = future.get();
      if (!response->success) {
        RCLCPP_WARN(node_->get_logger(), "Service %s failed: %s", service_name.c_str(), response->message.c_str());
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node_->get_logger(), "Service call %s exception: %s", service_name.c_str(), e.what());
    }
  });
}

} // namespace ur_description_gui

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(ur_description_gui::DemoPanel, rviz_common::Panel)
