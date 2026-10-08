#include "minos_rviz_panel/minos_panel.hpp"
#include <QVBoxLayout>
#include <rviz_common/display_context.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace minos_rviz_panel
{
MyPanel::MyPanel(QWidget * parent) : Panel(parent)
{
  auto layout = new QVBoxLayout(this);
  label_ = new QLabel("Waiting for status...");
  button_ = new QPushButton("Start");
  layout->addWidget(label_);
  layout->addWidget(button_);
  connect(button_, &QPushButton::clicked, this, &MyPanel::onButtonClicked);
}

// ROS setup goes here, NOT in the constructor (the display context isn't ready yet)
void MyPanel::onInitialize()
{
  node_ptr_ = getDisplayContext()->getRosNodeAbstraction().lock();
  auto node = node_ptr_->get_raw_node();

  pub_ = node->create_publisher<std_msgs::msg::String>("/my_panel/cmd", 10);
  sub_ = node->create_subscription<std_msgs::msg::String>(
    "/my_panel/status", 10,
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      label_->setText(QString::fromStdString(msg->data));
    });
}

void MyPanel::onButtonClicked()
{
  std_msgs::msg::String msg;
  msg.data = "start";
  pub_->publish(msg);
}

// Persist settings in the .rviz config file
void MyPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("ButtonText", button_->text());
}

void MyPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString text;
  if (config.mapGetString("ButtonText", &text)) {
    button_->setText(text);
  }
}
}  // namespace minos_rviz_panel

PLUGINLIB_EXPORT_CLASS(minos_rviz_panel::MyPanel, rviz_common::Panel)
