#pragma once
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <minos_interfaces/msg/state_info.hpp>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QTimer>
#include <QElapsedTimer>
#include <array>
#include <map>

namespace minos_rviz_panel
{

enum class State
{
  UNKNOWN,
  START,
  ARRET_URGENCE,
  AUTONOME,
  MANUEL,
  SUIVEUR,
  STOP
};

class MyPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit MyPanel(QWidget * parent = nullptr);
  void onInitialize() override;

  static State stateFromString(const QString & s);
  static QString stateToString(State s);

public Q_SLOTS:
  void setState(minos_rviz_panel::State state);
  void setStateFromString(const QString & s);
  void setInfo(const QString & kind, const QString & text);

private Q_SLOTS:
  void requestState(minos_rviz_panel::State state);
  void checkTimeouts();

private:
  struct StateStyle
  {
    QString label;
    QString color;
  };
  static const std::map<State, StateStyle> & styles();
  void refreshStyles();

  std::shared_ptr<rviz_common::ros_integration::RosNodeAbstractionIface> node_ptr_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr request_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<minos_interfaces::msg::StateInfo>::SharedPtr info_sub_;

  State current_state_{State::UNKNOWN};
  State requested_state_{State::UNKNOWN};

  QElapsedTimer request_elapsed_;
  bool request_failed_{false};

  QElapsedTimer last_state_msg_;
  QTimer * timeout_timer_;
  bool stale_{false};

  QLabel * state_badge_;
  QLabel * transition_label_;
  QLabel * reason_label_;
  std::array<QPushButton *, 5> mode_buttons_;
  QPushButton * estop_button_;

  QString emergency_reason_;
  QString refusal_text_;
  QElapsedTimer refusal_elapsed_;
};

}  // namespace minos_rviz_panel

Q_DECLARE_METATYPE(minos_rviz_panel::State)