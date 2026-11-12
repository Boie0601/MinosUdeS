#pragma once
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <minos_interfaces/msg/state_info.hpp>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QTimer>
#include <QElapsedTimer>
#include <QDoubleSpinBox>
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

protected:
  bool eventFilter(QObject * watched, QEvent * event) override;

public Q_SLOTS:
  void setState(minos_rviz_panel::State state);
  void setStateFromString(const QString & s);
  void setInfo(const QString & kind, const QString & text);
  void setSpeedLimit(double limit);
  void setSpeedLimitRefused(double limit, const QString & reason);

private Q_SLOTS:
  void requestState(minos_rviz_panel::State state);
  void checkTimeouts();
  void requestSpeedLimit();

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
  rclcpp::Subscription<minos_interfaces::msg::StateInfo>::SharedPtr speed_info_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr speed_request_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_limit_sub_;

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
  QDoubleSpinBox * speed_limit_input_;
  QPushButton * speed_limit_button_;
  QLabel * speed_limit_status_;
  QElapsedTimer last_speed_limit_msg_;
  QElapsedTimer speed_request_elapsed_;
  double requested_speed_limit_{0.0};
  bool speed_request_pending_{false};
  bool speed_request_failed_{false};
  QString speed_request_failure_reason_;

  QString emergency_reason_;
  QString refusal_text_;
  QElapsedTimer refusal_elapsed_;
};

}  // namespace minos_rviz_panel

Q_DECLARE_METATYPE(minos_rviz_panel::State)