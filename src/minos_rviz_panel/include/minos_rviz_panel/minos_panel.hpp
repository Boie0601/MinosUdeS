#pragma once
#include <rviz_common/panel.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QTimer>
#include <QElapsedTimer>
#include <array>
#include <map>

namespace minos_rviz_panel
{

// Mirrors the state machine node's states (string values must match exactly)
enum class State
{
  UNKNOWN,        // no state received yet
  START,          // "Start"
  ARRET_URGENCE,  // "Arret_Urgence"
  AUTONOME,       // "Autonome"
  MANUEL,         // "Manuel"
  SUIVEUR,        // "Suiveur"
  STOP            // "Stop"
};

class MyPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit MyPanel(QWidget * parent = nullptr);
  void onInitialize() override;

  static State stateFromString(const QString & s);   // "Autonome" -> State::AUTONOME
  static QString stateToString(State s);             // State::AUTONOME -> "Autonome"

public Q_SLOTS:
  // Confirmed state reported by the state machine (updates the display).
  // Safe to call from a ROS callback through QMetaObject::invokeMethod (queued).
  void setState(minos_rviz_panel::State state);
  void setStateFromString(const QString & s);

private Q_SLOTS:
  void requestState(minos_rviz_panel::State state);   // user clicked a selector
  void checkTimeouts();                                // offline detection + request timeout

private:
  struct StateStyle
  {
    QString label;   // text shown in the panel
    QString color;   // colour when active
  };
  static const std::map<State, StateStyle> & styles();
  void refreshStyles();

  std::shared_ptr<rviz_common::ros_integration::RosNodeAbstractionIface> node_ptr_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr request_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;   // null until connected

  State current_state_{State::UNKNOWN};    // confirmed by the state machine
  State requested_state_{State::UNKNOWN};  // last click, waiting for confirmation

  QElapsedTimer request_elapsed_;          // time since the user's last request
  bool request_failed_{false};             // request not confirmed in time

  QElapsedTimer last_state_msg_;           // time since last /robot_state message
  QTimer * timeout_timer_;
  bool stale_{false};

  QLabel * state_badge_;                       // large current-state display
  QLabel * transition_label_;                  // "changement d'état en cours" / refused
  std::array<QPushButton *, 5> mode_buttons_;  // Start, Autonome, Manuel, Suiveur, Stop
  QPushButton * estop_button_;                 // Arret_Urgence
};
}  // namespace minos_rviz_panel

Q_DECLARE_METATYPE(minos_rviz_panel::State)
