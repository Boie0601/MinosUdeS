#include "minos_rviz_panel/minos_panel.hpp"
#include <QVBoxLayout>
#include <QGridLayout>
#include <QFont>
#include <rviz_common/display_context.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace minos_rviz_panel
{

// State published by robot_state_machine (std_msgs/String, 1 Hz + on every transition)
static const char * kStateTopic = "/robot_state";
// No message for this long -> state machine shown as offline (it publishes at 1 Hz)
static constexpr int kStaleTimeoutMs = 3000;
// Requested state not confirmed after this long -> shown as not confirmed (refused/ignored)
static constexpr int kRequestTimeoutMs = 3000;

// Topic the panel publishes state requests on (std_msgs/String, e.g. "Autonome")
static const char * kRequestTopic = "/minos/state_request";

// Selector buttons, in grid order (emergency stop has its own button)
static constexpr std::array<State, 5> kModes = {
  State::START, State::AUTONOME, State::MANUEL, State::SUIVEUR, State::STOP};

const std::map<State, MyPanel::StateStyle> & MyPanel::styles()
{
  static const std::map<State, StateStyle> s = {
    {State::UNKNOWN,       {"En attente…",      "#555555"}},
    {State::START,         {"Start",            "#1e88e5"}},  // blue
    {State::ARRET_URGENCE, {"ARRÊT D'URGENCE",  "#d32f2f"}},  // red
    {State::AUTONOME,      {"Autonome",         "#2e7d32"}},  // green
    {State::MANUEL,        {"Manuel",           "#ef6c00"}},  // orange
    {State::SUIVEUR,       {"Suiveur",          "#7b1fa2"}},  // purple
    {State::STOP,          {"Stop",             "#616161"}},  // grey
  };
  return s;
}

State MyPanel::stateFromString(const QString & s)
{
  static const std::map<QString, State> table = {
    {"Start", State::START},
    {"Arret_Urgence", State::ARRET_URGENCE},
    {"Autonome", State::AUTONOME},
    {"Manuel", State::MANUEL},
    {"Suiveur", State::SUIVEUR},
    {"Stop", State::STOP},
  };
  auto it = table.find(s.trimmed());
  return it != table.end() ? it->second : State::UNKNOWN;
}

QString MyPanel::stateToString(State s)
{
  switch (s) {
    case State::START: return "Start";
    case State::ARRET_URGENCE: return "Arret_Urgence";
    case State::AUTONOME: return "Autonome";
    case State::MANUEL: return "Manuel";
    case State::SUIVEUR: return "Suiveur";
    case State::STOP: return "Stop";
    default: return "";
  }
}

MyPanel::MyPanel(QWidget * parent) : Panel(parent)
{
  qRegisterMetaType<minos_rviz_panel::State>("minos_rviz_panel::State");

  auto layout = new QVBoxLayout(this);

  // --- Large confirmed-state badge ---
  auto title = new QLabel("État actuel");
  title->setAlignment(Qt::AlignCenter);
  layout->addWidget(title);

  state_badge_ = new QLabel;
  state_badge_->setAlignment(Qt::AlignCenter);
  state_badge_->setMinimumHeight(48);
  QFont badge_font = state_badge_->font();
  badge_font.setPointSize(badge_font.pointSize() + 6);
  badge_font.setBold(true);
  state_badge_->setFont(badge_font);
  layout->addWidget(state_badge_);

  // Transition status line (kept at a fixed height so the layout doesn't jump)
  transition_label_ = new QLabel;
  transition_label_->setAlignment(Qt::AlignCenter);
  transition_label_->setWordWrap(true);
  transition_label_->setMinimumHeight(24);
  layout->addWidget(transition_label_);

  // --- Mode selectors: show the current state AND request a new one ---
  auto selector_title = new QLabel("Changer d'état");
  selector_title->setAlignment(Qt::AlignCenter);
  layout->addWidget(selector_title);

  auto grid = new QGridLayout;
  grid->setSpacing(4);
  for (size_t i = 0; i < kModes.size(); ++i) {
    const State mode = kModes[i];
    auto btn = new QPushButton(styles().at(mode).label);
    btn->setMinimumHeight(34);
    btn->setCursor(Qt::PointingHandCursor);
    grid->addWidget(btn, static_cast<int>(i / 3), static_cast<int>(i % 3));
    connect(btn, &QPushButton::clicked, this, [this, mode]() {requestState(mode);});
    mode_buttons_[i] = btn;
  }
  layout->addLayout(grid);

  // --- Emergency stop: separate, large, always enabled ---
  estop_button_ = new QPushButton(styles().at(State::ARRET_URGENCE).label);
  estop_button_->setMinimumHeight(56);
  estop_button_->setCursor(Qt::PointingHandCursor);
  QFont estop_font = estop_button_->font();
  estop_font.setPointSize(estop_font.pointSize() + 4);
  estop_font.setBold(true);
  estop_button_->setFont(estop_font);
  connect(estop_button_, &QPushButton::clicked, this,
    [this]() {requestState(State::ARRET_URGENCE);});
  layout->addSpacing(6);
  layout->addWidget(estop_button_);

  layout->addStretch();

  timeout_timer_ = new QTimer(this);
  connect(timeout_timer_, &QTimer::timeout, this, &MyPanel::checkTimeouts);
  timeout_timer_->start(200);

  setState(State::UNKNOWN);
}

// ROS setup goes here, NOT in the constructor (the display context isn't ready yet)
void MyPanel::onInitialize()
{
  node_ptr_ = getDisplayContext()->getRosNodeAbstraction().lock();
  auto node = node_ptr_->get_raw_node();

  request_pub_ = node->create_publisher<std_msgs::msg::String>(kRequestTopic, 10);

  // Same QoS as the state machine's publisher (reliable, volatile, depth 10).
  // The callback may run outside the Qt GUI thread, so hand the update to it (queued).
  state_sub_ = node->create_subscription<std_msgs::msg::String>(
    kStateTopic, 10,
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      QMetaObject::invokeMethod(
        this, "setStateFromString", Qt::QueuedConnection,
        Q_ARG(QString, QString::fromStdString(msg->data)));
    });
}

void MyPanel::checkTimeouts()
{
  bool changed = false;

  const bool stale = current_state_ != State::UNKNOWN &&
    last_state_msg_.isValid() && last_state_msg_.elapsed() > kStaleTimeoutMs;
  if (stale != stale_) {
    stale_ = stale;
    changed = true;
  }

  if (requested_state_ != State::UNKNOWN && !request_failed_ &&
    request_elapsed_.elapsed() > kRequestTimeoutMs)
  {
    request_failed_ = true;
    changed = true;
  }

  if (changed) {
    refreshStyles();
  }
}

// User clicked a selector: send the request; the display changes only once the
// state machine confirms it (or immediately, while no state topic is connected).
void MyPanel::requestState(State state)
{
  if (request_pub_) {
    std_msgs::msg::String msg;
    msg.data = stateToString(state).toStdString();
    request_pub_->publish(msg);
  }

  if (!state_sub_) {
    setState(state);   // local echo so the UI can be tested without the state machine
    return;
  }

  request_failed_ = false;
  if (state == current_state_ && !stale_) {
    requested_state_ = State::UNKNOWN;   // already there, nothing pending
  } else {
    requested_state_ = state;
    request_elapsed_.restart();
  }
  refreshStyles();
}

void MyPanel::setStateFromString(const QString & s)
{
  last_state_msg_.restart();
  stale_ = false;
  setState(stateFromString(s));
}

void MyPanel::setState(State state)
{
  const bool changed = state != current_state_;
  current_state_ = state;

  if (requested_state_ == state) {
    requested_state_ = State::UNKNOWN;   // request fulfilled
    request_failed_ = false;
  } else if (changed && request_failed_) {
    requested_state_ = State::UNKNOWN;   // state moved on since; drop the old failure message
    request_failed_ = false;
  }
  refreshStyles();
}

void MyPanel::refreshStyles()
{
  // Badge: confirmed state, or last known state greyed out if the machine went silent
  const auto & cur = styles().at(current_state_);
  if (stale_) {
    state_badge_->setText(cur.label + "\n(hors ligne)");
    state_badge_->setStyleSheet(
      "QLabel { background-color: #444444; color: #bbbbbb; border-radius: 6px; padding: 8px;"
      " border: 2px dashed #888888; }");
  } else {
    state_badge_->setText(cur.label);
    state_badge_->setStyleSheet(QString(
        "QLabel { background-color: %1; color: white; border-radius: 6px; padding: 8px; }")
      .arg(cur.color));
  }

  // Transition status line
  if (requested_state_ != State::UNKNOWN && request_failed_) {
    transition_label_->setText(QString("✕ Changement vers « %1 » non confirmé par la machine à états")
      .arg(styles().at(requested_state_).label));
    transition_label_->setStyleSheet(
      "QLabel { color: #ff8a80; font-weight: bold; background-color: #4a1f1f;"
      " border-radius: 4px; padding: 3px; }");
  } else if (requested_state_ != State::UNKNOWN) {
    transition_label_->setText(QString("⟳ Changement d'état en cours : %1 → %2")
      .arg(styles().at(current_state_).label, styles().at(requested_state_).label));
    transition_label_->setStyleSheet(
      "QLabel { color: #ffd54f; font-weight: bold; background-color: #4a3f1a;"
      " border-radius: 4px; padding: 3px; }");
  } else {
    transition_label_->setText("");
    transition_label_->setStyleSheet("QLabel { background: transparent; }");
  }

  // Active: filled with the state colour. Pending request: coloured dashed outline.
  // Otherwise: neutral, with a hover hint of the state colour.
  for (size_t i = 0; i < kModes.size(); ++i) {
    const State mode = kModes[i];
    const QString color = styles().at(mode).color;
    QString css;
    if (mode == current_state_) {
      css = QString(
        "QPushButton { background-color: %1; color: white; font-weight: bold;"
        " border: 2px solid white; border-radius: 4px; }").arg(color);
    } else if (mode == requested_state_ && !request_failed_) {
      css = QString(
        "QPushButton { background-color: #3a3a3a; color: %1; font-weight: bold;"
        " border: 2px dashed %1; border-radius: 4px; }").arg(color);
    } else {
      css = QString(
        "QPushButton { background-color: #3a3a3a; color: #bbbbbb;"
        " border: 2px solid #3a3a3a; border-radius: 4px; }"
        "QPushButton:hover { border-color: %1; color: white; }").arg(color);
    }
    mode_buttons_[i]->setStyleSheet(css);
  }

  // Emergency stop is always red; brighter with a thick border when it's the active state
  const bool estop_active = current_state_ == State::ARRET_URGENCE;
  estop_button_->setStyleSheet(QString(
      "QPushButton { background-color: %1; color: white; border-radius: 6px;"
      " border: %2; }"
      "QPushButton:hover { background-color: #f44336; }"
      "QPushButton:pressed { background-color: #b71c1c; }")
    .arg(estop_active ? "#ff1744" : "#c62828")
    .arg(estop_active ? "4px solid yellow" : "2px solid #8e0000"));
}
}  // namespace minos_rviz_panel

PLUGINLIB_EXPORT_CLASS(minos_rviz_panel::MyPanel, rviz_common::Panel)
