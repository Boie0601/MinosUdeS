#include "minos_rviz_panel/minos_panel.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QFont>
#include <QLineEdit>
#include <QKeyEvent>
#include <rviz_common/display_context.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/qos.hpp>
#include <cmath>

namespace minos_rviz_panel
{

static const char * kStateTopic = "/robot_state";
static constexpr int kStaleTimeoutMs = 3000;
static constexpr int kRequestTimeoutMs = 3000;

static const char * kRequestTopic = "/minos/state_request";
static const char * kInfoTopic = "/minos/state_info";
static constexpr int kRefusalDisplayMs = 8000;
static const char * kSpeedLimitRequestTopic = "/minos/linear_speed_limit/request";
static const char * kSpeedLimitTopic = "/minos/linear_speed_limit";
static constexpr double kMinLinearSpeedLimit = 0.05;
static constexpr double kMaxLinearSpeedLimit = 0.5;

static constexpr std::array<State, 4> kModes = {
  State::START, State::AUTONOME, State::MANUEL, State::STOP};

const std::map<State, MyPanel::StateStyle> & MyPanel::styles()
{
  static const std::map<State, StateStyle> s = {
    {State::UNKNOWN,       {"En attente…",      "#555555"}},
    {State::START,         {"Start",            "#1e88e5"}},
    {State::ARRET_URGENCE, {"ARRÊT D'URGENCE",  "#d32f2f"}},
    {State::AUTONOME,      {"Autonome",         "#2e7d32"}},
    {State::MANUEL,        {"Manuel",           "#7b1fa2"}},
    {State::STOP,          {"Stop",             "#ff6f00"}},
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
    case State::STOP: return "Stop";
    default: return "";
  }
}

MyPanel::MyPanel(QWidget * parent) : Panel(parent)
{
  qRegisterMetaType<minos_rviz_panel::State>("minos_rviz_panel::State");

  auto layout = new QVBoxLayout(this);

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

  transition_label_ = new QLabel;
  transition_label_->setAlignment(Qt::AlignCenter);
  transition_label_->setWordWrap(true);
  transition_label_->setMinimumHeight(60);
  layout->addWidget(transition_label_);

  reason_label_ = new QLabel;
  reason_label_->setAlignment(Qt::AlignCenter);
  reason_label_->setWordWrap(true);
  reason_label_->setMinimumHeight(120);
  layout->addWidget(reason_label_);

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

  auto speed_title = new QLabel("Limite de vitesse linéaire");
  speed_title->setAlignment(Qt::AlignCenter);
  layout->addWidget(speed_title);
  auto speed_layout = new QHBoxLayout;
  speed_limit_input_ = new QDoubleSpinBox;
  speed_limit_input_->setRange(kMinLinearSpeedLimit, kMaxLinearSpeedLimit);
  speed_limit_input_->setDecimals(2);
  speed_limit_input_->setSingleStep(0.05);
  speed_limit_input_->setSuffix(" m/s");
  speed_limit_input_->setValue(kMaxLinearSpeedLimit);
  speed_limit_button_ = new QPushButton("Appliquer");
  speed_limit_button_->setEnabled(false);
  connect(speed_limit_button_, &QPushButton::clicked, this, &MyPanel::requestSpeedLimit);
  speed_limit_input_->findChild<QLineEdit *>()->installEventFilter(this);
  speed_layout->addWidget(speed_limit_input_);
  speed_layout->addWidget(speed_limit_button_);
  layout->addLayout(speed_layout);
  speed_limit_status_ = new QLabel("Limite : en attente du PLC");
  speed_limit_status_->setAlignment(Qt::AlignCenter);
  speed_limit_status_->setWordWrap(true);
  layout->addWidget(speed_limit_status_);

  layout->addStretch();

  timeout_timer_ = new QTimer(this);
  connect(timeout_timer_, &QTimer::timeout, this, &MyPanel::checkTimeouts);
  timeout_timer_->start(200);

  setState(State::UNKNOWN);
}

bool MyPanel::eventFilter(QObject * watched, QEvent * event)
{
  if (watched == speed_limit_input_->findChild<QLineEdit *>() &&
    event->type() == QEvent::KeyPress)
  {
    const auto * key = static_cast<QKeyEvent *>(event);
    if (key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter) {
      speed_limit_input_->interpretText();
      requestSpeedLimit();
      return true;
    }
  }
  return rviz_common::Panel::eventFilter(watched, event);
}

void MyPanel::onInitialize()
{
  node_ptr_ = getDisplayContext()->getRosNodeAbstraction().lock();
  auto node = node_ptr_->get_raw_node();

  request_pub_ = node->create_publisher<std_msgs::msg::String>(kRequestTopic, 10);
  speed_request_pub_ = node->create_publisher<std_msgs::msg::Float64>(kSpeedLimitRequestTopic, 10);
  speed_limit_sub_ = node->create_subscription<std_msgs::msg::Float64>(
    kSpeedLimitTopic, 10,
    [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
      QMetaObject::invokeMethod(
        this, "setSpeedLimit", Qt::QueuedConnection, Q_ARG(double, msg->data));
    });

  state_sub_ = node->create_subscription<std_msgs::msg::String>(
    kStateTopic, 10,
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      QMetaObject::invokeMethod(
        this, "setStateFromString", Qt::QueuedConnection,
        Q_ARG(QString, QString::fromStdString(msg->data)));
    });

  speed_info_sub_ = node->create_subscription<minos_interfaces::msg::StateInfo>(
    "/minos/linear_speed_limit/info", 10,
    [this](minos_interfaces::msg::StateInfo::ConstSharedPtr msg) {
      const QString requested = QString::fromStdString(msg->requested);
      if (msg->kind == minos_interfaces::msg::StateInfo::KIND_REFUSED &&
        requested.startsWith("speed_limit:"))
      {
        bool ok = false;
        const double limit = requested.mid(QString("speed_limit:").length()).toDouble(&ok);
        if (ok) {
          QMetaObject::invokeMethod(
            this, "setSpeedLimitRefused", Qt::QueuedConnection,
            Q_ARG(double, limit), Q_ARG(QString, QString::fromStdString(msg->reason)));
        } else {
          RCLCPP_ERROR(rclcpp::get_logger("minos_rviz_panel"), "Invalid speed-limit refusal");
        }
      }
    });

  info_sub_ = node->create_subscription<minos_interfaces::msg::StateInfo>(
    kInfoTopic,
    rclcpp::QoS(1).reliable().transient_local(),
    [this](minos_interfaces::msg::StateInfo::ConstSharedPtr msg) {
      // pending/cancelled reuse the transient banner used for refusals
      QString kind = (msg->kind == minos_interfaces::msg::StateInfo::KIND_EMERGENCY)
        ? "emergency" : "refused";
      QMetaObject::invokeMethod(
        this, "setInfo", Qt::QueuedConnection,
        Q_ARG(QString, kind),
        Q_ARG(QString, QString::fromStdString(msg->reason)));
    });
}

void MyPanel::setInfo(const QString & kind, const QString & text)
{
  if (kind == "emergency") {
    emergency_reason_ = text;
  } else if (kind == "refused") {
    refusal_text_ = text;
    refusal_elapsed_.restart();
  }
  refreshStyles();
}

void MyPanel::checkTimeouts()
{
  bool changed = false;

  if (!last_speed_limit_msg_.isValid() || last_speed_limit_msg_.elapsed() > kStaleTimeoutMs) {
    speed_limit_button_->setEnabled(false);
    speed_limit_status_->setText("Limite : PLC hors ligne ou non disponible");
    speed_request_pending_ = false;
  } else if (speed_request_pending_ && speed_request_elapsed_.elapsed() > kRequestTimeoutMs) {
    speed_request_pending_ = false;
    speed_request_failed_ = true;
    speed_request_failure_reason_ = "Limite demandée non confirmée";
    speed_limit_status_->setText("Limite non confirmée par le PLC");
  }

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

  if (!refusal_text_.isEmpty() && refusal_elapsed_.isValid() &&
      refusal_elapsed_.elapsed() > kRefusalDisplayMs)
  {
    refusal_text_.clear();
    changed = true;
  }

  if (changed) {
    refreshStyles();
  }
}

void MyPanel::requestSpeedLimit()
{
  if (!speed_request_pub_ || !speed_limit_button_->isEnabled()) {
    return;
  }
  requested_speed_limit_ = speed_limit_input_->value();
  speed_request_pending_ = true;
  speed_request_failed_ = false;
  speed_request_failure_reason_.clear();
  speed_request_elapsed_.restart();
  speed_limit_status_->setText("Limite : en attente de confirmation");
  std_msgs::msg::Float64 msg;
  msg.data = requested_speed_limit_;
  speed_request_pub_->publish(msg);
}

void MyPanel::setSpeedLimit(double limit)
{
  if (!std::isfinite(limit) || limit < kMinLinearSpeedLimit || limit > kMaxLinearSpeedLimit) {
    speed_limit_button_->setEnabled(false);
    speed_limit_status_->setText("Limite reçue du PLC invalide");
    return;
  }
  const bool first_message = !last_speed_limit_msg_.isValid();
  last_speed_limit_msg_.restart();
  speed_limit_button_->setEnabled(true);
  if (first_message) {
    speed_limit_input_->setValue(limit);
  }
  if (speed_request_pending_ && std::abs(limit - requested_speed_limit_) > 0.0001) {
    return;
  }
  if (speed_request_failed_ && std::abs(limit - requested_speed_limit_) > 0.0001) {
    speed_limit_status_->setText(
      QString("%1 ; actuelle : %2 m/s")
      .arg(speed_request_failure_reason_).arg(limit, 0, 'f', 2));
    return;
  }
  speed_request_pending_ = false;
  speed_request_failed_ = false;
  speed_limit_status_->setText(QString("Limite appliquée : %1 m/s").arg(limit, 0, 'f', 2));
}

void MyPanel::setSpeedLimitRefused(double limit, const QString & reason)
{
  if (!speed_request_pending_ || std::abs(limit - requested_speed_limit_) > 0.0001) {
    return;
  }
  speed_request_pending_ = false;
  speed_request_failed_ = true;
  speed_request_failure_reason_ = reason;
  speed_limit_status_->setText(reason);
}

void MyPanel::requestState(State state)
{
  if (request_pub_) {
    std_msgs::msg::String msg;
    msg.data = stateToString(state).toStdString();
    request_pub_->publish(msg);
  }

  if (!state_sub_) {
    setState(state);
    return;
  }

  request_failed_ = false;
  if (state == current_state_ && !stale_) {
    requested_state_ = State::UNKNOWN;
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
    requested_state_ = State::UNKNOWN;
    request_failed_ = false;
  } else if (changed && request_failed_) {
    requested_state_ = State::UNKNOWN;
    request_failed_ = false;
  }
  refreshStyles();
}

void MyPanel::refreshStyles()
{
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

  const bool refusal_visible = !refusal_text_.isEmpty() &&
    refusal_elapsed_.isValid() &&
    refusal_elapsed_.elapsed() < kRefusalDisplayMs;

  if (current_state_ == State::ARRET_URGENCE && !emergency_reason_.isEmpty()) {
    QString txt = " Cause de l'urgence : " + emergency_reason_;
    if (refusal_visible) {
      txt += "\n✕ " + refusal_text_;
    }
    reason_label_->setText(txt);
    reason_label_->setStyleSheet(
      "QLabel { color: white; background-color: #8e0000; border-radius: 4px; padding: 4px; }");
  } else if (refusal_visible) {
    reason_label_->setText("✕ " + refusal_text_);
    reason_label_->setStyleSheet(
      "QLabel { color: #ff8a80; background-color: #4a1f1f; border-radius: 4px; padding: 4px; }");
  } else {
    reason_label_->setText("");
    reason_label_->setStyleSheet("QLabel { background: transparent; }");
  }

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