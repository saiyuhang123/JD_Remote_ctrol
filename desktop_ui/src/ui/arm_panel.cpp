#include "ui/arm_panel.h"
#include "adapters/ros_adapter.h"
#include <QComboBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

ArmPanel::ArmPanel(const DesktopConfig &config, RosAdapter *ros, bool offline, QWidget *parent)
  : QWidget(parent), ros_(ros), offline_(offline), process_(new ProcessManager(config, this)) {
  auto *layout = new QVBoxLayout(this);
  auto *title = new QLabel("Elite CS66 机械臂末端"); title->setProperty("deviceHeading", true); layout->addWidget(title);
  selected_ = new QLabel("当前末端：未检测"); selected_->setWordWrap(true); layout->addWidget(selected_);
  status_ = new QLabel("尚未启动"); status_->setWordWrap(true); layout->addWidget(status_);
  mode_ = new QComboBox; mode_->setObjectName("armEndEffectorMode");
  mode_->addItem("自动检测三种夹爪", "auto");
  mode_->addItem("灵巧手", "linkerhand"); mode_->addItem("二指夹爪", "two_finger");
  mode_->addItem("柔触三指", "soft_touch"); mode_->addItem("打磨头（手动选择）", "polish");
  layout->addWidget(mode_);
  auto *session = new QGridLayout;
  start_ = new QPushButton("启动末端系统"); stop_ = new QPushButton("停止末端系统");
  start_->setObjectName("armStart"); stop_->setObjectName("armStop");
  session->addWidget(start_, 0, 0); session->addWidget(stop_, 0, 1); layout->addLayout(session);
  auto *targetLayout = new QFormLayout;
  target_ = new QLineEdit("apple"); target_->setObjectName("armTargetClass");
  auto *setTarget = new QPushButton("设置目标类别");
  connect(setTarget, &QPushButton::clicked, this, [this] { ros_->setArmTarget(target_->text()); });
  targetLayout->addRow("目标类别", target_); targetLayout->addRow(setTarget); layout->addLayout(targetLayout);
  graspWidgets_ << target_ << setTarget;
  auto *commands = new QGridLayout;
  const QStringList names{"张开", "闭合", "抓取", "抓取并保持", "放置", "Home", "Home2", "预备位"};
  const QStringList commandsName{"open", "close", "grasp", "grasp_hold", "place", "home", "home2", "ready"};
  for (int i = 0; i < names.size(); ++i) {
    auto *button = new QPushButton(names.at(i));
    const auto command = commandsName.at(i);
    button->setObjectName("armCommand" + command);
    connect(button, &QPushButton::clicked, this, [this, command] { ros_->armCommand(command); });
    motionButtons_ << button; graspWidgets_ << button; commands->addWidget(button, i/2, i%2);
  }
  layout->addLayout(commands);
  statusButton_ = new QPushButton("读取抓取状态"); graspWidgets_ << statusButton_;
  connect(statusButton_, &QPushButton::clicked, this, [this] { ros_->armCommand("status"); });
  layout->addWidget(statusButton_);
  auto *polishLayout = new QGridLayout;
  polishRun_ = new QPushButton("开始打磨"); polishCancel_ = new QPushButton("安全取消打磨");
  polishHome_ = new QPushButton("打磨头回 Home2");
  polishRun_->setObjectName("polishRun"); polishCancel_->setObjectName("polishCancel");
  polishHome_->setObjectName("polishHome");
  polishLayout->addWidget(polishRun_, 0, 0); polishLayout->addWidget(polishCancel_, 0, 1);
  polishLayout->addWidget(polishHome_, 1, 0); layout->addLayout(polishLayout);
  connect(polishRun_, &QPushButton::clicked, this, [this] { ros_->polishCommand("run"); });
  connect(polishCancel_, &QPushButton::clicked, this, [this] { ros_->polishCommand("cancel"); });
  connect(polishHome_, &QPushButton::clicked, this, [this] { ros_->polishCommand("home"); });
  layout->addStretch();
  connect(start_, &QPushButton::clicked, this, [this] {
    if (!offline_ && !process_->running()) {
      activeMode_ = mode_->currentData().toString();
      process_->start({"ros2", "launch", "kybot_grasp", "grasp.launch.py",
                       "end_effector:=" + activeMode_});
    }
    refresh();
  });
  connect(stop_, &QPushButton::clicked, this, [this] {
    if (process_->running()) process_->stop();
    ready_ = false; activeMode_.clear(); refresh();
  });
  connect(mode_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          [this] { ready_ = false; refresh(); });
  connect(process_, &ProcessManager::output, this, [this](const QString &text) { emit message(text); });
  connect(process_, &ProcessManager::runningChanged, this, [this] { refresh(); });
  connect(ros_, &RosAdapter::armStatus, this, [this](const QString &text) {
    const auto value = QJsonDocument::fromJson(text.toUtf8()).object();
    if (value.isEmpty()) return;
    statusAge_.restart(); ready_ = value.value("ready").toBool();
    selected_->setText("当前末端：" + value.value("selected").toString("未检测"));
    status_->setText(value.value("message").toString());
    refresh();
  });
  connect(ros_, &RosAdapter::requestFinished, this, [this](const QString &operation, bool, const QString &detail) {
    if (operation == "arm_command") status_->setText(detail);
  });
  auto *timer = new QTimer(this); connect(timer, &QTimer::timeout, this, &ArmPanel::refresh); timer->start(500);
  refresh();
}

ArmPanel::~ArmPanel() { process_->stop(); }
void ArmPanel::setControlEnabled(bool enabled) { controlEnabled_ = enabled; refresh(); }
void ArmPanel::refresh() {
  const bool running = process_->running();
  const QString mode = running ? activeMode_ : mode_->currentData().toString();
  const bool polish = mode == "polish";
  mode_->setEnabled(!offline_ && !running);
  start_->setEnabled(!offline_ && !running);
  stop_->setEnabled(!offline_ && running);
  statusButton_->setEnabled(!offline_ && running);
  target_->setEnabled(!offline_ && running);
  for (auto *widget : graspWidgets_) widget->setVisible(!polish);
  for (auto *button : motionButtons_) button->setEnabled(!offline_ && running && ready_ && controlEnabled_);
  polishRun_->setVisible(polish); polishCancel_->setVisible(polish); polishHome_->setVisible(polish);
  polishRun_->setEnabled(!offline_ && running && ready_ && controlEnabled_);
  polishHome_->setEnabled(!offline_ && running && ready_ && controlEnabled_);
  polishCancel_->setEnabled(!offline_ && running);
  if (!offline_ && running && statusAge_.isValid() && statusAge_.elapsed() > 3000) {
    status_->setText("等待末端管理器状态…");
  }
}
