#include "ui/arm_panel.h"
#include "adapters/ros_adapter.h"
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

namespace {
constexpr int statusTimeoutMs = 3000;
const QHash<QString, QString> toolNames{
  {"linkerhand", "灵巧手"}, {"two_finger", "二指夹爪"}, {"soft_touch", "柔触三指气爪"}, {"polish", "打磨头"}
};
}

ArmPanel::ArmPanel(const DesktopConfig &config, RosAdapter *ros, bool offline, QWidget *parent)
  : QWidget(parent), ros_(ros), offline_(offline), process_(new ProcessManager(config, this)) {
  auto *layout = new QVBoxLayout(this);
  auto *title = new QLabel("Elite CS66 机械臂末端"); title->setProperty("deviceHeading", true); layout->addWidget(title);
  selected_ = new QLabel; selected_->setObjectName("armSelectedEndEffector");
  selected_->setWordWrap(true); layout->addWidget(selected_);
  status_ = new QLabel("尚未启动"); status_->setObjectName("armEndEffectorStatus");
  status_->setWordWrap(true); layout->addWidget(status_);
  auto *session = new QGridLayout;
  start_ = new QPushButton("启动末端系统"); stop_ = new QPushButton("停止末端系统");
  start_->setObjectName("armStart"); stop_->setObjectName("armStop");
  session->addWidget(start_, 0, 0); session->addWidget(stop_, 0, 1); layout->addLayout(session);
  graspControls_ = new QWidget; graspControls_->setObjectName("armGripperControls");
  auto *graspLayout = new QVBoxLayout(graspControls_);
  graspLayout->setContentsMargins(0, 0, 0, 0);
  layout->addWidget(graspControls_);
  auto *targetLayout = new QFormLayout;
  target_ = new QLineEdit("apple"); target_->setObjectName("armTargetClass");
  setTarget_ = new QPushButton("设置目标类别");
  connect(setTarget_, &QPushButton::clicked, this, [this] { ros_->setArmTarget(target_->text()); });
  targetLayout->addRow("目标类别", target_); targetLayout->addRow(setTarget_); graspLayout->addLayout(targetLayout);
  auto *commands = new QGridLayout;
  const QStringList names{"张开", "闭合", "抓取", "抓取并保持", "放置", "Home", "Home2", "预备位"};
  const QStringList commandsName{"open", "close", "grasp", "grasp_hold", "place", "home", "home2", "ready"};
  for (int i = 0; i < names.size(); ++i) {
    auto *button = new QPushButton(names.at(i));
    const auto command = commandsName.at(i);
    button->setObjectName("armCommand" + command);
    connect(button, &QPushButton::clicked, this, [this, command] { ros_->armCommand(command); });
    motionButtons_ << button; commands->addWidget(button, i/2, i%2);
  }
  graspLayout->addLayout(commands);
  poseSettings_ = new QGroupBox(graspControls_);
  poseSettings_->setObjectName("armPoseSettings");
  auto *poseLayout = new QVBoxLayout(poseSettings_);
  saveHome_ = new QPushButton("保存当前为导航 Home", poseSettings_);
  saveHome2_ = new QPushButton("保存当前为观察 Home2", poseSettings_);
  saveHome_->setObjectName("armSaveHome");
  saveHome2_->setObjectName("armSaveHome2");
  saveHome_->setToolTip("保存机械臂当前关节角，供导航收臂使用");
  saveHome2_->setToolTip("保存机械臂当前关节角，供抓取观察和归位使用");
  connect(saveHome_, &QPushButton::clicked, this, [this] { savePose("home"); });
  connect(saveHome2_, &QPushButton::clicked, this, [this] { savePose("home2"); });
  poseStatus_ = new QLabel(poseSettings_);
  poseStatus_->setObjectName("armPoseSaveStatus");
  poseStatus_->setWordWrap(true);
  poseStatus_->hide();
  poseLayout->addWidget(saveHome_);
  poseLayout->addWidget(saveHome2_);
  poseLayout->addWidget(poseStatus_);
  graspLayout->addWidget(poseSettings_);
  statusButton_ = new QPushButton("读取抓取状态");
  connect(statusButton_, &QPushButton::clicked, this, [this] { ros_->armCommand("status"); });
  graspLayout->addWidget(statusButton_);
  polishControls_ = new QWidget; polishControls_->setObjectName("armPolishControls");
  auto *polishLayout = new QGridLayout(polishControls_);
  polishLayout->setContentsMargins(0, 0, 0, 0);
  polishRun_ = new QPushButton("开始打磨"); polishCancel_ = new QPushButton("安全取消打磨");
  polishHome_ = new QPushButton("打磨头回 Home2");
  polishRun_->setObjectName("polishRun"); polishCancel_->setObjectName("polishCancel");
  polishHome_->setObjectName("polishHome");
  polishLayout->addWidget(polishRun_, 0, 0); polishLayout->addWidget(polishCancel_, 0, 1);
  polishLayout->addWidget(polishHome_, 1, 0); layout->addWidget(polishControls_);
  connect(polishRun_, &QPushButton::clicked, this, [this] { ros_->polishCommand("run"); });
  connect(polishCancel_, &QPushButton::clicked, this, [this] { ros_->polishCommand("cancel"); });
  connect(polishHome_, &QPushButton::clicked, this, [this] { ros_->polishCommand("home"); });
  layout->addStretch();
  connect(start_, &QPushButton::clicked, this, [this] {
    if (!offline_ && !process_->running()) {
      process_->start({"ros2", "launch", "kybot_grasp", "grasp.launch.py",
                       "end_effector:=auto", "perception_mode:=rgbd"});
    }
    refresh();
  });
  connect(stop_, &QPushButton::clicked, this, [this] {
    if (process_->running()) {
      stopping_ = true;
      process_->stop();
    }
    refresh();
  });
  connect(process_, &ProcessManager::output, this, [this](const QString &text) { emit message(text); });
  connect(process_, &ProcessManager::runningChanged, this, [this](bool running) {
    if (!running) {
      stopping_ = false;
      statusAge_.invalidate();
      status_->setText("末端系统已停止");
    }
    refresh();
  });
  connect(ros_, &RosAdapter::armStatus, this, [this](const QString &text) {
    const auto value = QJsonDocument::fromJson(text.toUtf8()).object();
    if (value.isEmpty() || stopping_) return;
    const auto detected = value.value("detected_grippers").toArray();
    conflict_ = detected.size() > 1;
    const auto selection = value.value("selected").toString();
    const auto mode = !conflict_ && toolNames.contains(selection) ? selection : QString();
    if (mode != selectedMode_) poseStatus_->hide();
    selectedMode_ = mode;
    ready_ = value.value("ready").toBool() && !value.value("busy").toBool();
    QString detail = value.value("message").toString();
    if (conflict_) {
      QStringList names;
      for (const auto &name : detected) names << toolNames.value(name.toString(), name.toString());
      detail = "末端冲突，同时检测到 " + names.join("、");
    } else if (!selectedMode_.isEmpty() && !ready_) {
      detail += "，等待控制服务";
    }
    if (!statusAge_.isValid() || statusAge_.elapsed() > statusTimeoutMs || detectorMessage_ != detail) {
      detectorMessage_ = detail;
      status_->setText(detail);
    }
    statusAge_.start();
    refresh();
  });
  connect(ros_, &RosAdapter::requestFinished, this, [this](const QString &operation, bool, const QString &detail) {
    if (!pendingPoseTool_.isEmpty() && operation == "arm_pose/" + pendingPoseTool_) {
      if (pendingPoseTool_ == selectedMode_ && !stopping_ &&
          statusAge_.isValid() && statusAge_.elapsed() <= statusTimeoutMs) {
        poseStatus_->setText(detail);
        poseStatus_->show();
      } else {
        poseStatus_->hide();
      }
      pendingPoseTool_.clear();
      refresh();
    }
    if (operation == "arm_command" && !selectedMode_.isEmpty() && !stopping_ &&
        statusAge_.isValid() && statusAge_.elapsed() <= statusTimeoutMs) {
      status_->setText(detail);
    }
  });
  auto *timer = new QTimer(this); connect(timer, &QTimer::timeout, this, &ArmPanel::refresh); timer->start(500);
  refresh();
}

ArmPanel::~ArmPanel() { process_->stop(); }
void ArmPanel::setControlEnabled(bool enabled) { controlEnabled_ = enabled; refresh(); }
void ArmPanel::savePose(const QString &pose) {
  const auto tool = selectedMode_;
  pendingPoseTool_ = tool;
  poseStatus_->setText("正在读取关节角…");
  poseStatus_->show();
  refresh();
  ros_->saveArmPose(tool, pose);
}

void ArmPanel::refresh() {
  const bool running = process_->running();
  const bool fresh = !stopping_ && statusAge_.isValid() && statusAge_.elapsed() <= statusTimeoutMs;
  const QString mode = fresh ? selectedMode_ : QString();
  const bool conflict = fresh && conflict_;
  const bool polish = mode == "polish";
  const bool gripper = !mode.isEmpty() && !polish;
  const bool available = !offline_ && fresh && ready_ && !conflict;
  const bool writes = available && controlEnabled_;
  selected_->setText("当前末端：" + (conflict ? QString("检测冲突") : toolNames.value(mode, "未检测")));
  status_->setStyleSheet(conflict ? "color:#b91c1c; font-weight:600;" : QString());
  start_->setEnabled(!offline_ && !running && !fresh);
  stop_->setEnabled(!offline_ && running && !stopping_);
  graspControls_->setVisible(gripper);
  polishControls_->setVisible(polish);
  if (gripper) poseSettings_->setTitle(toolNames.value(mode) + "位姿设置");
  saveHome_->setEnabled(gripper && writes && pendingPoseTool_.isEmpty());
  saveHome2_->setEnabled(gripper && writes && pendingPoseTool_.isEmpty());
  statusButton_->setEnabled(gripper && available);
  target_->setEnabled(gripper && available);
  setTarget_->setEnabled(gripper && writes);
  for (auto *button : motionButtons_) button->setEnabled(gripper && writes);
  polishRun_->setEnabled(polish && writes);
  polishHome_->setEnabled(polish && writes);
  polishCancel_->setEnabled(polish && available);
  if (stopping_) status_->setText("正在停止末端系统…");
  else if (!fresh && statusAge_.isValid()) status_->setText("末端管理器状态已超时");
  else if (!fresh && running) status_->setText("等待末端管理器状态…");
}
