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
  stop_->setStyleSheet(
    "QPushButton { background:#facc15; color:#422006; border:1px solid #ca8a04; font-weight:600; }"
    "QPushButton:hover { background:#eab308; }"
    "QPushButton:disabled { background:#fef3c7; color:#92774e; border-color:#e8d9a8; }");
  emergencyStop_ = new QPushButton("机械臂急停（软件）");
  emergencyStop_->setObjectName("armEmergencyStop");
  emergencyStop_->setStyleSheet(
    "QPushButton { background:#c93434; color:#ffffff; border:1px solid #b82929; font-weight:600; }"
    "QPushButton:hover { background:#b82929; }"
    "QPushButton:disabled { background:#a76c6c; color:#f6dcdc; border-color:#a76c6c; }");
  session->addWidget(start_, 0, 0); session->addWidget(stop_, 0, 1);
  session->addWidget(emergencyStop_, 1, 0, 1, 2);
  layout->addLayout(session);
  armStopStatus_ = new QLabel;
  armStopStatus_->setObjectName("armEmergencyStopStatus");
  armStopStatus_->setStyleSheet("color:#b91c1c; font-weight:600;");
  armStopStatus_->setWordWrap(true);
  armStopStatus_->hide();
  layout->addWidget(armStopStatus_);
  connect(emergencyStop_, &QPushButton::clicked, this, [this] {
    armStopPending_ = true;
    armStopStatus_->setText("正在请求机械臂停止…");
    armStopStatus_->show();
    refresh();
    ros_->emergencyStopArm();
  });
  connect(ros_, &RosAdapter::armEmergencyState, this, [this](bool stopped) {
    if (!armStopPending_) {
      if (!stopped) {
        armStopStatus_->hide();
      } else if (armStopStatus_->isHidden()) {
        armStopStatus_->setText("机械臂软件急停保持中");
        armStopStatus_->show();
      }
    }
    refresh();
  });
  if (ros_->armEmergencyStopped()) {
    armStopStatus_->setText("机械臂软件急停保持中");
    armStopStatus_->show();
  }
  graspControls_ = new QWidget; graspControls_->setObjectName("armGripperControls");
  auto *graspLayout = new QVBoxLayout(graspControls_);
  graspLayout->setContentsMargins(0, 0, 0, 0);
  layout->addWidget(graspControls_);
  auto *targetLayout = new QFormLayout;
  target_ = new QLineEdit("apple"); target_->setObjectName("armTargetClass");
  setTarget_ = new QPushButton("设置目标类别");
  connect(setTarget_, &QPushButton::clicked, this, [this] { ros_->setArmTarget(target_->text()); });
  targetLayout->addRow("目标类别", target_); targetLayout->addRow(setTarget_); graspLayout->addLayout(targetLayout);
  placementClass_ = new QLineEdit;
  placementClass_->setObjectName("armPlacementClass");
  placementClass_->setPlaceholderText("默认 bottle，例如 cup");
  setPlacementClass_ = new QPushButton("应用放置参照物");
  setPlacementClass_->setObjectName("armSetPlacementClass");
  targetLayout->addRow("放置参照物", placementClass_);
  targetLayout->addRow(setPlacementClass_);
  connect(placementClass_, &QLineEdit::textChanged, this, [this] { refresh(); });
  connect(setPlacementClass_, &QPushButton::clicked, this, [this] {
    placementClassPending_ = true;
    refresh();
    ros_->setPlacementClass(placementClass_->text());
  });
  auto *commands = new QGridLayout;
  const QStringList names{"张开", "闭合", "抓取", "抓取并保持", "放置", "Home", "Home2", "预备位"};
  const QStringList commandsName{"open", "close", "grasp", "grasp_hold", "place", "home", "home2", "ready"};
  for (int i = 0; i < names.size(); ++i) {
    auto *button = new QPushButton(names.at(i));
    const auto command = commandsName.at(i);
    button->setObjectName("armCommand" + command);
    if (command == "place") {
      placeButton_ = button;
      button->setToolTip("在 Home2 识别放置参照物，到画面左侧 10 cm 停稳后松爪");
    }
    connect(button, &QPushButton::clicked, this, [this, command] { ros_->armCommand(command); });
    motionButtons_ << button; commands->addWidget(button, i/2, i%2);
  }
  graspLayout->addLayout(commands);
  poseSettings_ = new QGroupBox(this);
  poseSettings_->setObjectName("armPoseSettings");
  auto *poseLayout = new QVBoxLayout(poseSettings_);
  saveHome_ = new QPushButton(poseSettings_);
  saveHome2_ = new QPushButton(poseSettings_);
  saveHome_->setObjectName("armSaveHome");
  saveHome2_->setObjectName("armSaveHome2");
  connect(saveHome_, &QPushButton::clicked, this, [this] { savePose("home"); });
  connect(saveHome2_, &QPushButton::clicked, this, [this] {
    savePose(selectedMode_ == "polish" ? "observation" : "home2");
  });
  poseStatus_ = new QLabel(poseSettings_);
  poseStatus_->setObjectName("armPoseSaveStatus");
  poseStatus_->setWordWrap(true);
  poseStatus_->hide();
  poseLayout->addWidget(saveHome_);
  poseLayout->addWidget(saveHome2_);
  poseLayout->addWidget(poseStatus_);
  statusButton_ = new QPushButton("读取抓取状态");
  connect(statusButton_, &QPushButton::clicked, this, [this] { ros_->armCommand("status"); });
  graspLayout->addWidget(statusButton_);
  polishControls_ = new QWidget; polishControls_->setObjectName("armPolishControls");
  auto *polishLayout = new QGridLayout(polishControls_);
  polishLayout->setContentsMargins(0, 0, 0, 0);
  polishRun_ = new QPushButton("开始打磨"); polishCancel_ = new QPushButton("安全取消打磨");
  polishSimulate_ = new QPushButton("模拟打磨");
  polishSimulate_->setToolTip("识别板面并在上方走完整条轨迹，打磨头保持关闭");
  polishHome_ = new QPushButton("回打磨 Home");
  polishToolOn_ = new QPushButton("启动打磨头");
  polishToolOff_ = new QPushButton("关闭打磨头");
  polishRun_->setObjectName("polishRun"); polishCancel_->setObjectName("polishCancel");
  polishSimulate_->setObjectName("polishSimulate");
  polishHome_->setObjectName("polishHome");
  polishToolOn_->setObjectName("polishToolOn");
  polishToolOff_->setObjectName("polishToolOff");
  polishLayout->addWidget(polishRun_, 0, 0); polishLayout->addWidget(polishSimulate_, 0, 1);
  polishLayout->addWidget(polishHome_, 1, 0); polishLayout->addWidget(polishCancel_, 1, 1);
  polishLayout->addWidget(polishToolOn_, 2, 0);
  polishLayout->addWidget(polishToolOff_, 2, 1);
  layout->addWidget(polishControls_);
  connect(polishRun_, &QPushButton::clicked, this, [this] { ros_->polishCommand("run"); });
  connect(polishSimulate_, &QPushButton::clicked, this, [this] { ros_->polishCommand("simulate"); });
  connect(polishCancel_, &QPushButton::clicked, this, [this] { ros_->polishCommand("cancel"); });
  connect(polishHome_, &QPushButton::clicked, this, [this] { ros_->polishCommand("home"); });
  connect(polishToolOn_, &QPushButton::clicked, this, [this] { setPolishToolEnabled(true); });
  connect(polishToolOff_, &QPushButton::clicked, this, [this] { setPolishToolEnabled(false); });
  layout->addWidget(poseSettings_);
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
    const bool readPlacement = mode != selectedMode_ || !ready_ || !statusAge_.isValid()
        || statusAge_.elapsed() > statusTimeoutMs;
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
    if (readPlacement && ready_ && !mode.isEmpty() && mode != "polish") {
      if (!placementClassPending_) {
        placementClass_->clear();
        placementClass_->setModified(false);
      }
      ros_->readPlacementClass();
    }
  });
  connect(ros_, &RosAdapter::requestFinished, this, [this](const QString &operation, bool ok, const QString &detail) {
    if (operation == "placement_class_read") {
      if (ok && !placementClass_->isModified() && !placementClassPending_)
        placementClass_->setText(detail);
      return;
    }
    if (operation == "placement_class_set") {
      placementClassPending_ = false;
      if (ok) {
        placementClass_->setText(detail);
        placementClass_->setModified(true);
      }
      status_->setText(ok ? "放置参照物已应用：" + detail : "设置放置参照物失败：" + detail);
      refresh();
      return;
    }
    if (operation == "arm_emergency_stop") {
      armStopPending_ = false;
      armStopStatus_->setText(ok ? detail : "机械臂停止未确认。" + detail);
      armStopStatus_->show();
      refresh();
      return;
    }
    if (operation == "polish_tool_on" || operation == "polish_tool_off") {
      const bool enabled = operation == "polish_tool_on";
      const bool display = !enabled || !polishToolOffPending_;
      if (enabled) polishToolOnPending_ = false;
      else polishToolOffPending_ = false;
      if (display && selectedMode_ == "polish" && !stopping_ &&
          statusAge_.isValid() && statusAge_.elapsed() <= statusTimeoutMs) {
        status_->setText(detail);
      }
      refresh();
      return;
    }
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

void ArmPanel::setPolishToolEnabled(bool enabled) {
  if (enabled) polishToolOnPending_ = true;
  else polishToolOffPending_ = true;
  status_->setText(enabled ? "正在请求启动打磨头…" : "正在请求关闭打磨头…");
  refresh();
  ros_->setPolishToolEnabled(enabled);
}

void ArmPanel::refresh() {
  const bool running = process_->running();
  const bool fresh = !stopping_ && statusAge_.isValid() && statusAge_.elapsed() <= statusTimeoutMs;
  const QString mode = fresh ? selectedMode_ : QString();
  const bool conflict = fresh && conflict_;
  const bool polish = mode == "polish";
  const bool gripper = !mode.isEmpty() && !polish;
  const bool available = !offline_ && fresh && ready_ && !conflict;
  const bool armStopActive = ros_->armEmergencyStopped() || armStopPending_;
  const bool writes = available && controlEnabled_ && !armStopActive;
  selected_->setText("当前末端：" + (conflict ? QString("检测冲突") : toolNames.value(mode, "未检测")));
  status_->setStyleSheet(conflict ? "color:#b91c1c; font-weight:600;" : QString());
  start_->setEnabled(!offline_ && !running && !fresh);
  stop_->setEnabled(!offline_ && running && !stopping_);
  emergencyStop_->setEnabled(!offline_ && !armStopPending_);
  graspControls_->setVisible(gripper);
  polishControls_->setVisible(polish);
  poseSettings_->setVisible(gripper || polish);
  if (gripper || polish) {
    poseSettings_->setTitle(toolNames.value(mode) + "位姿设置");
    saveHome_->setText(polish ? "保存当前为打磨 Home" : "保存当前为导航 Home");
    saveHome2_->setText(polish ? "保存当前为打磨观察位" : "保存当前为观察 Home2");
    saveHome_->setToolTip(polish ? "保存当前关节角，供打磨回位和导航收臂使用" :
                                  "保存机械臂当前关节角，供导航收臂使用");
    saveHome2_->setToolTip(polish ? "保存当前关节角，供打磨前拍照定位使用" :
                                   "保存机械臂当前关节角，供抓取和放置观察使用");
  }
  const bool canSave = writes && pendingPoseTool_.isEmpty();
  saveHome_->setEnabled((gripper || polish) && canSave);
  saveHome2_->setEnabled((gripper || polish) && canSave);
  statusButton_->setEnabled(gripper && available);
  target_->setEnabled(gripper && available);
  setTarget_->setEnabled(gripper && writes);
  for (auto *button : motionButtons_) button->setEnabled(gripper && writes);
  placementClass_->setEnabled(gripper && writes && !placementClassPending_);
  setPlacementClass_->setEnabled(placementClass_->isEnabled()
                                && !placementClass_->text().trimmed().isEmpty());
  placeButton_->setEnabled(gripper && writes && !placementClassPending_);
  polishRun_->setEnabled(polish && canSave);
  polishSimulate_->setEnabled(polish && canSave);
  polishHome_->setEnabled(polish && canSave);
  polishCancel_->setEnabled(polish && available && !armStopActive);
  polishToolOn_->setEnabled(polish && writes && !polishToolOnPending_ && !polishToolOffPending_);
  polishToolOff_->setEnabled(polish && !offline_ && !polishToolOffPending_);
  if (stopping_) status_->setText("正在停止末端系统…");
  else if (!fresh && statusAge_.isValid()) status_->setText("末端管理器状态已超时");
  else if (!fresh && running) status_->setText("等待末端管理器状态…");
}
