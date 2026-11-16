#include "ui/voice_panel.h"
#include "adapters/ros_adapter.h"
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

VoicePanel::VoicePanel(RosAdapter *ros, bool offline, QWidget *parent)
  : QWidget(parent), ros_(ros), offline_(offline) {
  setObjectName("voicePanel");
  auto *layout = new QVBoxLayout(this);
  auto *title = new QLabel("语音输入"); title->setProperty("deviceHeading", true); layout->addWidget(title);
  auto *hint = new QLabel("点击开始说话，再次点击结束并上传识别。");
  hint->setWordWrap(true); hint->setProperty("muted", true); layout->addWidget(hint);
  ptt_ = new QPushButton("点击说话"); ptt_->setObjectName("voicePttButton");
  ptt_->setProperty("consoleRole", "primary"); ptt_->setMinimumHeight(120);
  layout->addWidget(ptt_);
  recordingStatus_ = new QLabel; recordingStatus_->setObjectName("voiceRecordingStatus");
  recordingStatus_->setAlignment(Qt::AlignCenter);
  recordingStatus_->setStyleSheet("color:#dc2626; font-size:20px; font-weight:600;");
  recordingStatus_->hide(); layout->addWidget(recordingStatus_);
  status_ = new QLabel; status_->setObjectName("voiceStatus"); status_->setWordWrap(true);
  status_->setTextFormat(Qt::PlainText); layout->addWidget(status_);
  text_ = new QPlainTextEdit; text_->setObjectName("voiceText"); text_->setReadOnly(true);
  text_->setPlaceholderText("识别结果将在这里显示"); text_->setMinimumHeight(100);
  layout->addWidget(text_, 1);
  responseTimer_ = new QTimer(this); responseTimer_->setSingleShot(true); responseTimer_->setInterval(3000);
  connect(responseTimer_, &QTimer::timeout, this, [this] {
    status_->setText("错误：未收到语音节点响应");
  });
  auto *recordTimer = new QTimer(this);
  connect(recordTimer, &QTimer::timeout, this, [this] {
    if (recording_ && recordingTime_.isValid())
      recordingStatus_->setText(QString("● %1s").arg(recordingTime_.elapsed() / 1000., 0, 'f', 1));
  });
  recordTimer->start(100);
  connect(ptt_, &QPushButton::clicked, this, [this] {
    if (offline_ || !controlEnabled_) return;
    if (recording_) {
      ros_->publishVoicePtt("stop");
      setRecording(false);
      status_->setText("上传识别中…");
    } else {
      text_->clear();
      setRecording(true);
      status_->setText("正在录音");
      ros_->publishVoicePtt("start");
    }
    responseTimer_->start();
  });
  connect(ros_, &RosAdapter::voiceStatus, this, [this](const QString &text) {
    responseTimer_->stop();
    const auto value = QJsonDocument::fromJson(text.toUtf8()).object();
    if (value.isEmpty()) {
      setRecording(false); status_->setText("错误：语音状态数据格式错误"); return;
    }
    const auto state = value.value("state").toString();
    if (state == "idle") {
      setRecording(false); status_->setText("待机");
    } else if (state == "recording") {
      setRecording(true); status_->setText("正在录音");
    } else if (state == "uploading") {
      setRecording(false); status_->setText("上传识别中…");
    } else if (state == "text") {
      setRecording(false); text_->setPlainText(value.value("text").toString()); status_->setText("识别完成");
    } else if (state == "error") {
      setRecording(false);
      status_->setText("错误：" + value.value("detail").toString("语音输入失败"));
    } else {
      setRecording(false); status_->setText("错误：语音节点返回未知状态");
    }
  });
  status_->setText(offline_ ? "离线预览，语音输入不可用" : "请先启用操作");
  refresh();
}

void VoicePanel::setControlEnabled(bool enabled) { controlEnabled_ = enabled; refresh(); }
void VoicePanel::setRecording(bool recording) {
  if (recording && !recording_) recordingTime_.restart();
  recording_ = recording;
  ptt_->setText(recording_ ? "点击结束" : "点击说话");
  recordingStatus_->setVisible(recording_);
  if (recording_) recordingStatus_->setText(QString("● %1s").arg(recordingTime_.elapsed() / 1000., 0, 'f', 1));
  else recordingTime_.invalidate();
}
void VoicePanel::refresh() {
  ptt_->setEnabled(!offline_ && controlEnabled_);
  ptt_->setToolTip(offline_ ? "离线预览，不能发送语音指令" : !controlEnabled_ ? "请先勾选主界面“启用操作”" : QString());
}
