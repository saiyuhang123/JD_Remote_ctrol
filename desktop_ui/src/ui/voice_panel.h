#pragma once
#include <QElapsedTimer>
#include <QWidget>

class QLabel;
class QPlainTextEdit;
class QPushButton;
class QTimer;
class RosAdapter;

class VoicePanel : public QWidget {
  Q_OBJECT
public:
  VoicePanel(RosAdapter *ros, bool offline, QWidget *parent = nullptr);
  void setControlEnabled(bool enabled);
private:
  void refresh();
  void setRecording(bool recording);
  RosAdapter *ros_;
  bool offline_, controlEnabled_ = false, recording_ = false;
  QPushButton *ptt_;
  QLabel *status_, *recordingStatus_;
  QPlainTextEdit *text_;
  QElapsedTimer recordingTime_;
  QTimer *responseTimer_;
};
