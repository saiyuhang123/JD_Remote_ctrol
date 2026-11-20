#pragma once
#include "runtime/process_manager.h"
#include <QElapsedTimer>
#include <QWidget>

class QLabel;
class QLineEdit;
class QPushButton;
class QGroupBox;
class RosAdapter;

class ArmPanel : public QWidget {
  Q_OBJECT
public:
  ArmPanel(const DesktopConfig &config, RosAdapter *ros, bool offline, QWidget *parent = nullptr);
  ~ArmPanel() override;
  void setControlEnabled(bool enabled);
signals:
  void message(const QString &text);
private:
  void refresh();
  void savePose(const QString &pose);
  RosAdapter *ros_;
  bool offline_, controlEnabled_ = false, ready_ = false, conflict_ = false, stopping_ = false;
  ProcessManager *process_;
  QLabel *status_, *selected_;
  QLineEdit *target_;
  QPushButton *start_, *stop_, *setTarget_, *statusButton_, *polishRun_, *polishCancel_, *polishHome_;
  QPushButton *saveHome_, *saveHome2_;
  QGroupBox *poseSettings_;
  QLabel *poseStatus_;
  QWidget *graspControls_, *polishControls_;
  QString selectedMode_, detectorMessage_, pendingPoseTool_;
  QVector<QPushButton *> motionButtons_;
  QElapsedTimer statusAge_;
};
