#pragma once
#include "runtime/process_manager.h"
#include <QElapsedTimer>
#include <QWidget>

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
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
  RosAdapter *ros_;
  bool offline_, controlEnabled_ = false, ready_ = false;
  ProcessManager *process_;
  QLabel *status_, *selected_;
  QLineEdit *target_;
  QPushButton *start_, *stop_, *statusButton_, *polishRun_, *polishCancel_, *polishHome_;
  QComboBox *mode_;
  QString activeMode_;
  QVector<QPushButton *> motionButtons_;
  QVector<QWidget *> graspWidgets_;
  QElapsedTimer statusAge_;
};
