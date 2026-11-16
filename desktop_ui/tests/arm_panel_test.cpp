#include "ui/arm_panel.h"
#include "adapters/ros_adapter.h"
#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QTest>
#include <rclcpp/rclcpp.hpp>

class ArmPanelTest : public QObject {
  Q_OBJECT
private slots:
  void initTestCase() { rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None); }
  void cleanupTestCase() { rclcpp::shutdown(); }
  void offlinePanelCannotStartOrMoveArm() {
    const QString root = DESKTOP_UI_SOURCE_DIR;
    auto config = DesktopConfig::load(root + "/config/desktop.json", root, root);
    RosAdapter ros(config);
    ArmPanel panel(config, &ros, true);
    QVERIFY(!panel.findChild<QPushButton *>("armStart")->isEnabled());
    QVERIFY(!panel.findChild<QPushButton *>("armCommandgrasp")->isEnabled());
    panel.setControlEnabled(true);
    QVERIFY(!panel.findChild<QPushButton *>("armCommandgrasp")->isEnabled());
    auto *mode = panel.findChild<QComboBox *>("armEndEffectorMode");
    QVERIFY(mode);
    mode->setCurrentIndex(mode->findData("polish"));
    QVERIFY(!panel.findChild<QPushButton *>("polishRun")->isHidden());
    QVERIFY(panel.findChild<QPushButton *>("armCommandgrasp")->isHidden());
    QVERIFY(!panel.findChild<QPushButton *>("polishRun")->isEnabled());
  }
};
QTEST_MAIN(ArmPanelTest)
#include "arm_panel_test.moc"
