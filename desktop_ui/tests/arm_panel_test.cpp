#include "ui/arm_panel.h"
#include "adapters/ros_adapter.h"
#include <QGroupBox>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QPushButton>
#include <QSignalSpy>
#include <QTest>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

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
    QVERIFY(!panel.findChild<QPushButton *>("armSaveHome")->isEnabled());
    panel.setControlEnabled(true);
    QVERIFY(!panel.findChild<QPushButton *>("armCommandgrasp")->isEnabled());
    QVERIFY(panel.findChild<QWidget *>("armGripperControls")->isHidden());
    QVERIFY(panel.findChild<QWidget *>("armPolishControls")->isHidden());
    QVERIFY(!panel.findChild<QPushButton *>("polishRun")->isEnabled());
  }

  void robotStatusSelectsOnlyOneControlPanel() {
    using Trigger = std_srvs::srv::Trigger;
    auto node = rclcpp::Node::make_shared("arm_panel_fixture");
    auto publisher = node->create_publisher<std_msgs::msg::String>("/kybot_grasp/status", 10);
    int graspCalls = 0, polishCalls = 0;
    auto graspService = node->create_service<Trigger>("/yolo_grasp/grasp_hold",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++graspCalls;
        response->success = true;
        response->message = "抓取测试已完成";
      });
    auto polishService = node->create_service<Trigger>("/elite_polish/run",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++polishCalls;
        response->success = true;
        response->message = "打磨测试已完成";
      });
    const QStringList tools{"linkerhand", "soft_touch", "two_finger"};
    QStringList poseCalls;
    std::vector<rclcpp::Service<Trigger>::SharedPtr> poseServices;
    for (const auto &tool : tools) {
      for (const auto &pose : QStringList{"home", "home2"}) {
        const auto path = QString("/yolo_grasp/%1/save_%2").arg(tool, pose);
        poseServices.push_back(node->create_service<Trigger>(path.toStdString(),
          [&, tool, pose](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            poseCalls << tool + "/" + pose;
            response->success = true;
            response->message = (tool + " " + pose + " 已保存").toStdString();
          }));
      }
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const QString root = DESKTOP_UI_SOURCE_DIR;
    const auto config = DesktopConfig::load(root + "/config/desktop.json", root, root);
    RosAdapter ros(config);
    ArmPanel panel(config, &ros, false);
    auto *selection = panel.findChild<QLabel *>("armSelectedEndEffector");
    auto *status = panel.findChild<QLabel *>("armEndEffectorStatus");
    auto *graspControls = panel.findChild<QWidget *>("armGripperControls");
    auto *polishControls = panel.findChild<QWidget *>("armPolishControls");
    auto *grasp = panel.findChild<QPushButton *>("armCommandgrasp_hold");
    auto *polish = panel.findChild<QPushButton *>("polishRun");
    auto *poseSettings = panel.findChild<QGroupBox *>("armPoseSettings");
    auto *saveHome = panel.findChild<QPushButton *>("armSaveHome");
    auto *saveHome2 = panel.findChild<QPushButton *>("armSaveHome2");
    auto *poseStatus = panel.findChild<QLabel *>("armPoseSaveStatus");
    QCOMPARE(selection->text(), QString("当前末端：未检测"));
    QTRY_VERIFY_WITH_TIMEOUT(publisher->get_subscription_count() > 0, 3000);

    auto publish = [&](const QString &mode, const QJsonArray &detected, bool ready, const QString &detail) {
      std_msgs::msg::String message;
      const QJsonObject value{{"selected", mode}, {"detected_grippers", detected},
                              {"ready", ready}, {"message", detail}};
      message.data = QJsonDocument(value).toJson(QJsonDocument::Compact).toStdString();
      publisher->publish(message);
    };
    publish("", {}, false, "正在检测");
    QTRY_COMPARE(status->text(), QString("正在检测"));
    QVERIFY(graspControls->isHidden() && polishControls->isHidden());

    publish("polish", {}, false, "已选择打磨头");
    QTRY_COMPARE(selection->text(), QString("当前末端：打磨头"));
    QVERIFY(!polishControls->isHidden() && graspControls->isHidden());
    QVERIFY(!polish->isEnabled() && !saveHome->isEnabled() && !saveHome2->isEnabled());
    panel.setControlEnabled(true);
    publish("polish", {}, true, "已选择打磨头");
    QTRY_VERIFY(polish->isEnabled());
    polish->click();
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return polishCalls; })(), 1, 3000);
    QTRY_COMPARE(status->text(), QString("打磨测试已完成"));

    for (const auto &tool : tools) {
      const QString name = tool == "linkerhand" ? "灵巧手" : tool == "soft_touch" ? "柔触三指气爪" : "二指夹爪";
      publish(tool, QJsonArray{tool}, true, "检测完成");
      QTRY_COMPARE(selection->text(), "当前末端：" + name);
      QVERIFY(!graspControls->isHidden() && polishControls->isHidden());
      QVERIFY(grasp->isEnabled() && !polish->isEnabled());
      QCOMPARE(poseSettings->title(), name + "位姿设置");
      QVERIFY(saveHome->isEnabled() && saveHome2->isEnabled());
      for (auto *button : {saveHome, saveHome2}) {
        const QString pose = button == saveHome ? "home" : "home2";
        button->click();
        QTRY_VERIFY_WITH_TIMEOUT(([&] { executor.spin_some(); return poseCalls.contains(tool + "/" + pose); })(), 3000);
        QTRY_COMPARE(poseStatus->text(), tool + " " + pose + " 已保存");
      }
    }
    grasp->click();
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return graspCalls; })(), 1, 3000);
    QTRY_COMPARE(status->text(), QString("抓取测试已完成"));

    QSignalSpy lateReply(&ros, &RosAdapter::requestFinished);
    grasp->click();
    publish("", {"linkerhand", "two_finger"}, false, "检测冲突");
    QTRY_COMPARE(selection->text(), QString("当前末端：检测冲突"));
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return graspCalls; })(), 2, 3000);
    QTRY_COMPARE(lateReply.count(), 1);
    QVERIFY(status->text().contains("灵巧手、二指夹爪"));
    QVERIFY(graspControls->isHidden() && polishControls->isHidden());
    QVERIFY(!grasp->isEnabled() && !polish->isEnabled());
    QVERIFY(!saveHome->isEnabled() && !saveHome2->isEnabled());

    publish("two_finger", {"two_finger"}, true, "检测完成");
    QTRY_VERIFY(grasp->isEnabled());
    QTRY_VERIFY_WITH_TIMEOUT(!grasp->isEnabled(), 4500);
    QCOMPARE(status->text(), QString("末端管理器状态已超时"));
  }
};
QTEST_MAIN(ArmPanelTest)
#include "arm_panel_test.moc"
