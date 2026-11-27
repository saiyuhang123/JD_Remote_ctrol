#include "ui/arm_panel.h"
#include "adapters/ros_adapter.h"
#include <QGroupBox>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalSpy>
#include <QTest>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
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
    QVERIFY(!panel.findChild<QPushButton *>("polishSimulate")->isEnabled());
    QVERIFY(!panel.findChild<QPushButton *>("polishToolOn")->isEnabled());
    QVERIFY(!panel.findChild<QPushButton *>("polishToolOff")->isEnabled());
    auto *stop = panel.findChild<QPushButton *>("armStop");
    auto *emergency = panel.findChild<QPushButton *>("armEmergencyStop");
    QVERIFY(stop->styleSheet().contains("#facc15"));
    QVERIFY(emergency->styleSheet().contains("#c93434"));
    QVERIFY(!emergency->isEnabled());
  }

  void armEmergencyStopIsIndependentOfToolAndBase() {
    using Trigger = std_srvs::srv::Trigger;
    using Bool = std_msgs::msg::Bool;
    auto node = rclcpp::Node::make_shared("arm_stop_fixture");
    auto stopState = node->create_publisher<Bool>("/elite_arm/emergency_stopped",
                                                rclcpp::QoS(1).transient_local());
    int armStops = 0, chassisStops = 0;
    auto baseStop = node->create_subscription<Bool>("/emergency_stop", 10,
      [&](const Bool &) { ++chassisStops; });
    auto emergencyService = node->create_service<Trigger>("/elite_arm/emergency_stop",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++armStops;
        stopState->publish(Bool().set__data(true));
        response->success = true;
        response->message = "机械臂控制器已确认停止任务";
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const QString root = DESKTOP_UI_SOURCE_DIR;
    auto config = DesktopConfig::load(root + "/config/desktop.json", root, root);
    RosAdapter ros(config);
    ArmPanel panel(config, &ros, false);
    auto *emergency = panel.findChild<QPushButton *>("armEmergencyStop");
    auto *status = panel.findChild<QLabel *>("armEmergencyStopStatus");
    QVERIFY(emergency->isEnabled());
    QTRY_VERIFY_WITH_TIMEOUT(stopState->get_subscription_count() > 0, 3000);
    emergency->click();
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return armStops; })(), 1, 3000);
    QTRY_VERIFY(ros.armEmergencyStopped());
    QTRY_COMPARE(status->text(), QString("机械臂控制器已确认停止任务"));
    QCOMPARE(chassisStops, 0);
  }

  void robotStatusSelectsOnlyOneControlPanel() {
    using Trigger = std_srvs::srv::Trigger;
    using SetBool = std_srvs::srv::SetBool;
    auto node = rclcpp::Node::make_shared("arm_panel_fixture");
    auto perception = rclcpp::Node::make_shared("yolo_grasp_perception_node");
    perception->declare_parameter<std::string>("placement_class", "bottle");
    auto publisher = node->create_publisher<std_msgs::msg::String>("/kybot_grasp/status", 10);
    int graspCalls = 0, placeCalls = 0, polishCalls = 0, simulationCalls = 0;
    auto graspService = node->create_service<Trigger>("/yolo_grasp/grasp_hold",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++graspCalls;
        response->success = true;
        response->message = "抓取测试已完成";
      });
    auto placeService = node->create_service<Trigger>("/yolo_grasp/place",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++placeCalls;
        response->success = true;
        response->message = "放置测试已完成";
      });
    auto polishService = node->create_service<Trigger>("/elite_polish/run",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++polishCalls;
        response->success = true;
        response->message = "打磨测试已完成";
      });
    auto simulationService = node->create_service<Trigger>("/elite_polish/simulate",
      [&](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        ++simulationCalls;
        response->success = true;
        response->message = "模拟打磨已完成";
      });
    QList<bool> toolSwitches;
    auto toolSwitchService = node->create_service<SetBool>("/elite_polish/set_tool_enabled",
      [&](const SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr response) {
        toolSwitches << request->data;
        response->success = true;
        response->message = request->data ? "已确认打磨头输出开启" : "已确认打磨头输出关闭";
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
    for (const auto &pose : QStringList{"home", "observation"}) {
      const auto path = QString("/elite_polish/save_%1").arg(pose);
      poseServices.push_back(node->create_service<Trigger>(path.toStdString(),
        [&, pose](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          poseCalls << "polish/" + pose;
          response->success = true;
          response->message = (pose + " 已保存").toStdString();
        }));
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(perception);
    const QString root = DESKTOP_UI_SOURCE_DIR;
    const auto config = DesktopConfig::load(root + "/config/desktop.json", root, root);
    RosAdapter ros(config);
    ArmPanel panel(config, &ros, false);
    auto *selection = panel.findChild<QLabel *>("armSelectedEndEffector");
    auto *status = panel.findChild<QLabel *>("armEndEffectorStatus");
    auto *graspControls = panel.findChild<QWidget *>("armGripperControls");
    auto *polishControls = panel.findChild<QWidget *>("armPolishControls");
    auto *grasp = panel.findChild<QPushButton *>("armCommandgrasp_hold");
    auto *place = panel.findChild<QPushButton *>("armCommandplace");
    auto *placementClass = panel.findChild<QLineEdit *>("armPlacementClass");
    auto *applyPlacement = panel.findChild<QPushButton *>("armSetPlacementClass");
    auto *polish = panel.findChild<QPushButton *>("polishRun");
    auto *simulate = panel.findChild<QPushButton *>("polishSimulate");
    auto *toolOn = panel.findChild<QPushButton *>("polishToolOn");
    auto *toolOff = panel.findChild<QPushButton *>("polishToolOff");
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
    QVERIFY(!polish->isEnabled() && !simulate->isEnabled() &&
            !saveHome->isEnabled() && !saveHome2->isEnabled());
    QVERIFY(!toolOn->isEnabled() && toolOff->isEnabled());
    panel.setControlEnabled(true);
    publish("polish", {}, true, "已选择打磨头");
    QTRY_VERIFY(polish->isEnabled());
    polish->click();
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return polishCalls; })(), 1, 3000);
    QTRY_COMPARE(status->text(), QString("打磨测试已完成"));
    QVERIFY(simulate->isEnabled());
    simulate->click();
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return simulationCalls; })(), 1, 3000);
    QTRY_COMPARE(status->text(), QString("模拟打磨已完成"));
    QCOMPARE(polishCalls, 1);
    QVERIFY(toolOn->isEnabled() && toolOff->isEnabled());
    toolOn->click();
    QVERIFY(!toolOn->isEnabled() && toolOff->isEnabled());
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return toolSwitches.size(); })(), 1, 3000);
    QTRY_COMPARE(status->text(), QString("已确认打磨头输出开启"));
    panel.setControlEnabled(false);
    QVERIFY(!toolOn->isEnabled() && toolOff->isEnabled());
    toolOff->click();
    QVERIFY(!toolOff->isEnabled());
    QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return toolSwitches.size(); })(), 2, 3000);
    QTRY_COMPARE(status->text(), QString("已确认打磨头输出关闭"));
    QCOMPARE(toolSwitches, (QList<bool>{true, false}));
    QVERIFY(!poseSettings->isHidden());
    QCOMPARE(poseSettings->title(), QString("打磨头位姿设置"));
    QCOMPARE(saveHome->text(), QString("保存当前为打磨 Home"));
    QCOMPARE(saveHome2->text(), QString("保存当前为打磨观察位"));
    panel.setControlEnabled(false);
    QVERIFY(!saveHome->isEnabled() && !saveHome2->isEnabled());
    QVERIFY(!simulate->isEnabled());
    panel.setControlEnabled(true);
    for (auto *button : {saveHome, saveHome2}) {
      QVERIFY(button->isEnabled());
      const QString pose = button == saveHome ? "home" : "observation";
      button->click();
      QVERIFY(!saveHome->isEnabled() && !saveHome2->isEnabled());
      QTRY_VERIFY_WITH_TIMEOUT(([&] { executor.spin_some(); return poseCalls.contains("polish/" + pose); })(), 3000);
      QTRY_COMPARE(poseStatus->text(), pose + " 已保存");
    }

    for (const auto &tool : tools) {
      const QString name = tool == "linkerhand" ? "灵巧手" : tool == "soft_touch" ? "柔触三指气爪" : "二指夹爪";
      publish(tool, QJsonArray{tool}, true, "检测完成");
      QTRY_COMPARE(selection->text(), "当前末端：" + name);
      const auto previousClass = QString::fromStdString(perception->get_parameter("placement_class").as_string());
      QTRY_COMPARE(([&] { executor.spin_some(); return placementClass->text(); })(), previousClass);
      placementClass->setText(" CUP ");
      applyPlacement->click();
      QTRY_COMPARE(([&] { executor.spin_some(); return status->text(); })(), QString("放置参照物已应用：cup"));
      QCOMPARE(QString::fromStdString(perception->get_parameter("placement_class").as_string()), QString("cup"));
      QVERIFY(!graspControls->isHidden() && polishControls->isHidden());
      QVERIFY(grasp->isEnabled() && !polish->isEnabled());
      QVERIFY(place->isEnabled());
      QVERIFY(!simulate->isEnabled());
      QVERIFY(!toolOn->isEnabled() && !toolOff->isEnabled());
      QCOMPARE(poseSettings->title(), name + "位姿设置");
      QVERIFY(saveHome->isEnabled() && saveHome2->isEnabled());
      for (auto *button : {saveHome, saveHome2}) {
        const QString pose = button == saveHome ? "home" : "home2";
        button->click();
        QTRY_VERIFY_WITH_TIMEOUT(([&] { executor.spin_some(); return poseCalls.contains(tool + "/" + pose); })(), 3000);
        QTRY_COMPARE(poseStatus->text(), tool + " " + pose + " 已保存");
      }
      const int expected = placeCalls + 1;
      place->click();
      QTRY_COMPARE_WITH_TIMEOUT(([&] { executor.spin_some(); return placeCalls; })(), expected, 3000);
      QTRY_COMPARE(status->text(), QString("放置测试已完成"));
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
    QVERIFY(poseSettings->isHidden());

    publish("two_finger", {"two_finger"}, true, "检测完成");
    QTRY_VERIFY(grasp->isEnabled());
    QTRY_VERIFY_WITH_TIMEOUT(!grasp->isEnabled(), 4500);
    QCOMPARE(status->text(), QString("末端管理器状态已超时"));
  }
};
QTEST_MAIN(ArmPanelTest)
#include "arm_panel_test.moc"
