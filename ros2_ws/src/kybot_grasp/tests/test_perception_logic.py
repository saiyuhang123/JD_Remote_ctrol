from types import SimpleNamespace

import numpy as np
import pytest

from kybot_grasp.perception_logic import (
    DepthFreshness, PoseConsistencyGate, project_depth, sample_depth)


def test_linkerhand_uses_center_patch_median():
    depth = np.full((20, 20), 2000, dtype=np.uint16)
    depth[8:13, 8:13] = 1000
    sample = sample_depth(depth, [5, 5, 15, 15], 'linkerhand')
    assert sample.raw_depth == 1000
    point = project_depth(sample, 100.0, 100.0, 10.0, 10.0)
    np.testing.assert_allclose(point, [0.0, 0.0, 0.25, 1.0])


def test_two_finger_ignores_invalid_depth_and_uses_foreground_surface():
    depth = np.zeros((30, 30), dtype=np.uint16)
    depth[10:25, 10:25] = 2000
    depth[15:22, 15:22] = 1200
    sample = sample_depth(depth, [8, 8, 26, 26], 'two_finger')
    assert sample.raw_depth == 1200
    assert sample_depth(np.zeros((20, 20), dtype=np.uint16),
                        [2, 2, 18, 18], 'two_finger') is None


def test_consistency_gate_waits_then_accepts_stable_position():
    gate = PoseConsistencyGate(clock=lambda: 1.0)
    assert gate.evaluate([1.0, 2.0, 3.0], 'apple') is None
    assert gate.evaluate([1.001, 2.0, 3.0], 'apple') is None
    result = gate.evaluate([1.002, 2.0, 3.0], 'apple')
    np.testing.assert_allclose(result, [1.002, 2.0, 3.0])


def test_class_change_resets_consistency_window():
    gate = PoseConsistencyGate()
    gate.evaluate([1.0, 2.0, 3.0], 'apple')
    gate.evaluate([1.0, 2.0, 3.0], 'apple')
    assert gate.evaluate([4.0, 5.0, 6.0], 'bottle') is None
    assert gate.class_name == 'bottle'
    assert len(gate.positions) == 1


def test_depth_freshness_rejects_old_and_misordered_frames():
    freshness = DepthFreshness('two_finger')
    freshness.enable(100)
    assert not freshness.accept(100, 90)
    assert not freshness.accept(101, 102)
    assert freshness.accept(102, 101)
    assert freshness.rejected_old == 1
    assert freshness.rejected_before_color == 1


def test_repeated_target_class_reuses_applied_world_prompts():
    from kybot_grasp.yolo_grasp_perception import YoloGraspPerceptionNode

    updates = []
    node = SimpleNamespace(target_classes={'apple'}, _world_classes_applied=True,
                           _placement_after_ns=None,
                           get_logger=lambda: SimpleNamespace(info=lambda _message: None))

    def apply_classes():
        updates.append(node.target_classes)
        return len(updates) > 1

    node._apply_world_classes = apply_classes
    for text in ('apple', ' apple,apple ', 'cup, apple', ' apple,cup ', 'cup, apple', 'all', ''):
        YoloGraspPerceptionNode._target_class_cb(node, SimpleNamespace(data=text))
    # The first real change fails to apply. Sending the same selection retries it.
    assert updates == [{'apple', 'cup'}, {'apple', 'cup'}, set()]


@pytest.mark.parametrize('label', ['bottle', 'cup'])
def test_placement_uses_fresh_configured_class_and_camera_left(label):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import Image
    from kybot_grasp.yolo_grasp_perception import YoloGraspPerceptionNode

    class Model:
        names = {0: 'apple', 1: label}

        def __call__(self, *_args, **_kwargs):
            boxes = []
            for class_id, bounds in [(0, [1, 1, 10, 10]), (1, [4, 4, 16, 16])]:
                coords = SimpleNamespace(numpy=lambda bounds=bounds: np.array(bounds))
                boxes.append(SimpleNamespace(cls=[class_id], conf=[0.9],
                                             xyxy=[SimpleNamespace(cpu=lambda coords=coords: coords)]))
            return [SimpleNamespace(boxes=boxes)]

    # Image +X points toward base -Z here, so a left offset adds 10 cm in base Z.
    tf = TransformStamped()
    tf.transform.rotation.y = tf.transform.rotation.w = np.sqrt(0.5)
    color = Image()
    color.header.stamp.sec = 11
    old_color = Image()
    old_color.header.stamp.sec = 9
    depth = Image()
    depth.header.stamp.sec = 11
    depth_pixels = np.full((22, 22), 2000, dtype=np.uint16)
    messages, prompts = [], []
    node = YoloGraspPerceptionNode.__new__(YoloGraspPerceptionNode)
    node.mode = 'two_finger'
    node.enabled = False
    node.target_classes = {'apple'}
    node._placement_after_ns = None
    node._world_classes_applied = True
    node.latest_depth = None
    node.depth_freshness = DepthFreshness(node.mode)
    node.consistency_gate = PoseConsistencyGate()
    node.get_clock = lambda: SimpleNamespace(now=lambda: rclpy.time.Time(seconds=10))
    placement_parameter = SimpleNamespace(name='placement_class', value=label)
    node.get_parameter = lambda _name: placement_parameter
    node.get_logger = lambda: SimpleNamespace(info=lambda _message: None)
    node._apply_world_classes = lambda: prompts.append(node._detection_classes()) or True
    node.yolo_model = Model()
    node.T_cam_to_tool = np.eye(4)
    node.tf_buffer = SimpleNamespace(lookup_transform=lambda *_args, **_kwargs: tf)
    node.bridge = SimpleNamespace(
        imgmsg_to_cv2=lambda msg, **_kwargs: (
            np.zeros((22, 22, 3), dtype=np.uint8) if msg is color else depth_pixels),
        cv2_to_imgmsg=lambda *_args, **_kwargs: None)
    node.annotated_img_pub = SimpleNamespace(publish=lambda _message: None)
    node.placement_pub = SimpleNamespace(publish=messages.append)
    intrinsics = SimpleNamespace(k=[100., 0., 10., 0., 100., 10., 0., 0., 1.])

    assert node._set_placement_enabled_cb(SimpleNamespace(data=True), SimpleNamespace()).success
    # Editing the configured class takes effect at the next observation.
    placement_parameter.value = 'vase'
    assert not node._depth_is_fresh(depth, old_color)
    assert not node._depth_is_fresh(old_color, color)
    assert node._depth_is_fresh(depth, color)
    node._target_class_cb(SimpleNamespace(data='book'))
    node.perception_callback(color, depth, intrinsics)
    assert len(messages) == 1
    msg = messages[0]
    assert msg.header.stamp == color.header.stamp
    assert msg.header.frame_id == 'cs66_base_link'
    sample = sample_depth(depth_pixels, [4, 4, 16, 16], node.mode)
    camera_point = project_depth(sample, 100., 100., 10., 10.)
    position = msg.pose.position
    np.testing.assert_allclose([position.x, position.y, position.z],
                               [camera_point[2], camera_point[1], .10 - camera_point[0]])
    assert node._set_placement_enabled_cb(SimpleNamespace(data=False), SimpleNamespace()).success
    assert not node._detection_enabled()
    assert prompts == [{label}, {'book'}]
    node._set_placement_enabled_cb(SimpleNamespace(data=True), SimpleNamespace())
    assert prompts[-1] == {'vase'}
    placement_parameter.value = '  '
    assert not node._validate_placement_class([placement_parameter]).successful


def test_linkerhand_falls_back_to_interior_roi_when_center_has_hole():
    depth = np.full((40, 40), 3000, dtype=np.uint16)
    # 物体位于 [8:32, 8:32]，前景深度 1600 (0.40m)，但正中心 7x7 全为空洞 0
    depth[8:32, 8:32] = 1600
    depth[16:25, 16:25] = 0
    sample = sample_depth(depth, [8, 8, 32, 32], 'linkerhand')
    assert sample is not None
    assert sample.raw_depth == 1600
    assert sample_depth(np.zeros((40, 40), dtype=np.uint16),
                        [8, 8, 32, 32], 'linkerhand') is None
