from types import SimpleNamespace

import numpy as np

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
                           get_logger=lambda: SimpleNamespace(info=lambda _message: None))

    def apply_classes():
        updates.append(node.target_classes)
        return len(updates) > 1

    node._apply_world_classes = apply_classes
    for text in ('apple', ' apple,apple ', 'cup, apple', ' apple,cup ', 'cup, apple', 'all', ''):
        YoloGraspPerceptionNode._target_class_cb(node, SimpleNamespace(data=text))
    # The first real change fails to apply. Sending the same selection retries it.
    assert updates == [{'apple', 'cup'}, {'apple', 'cup'}, set()]
