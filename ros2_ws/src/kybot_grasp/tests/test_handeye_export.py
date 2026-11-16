import json

import numpy as np
import yaml

from kybot_grasp.handeye_export import export_calibration


def test_handeye_export_matches_grasp_json(tmp_path):
    source = tmp_path / 'elite.calib'
    output = tmp_path / 'hand_eye_result.json'
    source.write_text(yaml.safe_dump({'transform': {
        'translation': {'x': 0.1, 'y': -0.2, 'z': 0.3},
        'rotation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
    }}), encoding='utf-8')
    export_calibration(str(source), str(output))
    result = json.loads(output.read_text(encoding='utf-8'))
    np.testing.assert_allclose(result['R_cam2tool'], np.eye(3))
    assert result['t_cam2tool'] == [[0.1], [-0.2], [0.3]]
