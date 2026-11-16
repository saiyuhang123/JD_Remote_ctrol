import argparse
import json
import os

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation


def export_calibration(calibration_path, output_path):
    with open(calibration_path, encoding='utf-8') as stream:
        calibration = yaml.safe_load(stream)
    transform = calibration['transform']
    translation = transform['translation']
    rotation = transform['rotation']
    quaternion = [rotation[axis] for axis in ('x', 'y', 'z', 'w')]
    if not np.isclose(np.linalg.norm(quaternion), 1.0, atol=1e-6):
        raise ValueError('标定结果的四元数无效')
    result = {
        'R_cam2tool': Rotation.from_quat(quaternion).as_matrix().tolist(),
        't_cam2tool': [[translation[axis]] for axis in ('x', 'y', 'z')],
    }
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    temporary = output_path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as stream:
        json.dump(result, stream, indent=4)
        stream.write('\n')
    os.replace(temporary, output_path)
    return result


def main():
    parser = argparse.ArgumentParser(description='将 easy_handeye2 结果转换为抓取程序使用的 JSON')
    parser.add_argument('--input', default=os.path.expanduser(
        '~/.ros2/easy_handeye2/calibrations/elite_cs66_handeye.calib'))
    parser.add_argument('--output', default=os.path.join(
        get_package_share_directory('kybot_grasp'), 'config', 'hand_eye_result.json'))
    args = parser.parse_args()
    result = export_calibration(args.input, args.output)
    print('已更新抓取手眼标定：' + args.output)
    print('t_cam2tool = ' + str(result['t_cam2tool']))


if __name__ == '__main__':
    main()
