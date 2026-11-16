"""GPU 推理实测探针：确认检测真的跑在 CUDA 上，且延迟可接受。

    source install/setup.bash
    python3 ros2_ws/src/detector_node/scripts/gpu_probe.py

对四个模型各做一次真实推理，打印 ONNX Runtime 实际使用的 provider 和耗时。
如果 provider 里没有 CUDAExecutionProvider，说明退化到了 CPU —— 在这个列表里
出现 CPU 就是失败（NX 的 CPU 扛不住 1Hz 三路识别）。
"""
import time
from pathlib import Path

import numpy as np

from detector_node.detection_pipeline import (LpdYunetGpu, PlateTextGpu,
                                              YoloGpu, YunetGpu)


def model_dir():
    for base in Path('/home/nvidia/Remote_ctrol/ros2_ws/install').glob(
            'detector_node/share/detector_node/models'):
        return base
    return Path('/home/nvidia/Remote_ctrol/ros2_ws/src/detector_node/models')


MODELS = [
    ('yolo26n (人体)', YoloGpu, 'yolo26n.onnx'),
    ('yunet (人脸)', YunetGpu, 'face_detection_yunet.onnx'),
    ('lpd_yunet (车牌检测)', LpdYunetGpu,
     'license_plate_detection_lpd_yunet_2023mar_dynamic.onnx'),
    ('hyperlpr3 (车牌识别)', PlateTextGpu, 'plate_recognition_hyperlpr3.onnx'),
]


def main():
    directory = model_dir()
    print('models:', directory)
    frame = np.random.randint(0, 255, (720, 1280, 3), dtype=np.uint8)

    failures = 0
    for title, cls, filename in MODELS:
        path = directory / filename
        if not path.exists():
            print('%-24s 模型缺失: %s' % (title, path))
            failures += 1
            continue
        try:
            model = cls(path)
        except Exception as exc:                    # noqa: BLE001
            print('%-24s 加载失败: %s' % (title, exc))
            failures += 1
            continue

        session = getattr(model, 'session', None)
        providers = session.get_providers() if session is not None else ['(no session)']

        # 首次推理含显存分配, 第二次才是稳定延迟
        model(frame)
        started = time.perf_counter()
        model(frame)
        elapsed = (time.perf_counter() - started) * 1000.0

        on_cuda = 'CUDAExecutionProvider' in providers
        if not on_cuda:
            failures += 1
        print('%-24s %-6.1f ms  providers=%s' % (title, elapsed, providers))

    print('\n结论: %s' % ('全部在 CUDA 上' if failures == 0
                          else '%d 项未走 CUDA 或失败' % failures))
    return 0 if failures == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
