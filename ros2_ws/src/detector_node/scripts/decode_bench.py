"""解码路径对比：FFmpeg 软解(CPU) vs nvv4l2decoder(NVDEC)。

    python3 decode_bench.py /tmp/test.h264

对同一段 H.264 码流各解 N 帧，比较墙钟耗时、进程 CPU 时间和 GPU 占用。
OpenCV 必须带 GStreamer 支持（cv2.getBuildInformation() 里 GStreamer: YES）。

注意：文件源省掉了 RTSP depayload，所以这里比的是**解码本身**的成本差异；
真实 RTSP 还会多一层 rtspsrc 开销，那部分是 CPU，但通常远小于软解。
"""
import os
import sys
import time

import cv2


def gst_pipeline(path):
    """按容器选择 demuxer。NVDEC 只吃 4:2:0，测试源必须用 yuv420p 编码。"""
    demux = 'qtdemux' if path.lower().endswith(('.mp4', '.mov')) else 'h264parse'
    return (
        'filesrc location=%s ! %s ! h264parse ! nvv4l2decoder ! nvvidconv ! '
        'video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! appsink '
        'max-buffers=2 drop=true sync=false' % (path, demux))


def bench(opener, label, frames=150):
    started = time.perf_counter()
    cpu0 = os.times()
    cap = opener()
    got = 0
    while got < frames:
        ok, frame = cap.read()
        if not ok:
            break
        got += 1
    cpu1 = os.times()
    wall = time.perf_counter() - started
    cap.release()
    cpu = (cpu1.user - cpu0.user) + (cpu1.system - cpu0.system)
    shape = frame.shape if got else None
    print('%-12s frames=%-4d wall=%6.2fs  单帧=%5.1fms  CPU=%6.2fs  CPU/帧=%5.1fms  %s'
          % (label, got, wall, wall / max(got, 1) * 1000, cpu, cpu / max(got, 1) * 1000, shape))
    return cpu / max(got, 1) * 1000


def main(path):
    print('OpenCV', cv2.__version__)
    print('GStreamer:', 'YES' if 'GStreamer:                   YES' in cv2.getBuildInformation()
          else 'NO')

    soft = bench(lambda: cv2.VideoCapture(path), 'ffmpeg 软解')
    hard = bench(lambda: cv2.VideoCapture(gst_pipeline(path), cv2.CAP_GSTREAMER),
                 'NVDEC 硬解')

    if soft > 0:
        print('\n单帧 CPU 时间: %.1f ms → %.1f ms，降低 %.0f%%'
              % (soft, hard, (1 - hard / soft) * 100))
    return 0


if __name__ == '__main__':
    raise SystemExit(main(sys.argv[1] if len(sys.argv) > 1 else '/tmp/test.h264'))
