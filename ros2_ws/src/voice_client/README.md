# DeepSeek 点击说话输入

面向 Jetson Orin NX / aarch64 / ROS 2 Humble / Python 3.10。
只使用已有 requests 和系统 arecord；诊断工具不需要 ROS。
ASR 按整段录音提交，不进行流式识别。

## 构建与启动（Jetson 的 bash）

在 Remote_ctrol 仓库根目录打开终端：

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select voice_client audio_player
source install/setup.bash
read -rsp 'DeepSeek API Key: ' DEEPSEEK_API_KEY; echo
export DEEPSEEK_API_KEY
ros2 run voice_client voice_client --ros-args -p device:=plughw:1,0 -p max_record_seconds:=60.0
```

桌面端 `desktop_ui/scripts/run.sh` 默认通过 `voice_deepseek.launch.py` 启动或复用语音识别、大脑和播放器，形成语音输入 → 大脑决策 → 语音回答的完整链路。启动器按 `/voice_client`、`/brain_node`、`/tts_node` 分别检测已有实例，只启动缺失组件；`start_voice`、`start_brain`、`start_speaker` launch 参数也可用于手动选择性启动。大脑模型和决策参数继续读取 `kybot_brain/config/brain.yaml`。

其他终端先 source `/opt/ros/humble/setup.bash` 和本工作区的 `install/setup.bash`。
已有的 `robot_common` 等 audio_player 依赖需要预先构建。

```bash
ros2 topic echo /voice/status
ros2 topic pub --once /voice/ptt std_msgs/msg/String "{data: 'start'}"
ros2 topic pub --once /voice/ptt std_msgs/msg/String "{data: 'stop'}"
# 单按钮每点击一次也可发送：
ros2 topic pub --once /voice/ptt std_msgs/msg/String "{data: 'toggle'}"
```

非空识别结果默认发布 `/brain_text`。`publish_to_brain:=false` 只显示结果。
`/voice/status` 为 JSON，包含 state、text、detail；状态包括 idle、recording、uploading、text、error。
保留最后一条状态，避免识别结果或错误刚显示就被 idle 覆盖。
录音/收尾/上传均在工作线程；忙时忽略 start，未录音时 stop 会给出明确提示。
关闭节点时停止录音，不提交新识别；已开始的 HTTP 请求不能续传或恢复。

## 参数

| 参数 | 默认值 / 说明 |
| --- | --- |
| api_key | 空；优先级最高 |
| api_key_file | 空；读取 UTF-8 文本后去掉首尾空白，次优先；路径错误明确报错 |
| api_base | https://api.deepseek.com；也接受以 /v1 结尾的地址 |
| device | plughw:1,0 |
| max_record_seconds | 60.0；正数，超过 110 自动限制为 110 |
| request_timeout_sec | 90.0；正数且不超过 600，HTTP 连接超时最多 10 秒 |
| publish_to_brain | true |

密钥顺序：参数 api_key → api_key_file 内容 → DEEPSEEK_API_KEY。
空文件会继续读环境变量；文件不可读会明确报错。每次录音前重新读取文件/环境变量。
没有密钥仍可启动，但每次 start 都报 error 且不会打开麦克风。
录制 16 kHz、16 位、单声道 WAV；SIGINT 正常收尾后才校验/上传。
录音进程异常卡住时会放弃本次录音；不会使用 SIGKILL，也不会上传该异常录音。
上传前检查完整音频大小 ≤8 MiB、时长 ≤120 秒、PCM 格式及实际数据长度。

## DeepSeek TTS（沿用现有播放器）

在已导出 DEEPSEEK_API_KEY 且没有其他 tts_node 实例占用播放器的终端：

```bash
ros2 run audio_player tts_node --ros-args -p tts_backend:=deepseek -p deepseek_voice_id:=stella
ros2 topic pub --once /tts_say std_msgs/msg/String "{data: '开始巡检'}"
```

默认 tts_backend=edge，原 edge → espeak-ng 链和固定 WAV 提示音路径不变。
DeepSeek 支持 deepseek_voice_id=stella/tide，密钥顺序为 deepseek_api_key →
deepseek_api_key_file → DEEPSEEK_API_KEY。失败自动继续 edge → espeak-ng。
音频先完整下载到唯一临时文件，验证 HTTP 传输及 WAV 长度后原子写入独立缓存，
再由现有 ffplay 流程播放。断流/截断不进入缓存；不尝试中断续传或调整语速。
若系统已有启动器运行 tts_node，需在原启动器参数中选择 deepseek，避免新实例进入 standby。

## 不依赖 ROS 的现场诊断

在仓库根目录：

```bash
python3 ros2_ws/src/voice_client/scripts/voice_selftest.py --list-devices
python3 ros2_ws/src/voice_client/scripts/voice_selftest.py --record 3 --device plughw:1,0
python3 ros2_ws/src/voice_client/scripts/voice_selftest.py --asr /tmp/sample.wav
```

录音诊断只录音并输出归一化 RMS / dBFS，不调用 API；临时音频自动删除。
ASR 诊断使用相同密钥规则、文件检查和错误提示；可选 --api-key-file /安全路径/key。
安装后也可 `ros2 run voice_client voice_selftest --list-devices`。

## 本地纯 Python 测试

```bash
python3 -m pytest -q ros2_ws/src/voice_client/test
```

测试覆盖 WAV 边界、密钥顺序、ASR 解析/错误、PTT 生命周期、SIGINT、TTS 截断与回退。
TTS 测试只从现有文件加载纯函数和合成方法，不导入 rclpy，不启动节点。
