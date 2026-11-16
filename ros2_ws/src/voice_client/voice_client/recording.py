"""Microphone lifecycle and nonblocking PTT controller, without ROS imports."""
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

from .api import record_seconds, transcribe


def _finish_recorder(process):
    if process.poll() is not None:
        return
    try:
        process.send_signal(signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired as error:
        # A stuck recorder is discarded, never uploaded. No SIGKILL is used.
        process.terminate()
        process.wait(timeout=5)
        raise RuntimeError('arecord 未响应 SIGINT，本次录音已放弃') from error


def record_wav(path, device, seconds, stop_event, on_started=lambda: None):
    seconds = record_seconds(seconds)
    # A file avoids deadlocking on a full arecord stderr pipe.
    with tempfile.TemporaryFile() as errors:
        process = subprocess.Popen(
            ['arecord', '-D', device, '-f', 'S16_LE', '-r', '16000',
             '-c', '1', '-t', 'wav', str(path)],
            stdout=subprocess.DEVNULL, stderr=errors,
        )
        started = time.monotonic()
        try:
            on_started()
            while True:
                if process.poll() is not None:
                    errors.seek(0)
                    detail = errors.read()[-1000:].decode('utf-8', 'replace').strip()
                    raise RuntimeError('arecord 提前退出，请检查麦克风设备：' + detail)
                remaining = seconds - (time.monotonic() - started)
                if remaining <= 0 or stop_event.wait(min(0.05, remaining)):
                    break
            _finish_recorder(process)
            # arecord can return 1 after SIGINT despite a correctly finalized WAV.
            # validate_wav in transcribe (or selftest) verifies the actual recording.
        finally:
            if process.poll() is None:
                _finish_recorder(process)


class PttController:
    def __init__(self, *, device, max_seconds, key_provider, api_base, timeout,
                 status, publish_text, transcriber=transcribe, recorder=record_wav):
        self.device = device
        self.max_seconds = record_seconds(max_seconds)
        self.key_provider = key_provider
        self.api_base, self.timeout = api_base, timeout
        self.status, self.publish_text = status, publish_text
        self.transcriber, self.recorder = transcriber, recorder
        self._lock = threading.RLock()
        self._phase = 'idle'
        self._stop = threading.Event()
        self._closed = threading.Event()
        self._thread = None

    def command(self, command):
        command = command.strip().lower()
        with self._lock:
            if self._closed.is_set():
                return
            if command == 'toggle':
                command = 'stop' if self._phase != 'idle' else 'start'
            if command == 'start':
                if self._phase != 'idle':
                    return
                self._phase = 'recording'
                self._stop.clear()
                self._thread = threading.Thread(target=self._run, daemon=True)
                self._thread.start()
            elif command == 'stop':
                if self._phase == 'recording':
                    self._stop.set()
                elif self._phase == 'uploading':
                    self.status('uploading', '', '当前没有在录音，正在上传识别中')
                else:
                    self.status('idle', '', '当前没有在录音，stop 已忽略')
            else:
                self.status('error', '', '无效 PTT 指令，仅支持 start / stop / toggle')

    def _emit(self, state, text='', detail=''):
        if not self._closed.is_set():
            self.status(state, text, detail)

    def _run(self):
        try:
            key = self.key_provider()
            if not key:
                raise ValueError('缺少 DeepSeek API Key，请设置 api_key、api_key_file 或 DEEPSEEK_API_KEY')
            with tempfile.TemporaryDirectory(prefix='voice_ptt_') as directory:
                path = Path(directory) / 'recording.wav'
                self.recorder(path, self.device, self.max_seconds, self._stop,
                              lambda: self._emit('recording', detail='正在录音'))
                if self._closed.is_set():
                    return
                with self._lock:
                    self._phase = 'uploading'
                self._emit('uploading', detail='上传识别中')
                result = self.transcriber(path, key, self.api_base, self.timeout)
                if self._closed.is_set():
                    return
                if result.text:
                    self.publish_text(result.text)
                    self._emit('text', result.text, '识别结果')
                else:
                    self._emit('text', detail='识别结果为空，请重试或检查麦克风')
        except Exception as error:
            self._emit('error', detail=str(error))
        finally:
            with self._lock:
                self._phase = 'idle'

    def close(self):
        self._closed.set()
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=12)
