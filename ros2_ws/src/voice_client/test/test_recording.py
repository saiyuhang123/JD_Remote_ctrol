from pathlib import Path
import signal
import subprocess
import threading
from types import SimpleNamespace

import pytest

from voice_client.recording import PttController, record_wav


def controller(status, texts, key=lambda: 'key', recorder=None, transcriber=None):
    return PttController(
        device='test-device', max_seconds=60, key_provider=key,
        api_base='https://api.deepseek.com', timeout=90,
        status=lambda *value: status.append(value), publish_text=texts.append,
        recorder=recorder or (lambda *args: None),
        transcriber=transcriber or (lambda *args: SimpleNamespace(text='巡检')),
    )


def test_missing_key_reports_error_before_every_recording():
    status, texts = [], []
    def forbidden(*args):
        pytest.fail('Microphone must not open without a key')
    client = controller(status, texts, key=lambda: '', recorder=forbidden)
    for _ in range(2):
        client.command('start')
        client._thread.join(1)
    assert len(status) == 2 and all(item[0] == 'error' for item in status)
    assert all('缺少 DeepSeek API Key' in item[2] for item in status)
    assert not texts
    client.close()


def test_duplicate_start_stop_toggle_and_temp_cleanup():
    status, texts, paths = [], [], []
    ready = threading.Event()
    def recorder(path, device, seconds, stop, on_started):
        paths.append(path)
        assert device == 'test-device' and seconds == 60
        on_started()
        ready.set()
        assert stop.wait(2)
    client = controller(status, texts, recorder=recorder)
    client.command('stop')
    assert '没有在录音' in status[-1][2]
    client.command('toggle')
    assert ready.wait(1)
    first = client._thread
    client.command('start')
    assert client._thread is first
    client.command('toggle')
    first.join(2)
    assert not first.is_alive() and len(paths) == 1
    assert [item[0] for item in status] == ['idle', 'recording', 'uploading', 'text']
    assert texts == ['巡检'] and not Path(paths[0]).exists()
    client.close()


def test_upload_failure_is_error_and_empty_text_is_not_published():
    status, texts = [], []
    def fail(*args):
        raise ValueError('识别服务繁忙（HTTP 503）')
    client = controller(status, texts, transcriber=fail)
    client.command('start')
    client._thread.join(1)
    assert status[-1][0] == 'error' and '503' in status[-1][2]
    client.transcriber = lambda *args: SimpleNamespace(text='')
    client.command('start')
    client._thread.join(1)
    assert status[-1][0] == 'text' and '为空' in status[-1][2] and not texts
    client.close()


def test_close_stops_recording_without_upload():
    ready, status, texts = threading.Event(), [], []
    def recorder(path, device, seconds, stop, on_started):
        on_started()
        ready.set()
        assert stop.wait(2)
    def forbidden(*args):
        pytest.fail('No upload during shutdown')
    client = controller(status, texts, recorder=recorder, transcriber=forbidden)
    client.command('start')
    assert ready.wait(1)
    client.close()
    assert not client._thread.is_alive() and not texts


@pytest.mark.parametrize('manual_stop', [False, True])
def test_recorder_auto_or_manual_stop_uses_sigint(monkeypatch, tmp_path, manual_stop):
    seen = {}
    class Process:
        returncode = None
        def __init__(self, args, **kwargs):
            seen['args'] = args
        def poll(self):
            return self.returncode
        def send_signal(self, sig):
            seen['signal'] = sig
        def wait(self, timeout):
            self.returncode = 0
        def terminate(self):
            pytest.fail('A healthy recorder should finish via SIGINT')
    monkeypatch.setattr('voice_client.recording.subprocess.Popen', Process)
    stop = threading.Event()
    if manual_stop:
        stop.set()
    path = tmp_path / 'recording.wav'
    record_wav(path, 'plughw:1,0', .01, stop)
    assert seen['signal'] == signal.SIGINT
    assert seen['args'] == ['arecord', '-D', 'plughw:1,0', '-f', 'S16_LE',
                            '-r', '16000', '-c', '1', '-t', 'wav', str(path)]


def test_early_recorder_exit_includes_device_error(monkeypatch, tmp_path):
    def popen(args, **kwargs):
        kwargs['stderr'].write(b'Unknown PCM plughw:1,0')
        return SimpleNamespace(poll=lambda: 1)
    monkeypatch.setattr('voice_client.recording.subprocess.Popen', popen)
    with pytest.raises(RuntimeError, match='Unknown PCM'):
        record_wav(tmp_path / 'bad.wav', 'plughw:1,0', 1, threading.Event())
