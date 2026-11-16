"""Load only the new pure helpers/synthesis methods, without importing ROS."""
import ast
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import wave

import pytest
import requests


@pytest.fixture
def tts():
    source = Path(__file__).resolve().parents[2] / 'audio_player/audio_player/tts_node.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    imports = {'hashlib', 'json', 'os', 'queue', 'subprocess', 'struct', 'tempfile',
               'threading', 'time', 'wave', 'pathlib', 'collections'}
    body = []
    for item in tree.body:
        if isinstance(item, ast.Import) and all(alias.name in imports for alias in item.names):
            body.append(item)
        elif isinstance(item, ast.ImportFrom) and item.module in imports:
            body.append(item)
        elif isinstance(item, ast.FunctionDef) and item.name in {
                '_deepseek_key', '_validate_deepseek_wav', '_download_deepseek_wav'}:
            body.append(item)
        elif isinstance(item, ast.ClassDef) and item.name == 'TtsNode':
            item.bases = []
            item.body = [method for method in item.body if isinstance(method, ast.FunctionDef)
                         and method.name in ('_synth', '_synth_deepseek')]
            body.append(item)
    namespace = {'__name__': 'pure_tts_test'}
    exec(compile(ast.fix_missing_locations(ast.Module(body=body, type_ignores=[])),
                 str(source), 'exec'), namespace)
    return SimpleNamespace(**namespace)


def wav_bytes():
    data = io.BytesIO()
    with wave.open(data, 'wb') as audio:
        audio.setnchannels(1)
        audio.setsampwidth(2)
        audio.setframerate(24000)
        audio.writeframes(b'\0' * 4800)
    return data.getvalue()


class Stream:
    status_code = 200
    def __init__(self, data, length=None, broken=False):
        self.data, self.broken = data, broken
        self.headers = {'Content-Type': 'audio/wav'}
        if length is not None:
            self.headers['Content-Length'] = str(length)
    def __enter__(self):
        return self
    def __exit__(self, *args):
        pass
    def iter_content(self, chunk_size):
        yield self.data[:20]
        if self.broken:
            raise requests.exceptions.ChunkedEncodingError('broken chunk stream')
        yield self.data[20:]


@pytest.mark.parametrize('mode', ['complete', 'truncated', 'wrong_length', 'broken_chunks'])
def test_whole_tts_response_required_before_accepting(tts, tmp_path, mode):
    data = wav_bytes()
    response = Stream(data[:-12] if mode == 'truncated' else data,
                      length=len(data) + 1 if mode == 'wrong_length' else None,
                      broken=mode == 'broken_chunks')
    captured = {}
    def post(url, **kwargs):
        captured.update(url=url, **kwargs)
        return response
    path = tmp_path / 'output.wav'
    if mode == 'complete':
        tts._download_deepseek_wav('巡检', 'stella', 'key', path, SimpleNamespace(post=post))
        assert path.read_bytes() == data
        assert captured['url'] == 'https://api.deepseek.com/v1/tools/tts'
        assert captured['headers']['Authorization'] == 'Bearer key'
        assert tts.json.loads(captured['data']) == {
            'text': '巡检', 'voice_id': 'stella', 'format': 'wav', 'filter_markdown': True}
        assert captured['stream'] and not captured['allow_redirects']
    else:
        with pytest.raises((ValueError, requests.RequestException)):
            tts._download_deepseek_wav('巡检', 'stella', 'key', path, SimpleNamespace(post=post))


@pytest.mark.parametrize('text,voice,key', [('', 'stella', 'k'), ('a' * 10001, 'stella', 'k'),
    ('x', 'invalid', 'k'), ('x', 'tide', '')],
    ids=['empty', 'too_many_chars', 'bad_voice', 'missing_key'])
def test_tts_input_limits_before_http(tts, tmp_path, text, voice, key):
    def forbidden(*args, **kwargs):
        pytest.fail('Invalid input must not reach HTTP')
    with pytest.raises(ValueError):
        tts._download_deepseek_wav(text, voice, key, tmp_path / 'bad.wav',
                                   SimpleNamespace(post=forbidden))


def player(tts, tmp_path, backend):
    node = tts.TtsNode()
    node._tts_backend = backend
    node._cache_dir = tmp_path
    node._voice = 'zh-CN-XiaoxiaoNeural'
    node._deepseek_voice_id = 'stella'
    node._deepseek_api_key = 'test-key'
    node._deepseek_api_key_file = ''
    node.get_logger = lambda: SimpleNamespace(warn=lambda *args: None, error=lambda *args: None)
    return node


def test_deepseek_cache_is_atomic_and_truncation_leaves_no_cache(tts, tmp_path, monkeypatch):
    node = player(tts, tmp_path, 'deepseek')
    namespace = tts._download_deepseek_wav.__globals__
    calls = []
    def complete(text, voice, key, path):
        calls.append(text)
        path.write_bytes(wav_bytes())
    monkeypatch.setitem(namespace, '_download_deepseek_wav', complete)
    first = node._synth_deepseek('巡检')
    assert first == node._synth_deepseek('巡检') and calls == ['巡检']
    assert not list(tmp_path.glob('*.part'))
    def broken(text, voice, key, path):
        path.write_bytes(b'RIFF')
        raise ValueError('截断')
    monkeypatch.setitem(namespace, '_download_deepseek_wav', broken)
    with pytest.raises(ValueError, match='截断'):
        node._synth_deepseek('另外一句')
    assert len(list(tmp_path.glob('*.wav'))) == 1 and not list(tmp_path.glob('*.part'))


@pytest.mark.parametrize('edge_fails', [False, True])
def test_deepseek_falls_back_to_existing_edge_then_espeak(tts, tmp_path, monkeypatch, edge_fails):
    node = player(tts, tmp_path, 'deepseek')
    calls = []
    def deepseek(text):
        calls.append('deepseek')
        raise ValueError('截断')
    node._synth_deepseek = deepseek
    class Edge:
        def __init__(self, text, voice):
            calls.append('edge')
        async def save(self, path):
            if edge_fails:
                raise RuntimeError('offline')
            Path(path).write_bytes(b'mp3')
    monkeypatch.setitem(sys.modules, 'edge_tts', SimpleNamespace(Communicate=Edge))
    def espeak(args, **kwargs):
        calls.append('espeak')
        Path(args[-1]).write_bytes(wav_bytes())
    monkeypatch.setattr(tts.subprocess, 'run', espeak)
    path = node._synth('巡检')
    assert Path(path).exists()
    assert calls == (['deepseek', 'edge', 'espeak'] if edge_fails else ['deepseek', 'edge'])


def test_default_edge_uses_original_cache_without_deepseek(tts, tmp_path):
    node = player(tts, tmp_path, 'edge')
    def forbidden(text):
        pytest.fail('Default backend must not invoke DeepSeek')
    node._synth_deepseek = forbidden
    key = tts.hashlib.md5((node._voice + '|巡检').encode('utf-8')).hexdigest()
    cache = tmp_path / (key + '.mp3')
    cache.write_bytes(b'old cache')
    assert node._synth('巡检') == str(cache)


def test_tts_key_priority(tts, tmp_path, monkeypatch):
    monkeypatch.setenv('DEEPSEEK_API_KEY', ' env-key ')
    path = tmp_path / 'key'
    path.write_text(' file-key\n', encoding='utf-8')
    assert tts._deepseek_key('direct', str(path)) == 'direct'
    assert tts._deepseek_key('', str(path)) == 'file-key'
    assert tts._deepseek_key() == 'env-key'

def test_streaming_placeholder_lengths_are_accepted(tts, tmp_path):
    """DeepSeek streams TTS audio, so RIFF and data sizes are 0xFFFFFFFF.

    A strict "RIFF length must match the file size" check rejects a valid clip,
    which is exactly what happened on the robot before this regression test.
    """
    import struct

    payload = b'\x00\x00' * 24000          # 1.5 s at 16 kHz mono 16-bit
    header = b'RIFF' + struct.pack('<I', 0xFFFFFFFF) + b'WAVE'
    header += b'fmt ' + struct.pack('<IHHIIHH', 16, 1, 1, 16000, 32000, 2, 16)
    header += b'data' + struct.pack('<I', 0xFFFFFFFF)
    path = tmp_path / 'streamed.wav'
    path.write_bytes(header + payload)

    tts._validate_deepseek_wav(path)          # must not raise


def test_streaming_wav_without_audio_is_rejected(tts, tmp_path):
    import struct

    header = b'RIFF' + struct.pack('<I', 0xFFFFFFFF) + b'WAVE'
    header += b'fmt ' + struct.pack('<IHHIIHH', 16, 1, 1, 16000, 32000, 2, 16)
    header += b'data' + struct.pack('<I', 0xFFFFFFFF)
    path = tmp_path / 'empty.wav'
    path.write_bytes(header)

    with pytest.raises(ValueError, match='没有音频'):
        tts._validate_deepseek_wav(path)
