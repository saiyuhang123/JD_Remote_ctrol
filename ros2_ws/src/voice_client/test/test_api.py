import struct
import wave
from types import SimpleNamespace

import pytest
import requests

from voice_client.api import (
    MAX_WAV_BYTES, asr_endpoint, asr_error_message, parse_asr_response,
    record_seconds, request_timeout, resolve_api_key, transcribe, validate_wav,
)


def make_wav(path, frames=1600, rate=16000, channels=1, width=2):
    with wave.open(str(path), 'wb') as audio:
        audio.setnchannels(channels)
        audio.setsampwidth(width)
        audio.setframerate(rate)
        audio.writeframes(b'\0' * frames * channels * width)
    return path


def test_wav_exact_size_limit_is_accepted_and_one_byte_over_is_rejected(tmp_path):
    path = make_wav(tmp_path / 'size.wav', (MAX_WAV_BYTES - 44) // 2, 48000)
    assert validate_wav(path).size_bytes == MAX_WAV_BYTES
    with path.open('ab') as audio:
        audio.write(b'\0')
    with pytest.raises(ValueError, match='8 MiB'):
        validate_wav(path)


def test_wav_exact_duration_limit_and_one_sample_over(tmp_path):
    path = make_wav(tmp_path / 'duration.wav', 8000 * 120, 8000)
    assert validate_wav(path).duration_seconds == 120
    make_wav(path, 8000 * 120 + 1, 8000)
    with pytest.raises(ValueError, match='120 秒'):
        validate_wav(path)


@pytest.mark.parametrize('kind', ['truncated', 'empty', 'not_wav', 'width', 'rate', 'channels'])
def test_invalid_wav_is_rejected(tmp_path, kind):
    path = tmp_path / 'bad.wav'
    if kind == 'not_wav':
        path.write_bytes(b'not a wav')
    elif kind == 'width':
        make_wav(path, width=1)
    elif kind == 'rate':
        make_wav(path, rate=12345)
    elif kind == 'channels':
        make_wav(path, channels=3)
    else:
        make_wav(path, frames=0 if kind == 'empty' else 1600)
        if kind == 'truncated':
            path.write_bytes(path.read_bytes()[:-10])
    with pytest.raises(ValueError):
        validate_wav(path)


def test_key_precedence_and_whitespace(tmp_path):
    path = tmp_path / 'key'
    path.write_text(' file-key\n', encoding='utf-8')
    env = {'DEEPSEEK_API_KEY': ' env-key\n'}
    assert resolve_api_key(' direct ', str(path), env) == 'direct'
    assert resolve_api_key('', str(path), env) == 'file-key'
    assert resolve_api_key('', '', env) == 'env-key'
    path.write_text(' \n', encoding='utf-8')
    assert resolve_api_key('', str(path), env) == 'env-key'
    assert resolve_api_key('', '', {}) == ''
    assert resolve_api_key('direct', str(tmp_path / 'missing'), env) == 'direct'
    with pytest.raises(ValueError, match='读取 API Key 文件'):
        resolve_api_key('', str(tmp_path / 'missing'), env)


def test_asr_response_and_empty_transcript():
    result = parse_asr_response({'request_id': 'r1', 'text': ' 去巡检 \n', 'duration_ms': 3200})
    assert (result.request_id, result.text, result.duration_ms) == ('r1', '去巡检', 3200)
    assert parse_asr_response({'request_id': 'r2', 'text': ' ', 'duration_ms': 0}).text == ''


@pytest.mark.parametrize('payload', [None, [], {}, {'text': 3},
    {'request_id': 'r', 'text': 'a', 'duration_ms': -1},
    {'request_id': 'r', 'text': 'a', 'duration_ms': True},
    {'request_id': 12, 'text': 'a', 'duration_ms': 10}])
def test_malformed_asr_response(payload):
    with pytest.raises(ValueError, match='响应格式错误'):
        parse_asr_response(payload)


@pytest.mark.parametrize('code, chinese', [
    (400, '音频格式错误'), (401, 'API Key 无效'), (403, '没有访问权限'),
    (408, '上传超时'), (413, '文件过大'), (429, '并发超限'),
    (503, '服务繁忙'), (504, '识别超时'), (500, '请求失败'),
])
def test_error_mapping(code, chinese):
    assert chinese in asr_error_message(code)
    assert str(code) in asr_error_message(code)


@pytest.mark.parametrize('value,expected', [(60, 60), (110, 110), (999, 110)])
def test_recording_cap(value, expected):
    assert record_seconds(value) == expected


@pytest.mark.parametrize('value', [0, -1, float('inf'), float('nan')])
def test_recording_duration_must_be_positive_and_finite(value):
    with pytest.raises(ValueError):
        record_seconds(value)


def test_endpoint_and_timeout():
    assert asr_endpoint('https://api.deepseek.com/') == 'https://api.deepseek.com/v1/tools/asr'
    assert asr_endpoint('https://api.deepseek.com/v1/') == 'https://api.deepseek.com/v1/tools/asr'
    assert request_timeout(600) == 600
    for value in (0, 601, float('nan')):
        with pytest.raises(ValueError):
            request_timeout(value)


class Response:
    def __init__(self, status=200, payload=None):
        self.status_code, self.payload = status, payload
        self.closed = False

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.closed = True

    def json(self):
        if isinstance(self.payload, Exception):
            raise self.payload
        return self.payload


def test_multipart_contract_and_closed_handles(tmp_path):
    path = make_wav(tmp_path / 'audio.wav')
    response = Response(payload={'request_id': 'r', 'text': '巡检', 'duration_ms': 100})
    captured = {}

    def post(url, **kwargs):
        captured.update(url=url, **kwargs)
        assert kwargs['files']['file'][1].read(4) == b'RIFF'
        return response

    result = transcribe(path, 'test-key', session=SimpleNamespace(post=post))
    assert result.text == '巡检'
    assert captured['url'] == 'https://api.deepseek.com/v1/tools/asr'
    assert captured['headers'] == {'Authorization': 'Bearer test-key'}
    assert captured['files']['file'][0::2] == ('audio.wav', 'audio/wav')
    assert captured['files']['file'][1].closed and response.closed
    assert not captured['allow_redirects']


@pytest.mark.parametrize('status', [400, 408, 413, 429, 503, 504])
def test_http_errors_propagate_chinese_detail(tmp_path, status):
    path = make_wav(tmp_path / 'audio.wav')
    client = SimpleNamespace(post=lambda *args, **kwargs: Response(status))
    with pytest.raises(ValueError, match=str(status)):
        transcribe(path, 'key', session=client)


@pytest.mark.parametrize('error,detail', [(requests.Timeout(), '超时'),
    (requests.ConnectionError(), '连接失败')])
def test_network_failures(tmp_path, error, detail):
    path = make_wav(tmp_path / 'audio.wav')
    def post(*args, **kwargs):
        raise error
    with pytest.raises(ValueError, match=detail):
        transcribe(path, 'key', session=SimpleNamespace(post=post))


def test_non_json_response_and_oversize_rejected_before_http(tmp_path):
    path = make_wav(tmp_path / 'audio.wav')
    response = Response(payload=ValueError('bad json'))
    client = SimpleNamespace(post=lambda *args, **kwargs: response)
    with pytest.raises(ValueError, match='有效 JSON'):
        transcribe(path, 'key', session=client)
    with path.open('r+b') as audio:
        audio.truncate(MAX_WAV_BYTES + 1)
    def forbidden(*args, **kwargs):
        pytest.fail('Oversized WAV must never reach HTTP')
    with pytest.raises(ValueError, match='8 MiB'):
        transcribe(path, 'key', session=SimpleNamespace(post=forbidden))

def test_streaming_placeholder_sizes_are_measured_from_real_bytes(tmp_path):
    """DeepSeek TTS returns RIFF/data sizes of 0xFFFFFFFF; trusting them yields
    a ~25 hour duration and rejects a 1.5 s clip."""
    payload = b'\x00\x00' * 24000          # 1.5 s at 16 kHz mono 16-bit
    header = b'RIFF' + struct.pack('<I', 0xFFFFFFFF) + b'WAVE'
    header += b'fmt ' + struct.pack('<IHHIIHH', 16, 1, 1, 16000, 32000, 2, 16)
    header += b'data' + struct.pack('<I', 0xFFFFFFFF)
    path = tmp_path / 'streaming.wav'
    path.write_bytes(header + payload)

    info = validate_wav(path)
    assert info.sample_rate == 16000
    assert info.channels == 1
    assert abs(info.duration_seconds - 1.5) < 1e-9


def test_truncated_payload_is_still_rejected(tmp_path):
    path = make_wav(tmp_path / 'truncated.wav', frames=1600)
    path.write_bytes(path.read_bytes()[:-10])
    with pytest.raises(ValueError, match='截断'):
        validate_wav(path)

