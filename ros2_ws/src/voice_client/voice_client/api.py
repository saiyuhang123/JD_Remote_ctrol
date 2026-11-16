"""DeepSeek ASR helpers, deliberately independent of ROS."""
from dataclasses import dataclass
import math
import os
from pathlib import Path
import struct

MAX_WAV_BYTES = 8 * 1024 * 1024
MAX_AUDIO_SECONDS = 120
MAX_RECORD_SECONDS = 110
DEFAULT_API_BASE = 'https://api.deepseek.com'
SUPPORTED_RATES = (8000, 16000, 22050, 24000, 32000, 44100, 48000)
ASR_ERRORS = {
    400: '音频格式错误，请使用受支持的 16 位 PCM WAV',
    401: 'API Key 无效或未授权',
    403: 'API Key 没有访问权限',
    408: '音频上传超时，请重新录音',
    413: '音频文件过大（上限 8 MiB）',
    429: '识别并发超限，请稍后重试',
    503: '识别服务繁忙，请稍后重试',
    504: '语音识别超时，请稍后重试',
}


def resolve_api_key(api_key='', api_key_file='', environ=None):
    """Explicit key > file contents > environment; broken files are not hidden."""
    if api_key.strip():
        return api_key.strip()
    if api_key_file.strip():
        try:
            key = Path(api_key_file).expanduser().read_text(encoding='utf-8').strip()
        except (OSError, UnicodeError) as error:
            raise ValueError('无法读取 API Key 文件，请检查路径及权限') from error
        if key:
            return key
    env = os.environ if environ is None else environ
    return env.get('DEEPSEEK_API_KEY', '').strip()


def record_seconds(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError('max_record_seconds 必须为正数')
    return min(value, MAX_RECORD_SECONDS)


def request_timeout(value):
    value = float(value)
    if not math.isfinite(value) or not 0 < value <= 600:
        raise ValueError('request_timeout_sec 必须在 (0, 600] 秒内')
    return value


@dataclass(frozen=True)
class WavInfo:
    size_bytes: int
    duration_seconds: float
    sample_rate: int
    channels: int


STREAMING_SIZE = 0xFFFFFFFF
PCM_FORMAT = 1


def _scan_wav_chunks(path, size):
    """Return (fmt tuple, data payload bytes) trusting the file, not the header sizes.

    Streaming WAV writers (DeepSeek TTS among them) emit RIFF/data sizes of
    0xFFFFFFFF because the length is unknown when the header is written. Feeding
    that to `wave` yields a ~25 hour duration, so the payload length is measured
    from the actual file instead.
    """
    with open(path, 'rb') as handle:
        header = handle.read(12)
        if len(header) < 12 or header[0:4] != b'RIFF' or header[8:12] != b'WAVE':
            raise ValueError('需要 RIFF/WAVE 格式的 16 位 PCM 文件')
        fmt = None
        position = 12
        while position + 8 <= size:
            handle.seek(position)
            chunk_id = handle.read(4)
            chunk_size = struct.unpack('<I', handle.read(4))[0]
            if chunk_id == b'fmt ':
                body = handle.read(16)
                if len(body) < 16:
                    raise ValueError('WAV 的 fmt 段不完整')
                fmt = struct.unpack('<HHIIHH', body)
            elif chunk_id == b'data':
                payload = size - (position + 8)
                if chunk_size not in (0, STREAMING_SIZE):
                    # A real length that exceeds the file means the tail is missing.
                    if chunk_size > payload:
                        raise ValueError('WAV 数据截断，已拒绝上传')
                    payload = chunk_size
                return fmt, payload
            position += 8 + chunk_size + (chunk_size & 1)
    raise ValueError('WAV 中找不到 data 段，录音可能未正常收尾')


def validate_wav(path):
    """Reject oversized, overlong, unsupported or truncated WAV before HTTP."""
    path = Path(path)
    size = path.stat().st_size
    if size > MAX_WAV_BYTES:
        raise ValueError('音频文件超过 8 MiB，已拒绝上传')
    try:
        fmt, payload = _scan_wav_chunks(path, size)
        if fmt is None:
            raise ValueError('WAV 中找不到 fmt 段')
        audio_format, channels, rate, _byte_rate, _align, bits = fmt
        if (audio_format != PCM_FORMAT or bits != 16
                or channels not in (1, 2) or rate not in SUPPORTED_RATES):
            raise ValueError('需要受支持采样率的单/双声道 16 位 PCM WAV')
        if not payload:
            raise ValueError('录音为空，请检查麦克风')
        duration = payload / (rate * channels * 2)
        if duration > MAX_AUDIO_SECONDS:
            raise ValueError('音频时长超过 120 秒，已拒绝上传')
        return WavInfo(size, duration, rate, channels)
    except (struct.error, EOFError) as error:
        raise ValueError('WAV 文件无效或录音未正常收尾') from error


@dataclass(frozen=True)
class AsrResult:
    request_id: str
    text: str
    duration_ms: int


def parse_asr_response(payload):
    if (not isinstance(payload, dict) or not isinstance(payload.get('text'), str)
            or not isinstance(payload.get('request_id'), str)
            or type(payload.get('duration_ms')) is not int or payload['duration_ms'] < 0):
        raise ValueError('ASR 响应格式错误：需要 request_id、text 和非负 duration_ms')
    return AsrResult(payload['request_id'], payload['text'].strip(), payload['duration_ms'])


def asr_error_message(status):
    return ASR_ERRORS.get(status, '语音识别请求失败') + '（HTTP %s）' % status


def asr_endpoint(api_base):
    base = api_base.strip().rstrip('/')
    if not base:
        base = DEFAULT_API_BASE
    return base + ('/tools/asr' if base.endswith('/v1') else '/v1/tools/asr')


def transcribe(path, api_key, api_base=DEFAULT_API_BASE, timeout=90.0, session=None):
    validate_wav(path)
    if not api_key:
        raise ValueError('缺少 DeepSeek API Key，请设置 api_key、api_key_file 或 DEEPSEEK_API_KEY')
    timeout = request_timeout(timeout)
    import requests
    client = requests if session is None else session
    try:
        with open(path, 'rb') as audio:
            with client.post(
                asr_endpoint(api_base),
                headers={'Authorization': 'Bearer ' + api_key},
                files={'file': (Path(path).name, audio, 'audio/wav')},
                timeout=(min(10.0, timeout), timeout),
                allow_redirects=False,
            ) as response:
                if response.status_code != 200:
                    raise ValueError(asr_error_message(response.status_code))
                try:
                    payload = response.json()
                except ValueError as error:
                    raise ValueError('ASR 返回的内容不是有效 JSON') from error
                return parse_asr_response(payload)
    except requests.Timeout as error:
        raise ValueError('ASR 网络请求超时，请检查网络后重试') from error
    except requests.RequestException as error:
        # Avoid logging request/response bodies or credentials.
        raise ValueError('ASR 网络连接失败：' + type(error).__name__) from error
