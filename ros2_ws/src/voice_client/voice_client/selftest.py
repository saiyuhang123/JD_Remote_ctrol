"""Microphone and ASR field diagnostics; no ROS required."""
import argparse
from array import array
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import wave

from .api import DEFAULT_API_BASE, resolve_api_key, transcribe, validate_wav
from .recording import record_wav


def rms_level(path):
    validate_wav(path)
    with wave.open(str(path), 'rb') as audio:
        samples = array('h', audio.readframes(audio.getnframes()))
    if sys.byteorder != 'little':
        samples.byteswap()
    return math.sqrt(sum(value * value for value in samples) / len(samples)) / 32768


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--list-devices', action='store_true')
    parser.add_argument('--record', type=float, metavar='SECONDS')
    parser.add_argument('--asr', metavar='WAV')
    parser.add_argument('--device', default='plughw:1,0')
    parser.add_argument('--api-key', default='')
    parser.add_argument('--api-key-file', default='')
    parser.add_argument('--api-base', default=DEFAULT_API_BASE)
    parser.add_argument('--timeout', type=float, default=90.0)
    args = parser.parse_args(argv)
    if not (args.list_devices or args.record is not None or args.asr):
        parser.print_help()
        return 0
    try:
        if args.list_devices:
            subprocess.run(['arecord', '-l'], check=True)
        if args.record is not None:
            with tempfile.TemporaryDirectory(prefix='voice_selftest_') as directory:
                path = Path(directory) / 'test.wav'
                record_wav(path, args.device, args.record, threading.Event())
                info = validate_wav(path)
                rms = rms_level(path)
                dbfs = 20 * math.log10(rms) if rms else float('-inf')
                print('录音 %.2f 秒，RMS=%.6f (%.1f dBFS)' % (info.duration_seconds, rms, dbfs))
        if args.asr:
            key = resolve_api_key(args.api_key, args.api_key_file)
            result = transcribe(args.asr, key, args.api_base, args.timeout)
            print('request_id=%s duration_ms=%s\n%s' %
                  (result.request_id, result.duration_ms, result.text))
        return 0
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        print('诊断失败：' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
