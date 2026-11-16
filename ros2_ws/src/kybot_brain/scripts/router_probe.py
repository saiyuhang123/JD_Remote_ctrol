"""两级工具路由的验收探测（需要真实 DeepSeek API Key）。

关键：直接渲染 `brain_node.SYSTEM_PROMPT_TMPL`（线上真正使用的那份提示词），
只把点位白名单和末端说明替换成占位值，因此测的是部署行为而不是另写的一套话。

只暴露 4 个常驻工具，给模型一句用户指令，检查它第一步做什么：
按设计应当先 select_category(正确类别)，停车指令则直接 stop_now。

    source install/setup.bash
    python3 ros2_ws/src/kybot_brain/scripts/router_probe.py [--runs 3]
"""
import json
import os
from pathlib import Path
import sys

# 让脚本在源码树下直接运行时也能 import 到包
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from kybot_brain import tools as T                       # noqa: E402
from kybot_brain.brain_node import SYSTEM_PROMPT_TMPL    # noqa: E402
from kybot_brain.llm_client import LLMClient             # noqa: E402

KEY_FILE = os.path.expanduser('~/.config/deepseek/api_key')
MODEL = os.environ.get('KYBOT_LLM_MODEL', 'deepseek-v4-flash')

CASES = [
    ('现在电量还有多少？', {'query'}),
    ('去 1 号点位看看那边有没有人', {'navigate', 'observe'}),
    ('把那个瓶子抓起来', {'manipulate'}),
    ('返回出发点', {'navigate'}),
    ('停一下，别动了', {'STOP'}),
]


def system_prompt():
    """渲染线上提示词；点位与末端用占位值，只验证路由相关规则。"""
    return SYSTEM_PROMPT_TMPL.format(
        mode_title='二指夹爪', mode_rules='', waypoint_lines='  - 出发点\n  - 1号点位')


def classify(client, tools, utterance):
    """模拟多轮：允许先 get_robot_status 查状态（线上提示词就是这么要求的），
    判定标准是最终走到 select_category(正确类别) 或 stop_now，且中途不越界调用。"""
    messages = [
        {'role': 'system', 'content': system_prompt()},
        {'role': 'user', 'content': utterance},
    ]
    seen = []
    for _ in range(3):
        reply = client.chat(messages, tools)
        calls = reply.get('tool_calls') or []
        if not calls:
            return ' / '.join(seen) or '(no tool call)', None, seen
        messages.append(reply)
        for call in calls:
            fn = call.get('function', {})
            name = fn.get('name', '')
            try:
                args = json.loads(fn.get('arguments') or '{}')
            except ValueError:
                args = {}
            seen.append(name if name != 'select_category' else
                        '%s(%s)' % (name, args.get('category')))
            messages.append({'role': 'tool', 'tool_call_id': call.get('id', ''),
                             'name': name, 'content': '（探测占位结果：机器人空闲，状态正常）'})
            if name == 'select_category':
                return ' → '.join(seen), args.get('category'), seen
            if name == 'stop_now':
                return ' → '.join(seen), 'stop_now', seen
            if name not in ('get_robot_status', 'say'):
                return ' → '.join(seen), None, seen     # 越界调用了看不到的工具
    return ' → '.join(seen), None, seen


def main():
    runs = 1
    if '--runs' in sys.argv:
        runs = int(sys.argv[sys.argv.index('--runs') + 1])

    key = open(KEY_FILE).read().strip()
    client = LLMClient(key, 'https://api.deepseek.com', MODEL, timeout_sec=60.0)
    tools = T.tool_schemas_for_category(None)      # 未选类别：只给常驻工具
    print('model:', MODEL)
    print('exposed tools:', [s['function']['name'] for s in tools])

    total = hits = 0
    for run in range(1, runs + 1):
        print('\n--- run %d ---' % run)
        for utterance, expected in CASES:
            try:
                shown, raw, _ = classify(client, tools, utterance)
            except Exception as exc:               # noqa: BLE001
                print('%-24s LLM ERROR: %s' % (utterance, exc))
                total += 1
                continue
            ok = (raw == 'stop_now') if expected == {'STOP'} else (raw in expected)
            total += 1
            hits += 1 if ok else 0
            print('%-24s -> %-44s %s' % (utterance, shown, 'OK' if ok else 'MISS'))

    print('\nresult: %d/%d correct' % (hits, total))
    return 0 if hits == total else 1


if __name__ == '__main__':
    raise SystemExit(main())
