"""40-6: 검토 보고서를 항목표(rubric.json)로 채점한다.

사용: python3 score_review.py <결과 폴더>...   (각 폴더에 run_review.sh가 만든 agent.jsonl)

- 채점은 별도 Claude 세션(claude -p, 도구 없음)이 한다. 항목마다 보고서 원문 인용을 요구하고,
  인용이 보고서에 실제로 있는지 이 스크립트가 대조한다. 인용이 없으면 찾지 못한 것으로 센다.
- 결과는 폴더마다 score.json, 전체 요약은 표준 출력.
"""
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RUBRIC = json.load(open(os.path.join(HERE, 'rubric.json'), encoding='utf-8'))
GRADER = os.environ.get('GRADER_MODEL', 'claude-sonnet-5-5')

PROMPT = """아래는 ROS 2 코드 검토 보고서입니다. 항목표의 각 문제를 보고서가 지적했는지 판정하세요.
같은 문제를 다른 말로 지적했어도 인정합니다. 비슷하지만 다른 문제를 지적한 것은 인정하지 않습니다.
반드시 JSON 객체 하나만 출력하세요. 키는 항목 ID, 값은 지적했으면 보고서에서 그대로 복사한
근거 문장(40자 이내 연속 부분 문자열), 지적하지 않았으면 null.

[항목표]
{rubric}

[보고서]
{report}
"""


def norm(s):
    return re.sub(r'\s+', ' ', s).strip()


def load(folder):
    events = [json.loads(line) for line in open(os.path.join(folder, 'agent.jsonl'),
                                                encoding='utf-8') if line.strip()]
    init = next(e for e in events if e.get('subtype') == 'init')
    result = events[-1]
    skill_reads = []
    for e in events:
        if e.get('type') != 'assistant':
            continue
        for c in e['message']['content']:
            if c.get('type') != 'tool_use':
                continue
            if c['name'] == 'Skill':
                skill_reads.append(c['input'].get('skill'))
            elif '.claude' in json.dumps(c['input']) and 'SKILL.md' in json.dumps(c['input']):
                skill_reads.append('read:' + json.dumps(c['input']).split('skills')[-1][3:40])
    ros_skills = [s for s in init.get('skills', []) if s.startswith('ros2-')]
    return result.get('result', ''), ros_skills, skill_reads, result


def grade(report):
    rubric = '\n'.join(f'{k}: {v["text"]}' for k, v in RUBRIC.items())
    out = subprocess.run(['claude', '-p', '--model', GRADER, '--tools', '',
                          '--setting-sources', 'project,local'],
                         input=PROMPT.format(rubric=rubric, report=report),
                         capture_output=True, text=True, encoding='utf-8')
    text = out.stdout
    data = json.loads(text[text.index('{'):text.rindex('}') + 1])
    found = {}
    for k in RUBRIC:
        quote = data.get(k)
        found[k] = bool(quote) and norm(quote) in norm(report)
    return found, data


def main():
    rows = []
    for folder in sys.argv[1:]:
        report, ros_skills, reads, result = load(folder)
        found, raw = grade(report)
        skill_ids = [k for k, v in RUBRIC.items() if v['skill']]
        row = {
            'run': os.path.basename(folder.rstrip('/')),
            'ros_skills_loaded': len(ros_skills),
            'skill_reads': reads,
            'skill_items': sum(found[k] for k in skill_ids),
            'general_items': sum(found[k] for k in RUBRIC if k not in skill_ids),
            'found': found, 'quotes': raw,
            'turns': result.get('num_turns'), 'cost_usd': result.get('total_cost_usd'),
            'seconds': round(result.get('duration_ms', 0) / 1000),
            'report_chars': len(report),
        }
        json.dump(row, open(os.path.join(folder, 'score.json'), 'w', encoding='utf-8'),
                  ensure_ascii=False, indent=1)
        rows.append(row)
        print(f"{row['run']:28s} skills={row['ros_skills_loaded']} "
              f"skill_items={row['skill_items']:2d}/15 general={row['general_items']}/3 "
              f"turns={row['turns']} {row['seconds']}s reads={reads}")


if __name__ == '__main__':
    main()
