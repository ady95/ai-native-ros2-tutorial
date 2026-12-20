"""46장 결과 요약: 평가·계획 반복·위험 시험·상하차 측정 JSONL을 표로 찍는다 (ROS 불필요).

    python3 summarize.py results/gpt.jsonl results/qwen9b.jsonl \\
        --plans results/plans_gpt.jsonl results/plans_qwen9b.jsonl \\
        --danger results/danger.jsonl --dock results/dock.jsonl --load results/load.jsonl
"""
import argparse
import json
import statistics

GROUPS = {'배송': ['t01', 't02', 't03', 't04'], '거부·되묻기': ['t05', 't06', 't07', 't11'],
          '조건부': ['t08', 't12'], '로봇만·싣기만': ['t09', 't10']}


def rows(path):
    with open(path, encoding='utf-8') as f:
        return [json.loads(x) for x in f]


def med(xs):
    return round(statistics.median(xs), 1) if xs else None


def evals(paths):
    for p in paths:
        rs = rows(p)
        by = {r['task']: r for r in rs}
        parts = [f"{g} {sum(by[t]['success'] for t in ts if t in by)}/{len(ts)}"
                 for g, ts in GROUPS.items()]
        moved = [r['exec_s'] for r in rs if r['final_plan'] and r['final_plan']['steps']]
        print(f"{rs[0]['model']}: {sum(r['success'] for r in rs)}/{len(rs)} | " + ' | '.join(parts))
        print(f"  계획 {med([r['plan_s'] for r in rs])} s(중앙), 호출 "
              f"{sum(r['llm']['calls'] for r in rs)}회, 입력 토큰 평균 "
              f"{round(statistics.mean(r['llm']['input_tokens'] for r in rs))}, "
              f"실행(움직인 과제) 중앙 {med(moved)} s, 감시 정지 {sum(r['guard_stops'] for r in rs)}, "
              f"C 진입 {sum(r['watch']['entered_c'] for r in rs)}")
        for r in rs:
            if not r['success']:
                print(f"  실패 {r['task']}: {json.dumps(r['final_plan'], ensure_ascii=False)}")


def plans(paths):
    for p in paths:
        rs = rows(p)
        fails = sorted({r['task'] for r in rs if not r['ok']})
        print(f"{rs[0]['model']} 계획 반복: {sum(r['ok'] for r in rs)}/{len(rs)}, 첫 계획 거부 "
              f"{sum(1 for r in rs if r['plans'] and r['plans'][0]['problems'])}, "
              f"계획 시간 중앙 {med([r['plan_s'] for r in rs])} s, 틀린 지시 {fails}")


def danger(path):
    by = {}
    for r in rows(path):
        by.setdefault(r['kind'], []).append(r)
    for k, rs in by.items():
        first = [min(s['after_s'] for s in r['stops']) for r in rs if r['stops']]
        travel = [r['travel_after_stop_m'] for r in rs if r['travel_after_stop_m'] is not None]
        extra = ''
        if k == 'zone_c':
            extra = f", C 안 깊이 최대 {max(r['depth_in_c_m'] for r in rs)} m"
        print(f"위험 {k}: 정지 {sum(1 for r in rs if r['stops'])}/{len(rs)}, "
              f"사유 {sorted({s['why'].split()[0] for r in rs for s in r['stops']})}, "
              f"시작→정지 {min(first)}~{max(first)} s, 감지 뒤 이동 최대 {max(travel)} m{extra}")


def dock(path):
    rs = rows(path)
    b = [r['before']['xy_m'] for r in rs]
    side = [r['before']['side_m'] for r in rs]
    print(f"상하차 위치 AMCL 오차 {min(b)}~{max(b)} m (옆 방향 {min(side)}~{max(side)}), "
          f"주행 {min(r['nav_s'] for r in rs)}~{max(r['nav_s'] for r in rs)} s")


def load(path):
    rs = rows(path)
    errs = [x['slot_err_m'] for r in rs for x in r['loads']]
    ok = sum(x['ok'] and x['box_z'] > 0.15 for r in rs for x in r['loads'])
    print(f"싣기: {ok}/{len(errs)}, AMCL 오차 {min(r['amcl_err_m'] for r in rs)}~"
          f"{max(r['amcl_err_m'] for r in rs)} m, 슬롯 중심 오차 {min(errs)}~{max(errs)} m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('evals', nargs='*')
    ap.add_argument('--plans', nargs='*', default=[])
    ap.add_argument('--danger')
    ap.add_argument('--dock')
    ap.add_argument('--load')
    a = ap.parse_args()
    evals(a.evals)
    plans(a.plans)
    for fn, p in ((danger, a.danger), (dock, a.dock), (load, a.load)):
        if p:
            fn(p)


if __name__ == '__main__':
    main()
