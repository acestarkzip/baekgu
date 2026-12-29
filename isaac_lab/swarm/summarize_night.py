#!/usr/bin/env python3
"""Read-only summary of a local virtual swarm night run; no simulator required."""
import argparse
import csv
import json
import math
from pathlib import Path


def load_status(root):
    with (root / 'status.tsv').open(newline='') as stream:
        rows = csv.DictReader(stream, delimiter='\t')
        if rows.fieldnames != ['stage', 'status', 'time_KST']:
            raise ValueError('unexpected status.tsv header')
        latest = {}
        for row in rows:
            if not row.get('stage') or not row.get('status'):
                raise ValueError('invalid status.tsv row')
            latest[row['stage']] = row['status']
        return latest


def summarize_result(path):
    data = json.loads(path.read_text())
    rows, episodes = data.get('rows'), data.get('episodes')
    if not isinstance(rows, list) or len(rows) != 16 or not isinstance(episodes, list) or len(episodes) != 4096:
        raise ValueError('expected 16 aggregate rows and 4096 episode records')
    args = data.get('args', {})
    seeds = args.get('eval_seeds') if isinstance(args, dict) else None
    if not isinstance(seeds, list) or len(seeds) != 2 or len(set(seeds)) != 2 or any(type(s) is not int for s in seeds):
        raise ValueError('expected two distinct recorded evaluation seeds')
    result = {}
    for row in rows:
        controller, label = row.get('controller'), row.get('case')
        if not isinstance(controller, str) or not isinstance(label, str) or not label.startswith(controller + ', '):
            raise ValueError('invalid controller/scenario')
        scenario = label[len(controller) + 2:]
        if scenario not in ('follow', 'messages lost'):
            raise ValueError('unknown scenario')
        numbers = [row.get(k) for k in ('episodes', 'ok', 'falls', 'collisions')]
        if any(type(n) is not int or n < 0 for n in numbers):
            raise ValueError('missing or invalid counts')
        count, ok, falls, collisions = numbers
        if ok > count or falls > count or collisions > count:
            raise ValueError('count exceeds episodes')
        key = (controller, scenario)
        seed = row.get('seed')
        if type(seed) is not int or seed not in seeds:
            raise ValueError('unexpected result seed')
        acc = result.setdefault(key, [0, 0, 0, 0, set()])
        if seed in acc[4]:
            raise ValueError('duplicate result seed')
        for i, num in enumerate(numbers):
            acc[i] += num
        acc[4].add(seed)
    if any(v[4] != set(seeds) for v in result.values()) or len(result) != 8:
        raise ValueError('expected two seed rows per controller and scenario')
    return args, result


def summarize_walking(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) != 36:
        raise ValueError('expected 36 servo evaluation rows')
    by_case = {}
    for row in rows:
        model, case, group = row['model'], row['case'], row['group']
        if not model or case not in {'stop', 'forward', 'backward', 'left', 'right', 'turn'}:
            raise ValueError('unknown model or case')
        fall = int(row['falls'])
        load = float(row['rms_over_rated_max'])
        if fall < 0 or not math.isfinite(load) or load < 0:
            raise ValueError('invalid fall/load value')
        key = (model, case)
        entry = by_case.setdefault(key, {'falls': fall, 'groups': set(), 'load': 0.0})
        if fall != entry['falls'] or group not in {'shoulder', 'thigh', 'knee'} or group in entry['groups']:
            raise ValueError('inconsistent or duplicate group')
        entry['groups'].add(group)
        entry['load'] = max(entry['load'], load)
    models = {}
    for (model, case), entry in by_case.items():
        if entry['groups'] != {'shoulder', 'thigh', 'knee'}:
            raise ValueError('missing actuator group')
        acc = models.setdefault(model, {'cases': set(), 'falls': 0, 'max_rms': 0.0})
        acc['cases'].add(case)
        acc['falls'] += entry['falls']  # once per case, not once per actuator group
        acc['max_rms'] = max(acc['max_rms'], entry['load'])
    if any(len(value['cases']) != 6 for value in models.values()):
        raise ValueError('missing walking case')
    return models


def report(root):
    status = load_status(root)
    lines = [f'결과 폴더: {root}', '실행 단계 상태:']
    if not status:
        lines.append('  기록된 단계 없음')
    for stage, state in status.items():
        lines.append(f'  {stage}: {state}')
    lines.append('평가 결과 (각 파일별 합계; 규칙 결과는 파일마다 반복될 수 있음):')
    evaluated = 0
    for stage, state in sorted(status.items()):
        if not stage.startswith('eval_') or state != 'DONE':
            continue
        path = root / stage / 'result.json'
        try:
            args, groups = summarize_result(path)
        except (OSError, ValueError, TypeError, AttributeError) as exc:
            lines.append(f'  {stage}: 확인 필요 ({exc})')
            continue
        evaluated += 1
        lines.append(f'  {stage} · 환경 시드 {args.get("seed", "미기록")} · 평가 시드 {args.get("eval_seeds", "미기록")}')
        for (controller, scenario), counts in sorted(groups.items()):
            count, ok, falls, collisions, _ = counts
            lines.append(f'    {controller:<10} {scenario:<13} 성공 {ok}/{count} · 넘어짐 {falls} · 충돌 {collisions}')
    if not evaluated:
        lines.append('  구조를 확인한 완료 평가 없음')
    lines.append('단일 보행 결과 (모델 추정; 실패 횟수는 명령별 합):')
    walking = 0
    for stage, state in sorted(status.items()):
        if not stage.startswith('walk_') or state != 'DONE':
            continue
        try:
            models = summarize_walking(root / (stage + '.csv'))
        except (OSError, ValueError, TypeError, KeyError) as exc:
            lines.append(f'  {stage}: 확인 필요 ({exc})')
            continue
        walking += 1
        for name, values in sorted(models.items()):
            lines.append(f'  {stage} · {name}: 넘어짐 {values["falls"]} · 최대 RMS/정격 {values["max_rms"] * 100:.1f}%')
    if not walking:
        lines.append('  구조를 확인한 완료 보행 평가 없음 (미실행·건너뜀 여부는 실행 로그 확인)')
    lines.append('서보 조건 진단: falls_* 단계의 상세 수치는 각 .log 파일에서 확인한다.')
    lines.append('주의: 실패·중단·미완료 단계를 포함해 검토한다. 완료는 성능 또는 실물 안전 합격이 아니다.')
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_dir', type=Path)
    args = parser.parse_args()
    try:
        print(report(args.run_dir.expanduser().resolve(strict=True)))
    except (OSError, ValueError) as exc:
        parser.exit(1, f'결과를 읽지 못했습니다: {exc}\n')


if __name__ == '__main__':
    main()
