#!/usr/bin/env python3
"""Analyze Lesson 3.5 cycle CSV logs (stdlib only). One row per cycle."""
import argparse
import csv
import io
import math
import statistics as st
from pathlib import Path


def percentile(values, p):
    a = sorted(values)
    return a[max(0, math.ceil(p * len(a)) - 1)]


def summarize(path):
    text = path.read_text(encoding='utf-8-sig')
    lines = text.splitlines()
    header = next(i for i, l in enumerate(lines) if l.startswith('cycle,phase,n,target_period_us,'))
    data = list(csv.DictReader(io.StringIO('\n'.join(l for l in lines[header:] if l and not l.startswith('#')))))
    rows = [r for r in data if r['phase'] == 'MEASURE']
    if not rows:
        raise ValueError('no measured cycles')
    n = int(rows[0]['n']); target = int(rows[0]['target_period_us'])
    if any(int(r['n']) != n or int(r['target_period_us']) != target for r in rows):
        raise ValueError('mixed runs; save one run per file')
    if len({r['cycle'] for r in data}) != len(data):
        raise ValueError('duplicate cycles; save one run per file')
    complete = any(l.startswith('# COMPLETE:') for l in lines) and not any(l.startswith('# HALTED') for l in lines)
    print(f'\n{path}: N={n}, T={target/1000:g} ms, measured={len(rows)}, complete={complete}')
    if not complete: print('WARNING: incomplete/faulted run; not an accepted baseline.')
    print(f'{"field (us)":<18} {"mean":>10} {"sd":>10} {"p95":>10} {"p99":>10} {"max":>10}')
    for key in ('pre_us','read_us','policy_us','write_us','comm_us','post_us','execution_us','log_us','period_us','lateness_us','response_us'):
        a = [int(r[key]) for r in rows if r[key]]
        if a:
            print(f'{key:<18} {st.mean(a):10.1f} {st.pstdev(a):10.1f} {percentile(a,.95):10d} {percentile(a,.99):10d} {max(a):10d}')
    # Only intervals between measured releases; exclude the warmup transition.
    periods = [int(r['period_us']) for r in rows[1:] if r['period_us']]
    if periods:
        jitter = [v-target for v in periods]
        print(f'Period jitter us: min={min(jitter)}, max={max(jitter)}, p99(abs)={percentile(list(map(abs,jitter)),.99)}, std={st.pstdev(jitter):.1f}')
        print(f'Observed mean start frequency: {1e6/st.mean(periods):.3f} Hz')
    missed = sum(int(r['deadline_miss']) for r in rows)
    skipped = sum(int(r['skipped_after']) for r in rows)
    pred = .01*(14+22*n)+.633946+(n-1)*.526525 + {2:.28144,8:.66037,12:.91262,18:1.29986}[n]
    comm = [int(r['comm_us'])/1000 for r in rows if r['comm_us']]
    print(f'Executed deadline misses: {missed}/{len(rows)}; skipped releases after measured jobs: {skipped}')
    if comm:
        print(f'Predicted comm: {pred:.3f} ms; measured mean: {st.mean(comm):.3f} ms; deviation: {100*(st.mean(comm)-pred)/pred:+.2f}%')
        print(f'Minimum communication-only slack: {target/1000-max(comm):.3f} ms')
    print(f'Worst execution response slack: {(target-max(int(r["response_us"]) for r in rows))/1000:.3f} ms')
    if not complete or len(rows)<100 or len(comm)!=len(rows): print('NOT ACCEPTED: incomplete or insufficient data')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('logs', type=Path, nargs='+')
    for path in p.parse_args().logs:
        try: summarize(path)
        except (ValueError, KeyError, StopIteration) as e: p.error(f'{path}: invalid log: {e}')

if __name__=='__main__': main()
