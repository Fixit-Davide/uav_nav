#!/usr/bin/env python3
"""Compare a candidate's benchmark suite with a baseline's and pass or fail it (gate.yaml).

usage: compare.py BASE CANDIDATE [--gate gate.yaml] [--markdown]

BASE and CANDIDATE are run_suite.sh output directories (one subdirectory per world). Only
worlds both have are compared. Prints a table per world, then the checks; exits with 1 when a
check fails, 2 when there is nothing to compare.

The checks ask whether the candidate is worse than the run-to-run spread explains. The unit
is the run, not the leg or the contact: a run that goes wrong misses all its remaining legs and
can pile up a dozen contacts, so legs and contacts are not independent of each other.
- failed tours: runs that missed a goal or whose stack died, Fisher's exact test, one-sided;
- contacts per run: the means compared with a permutation test (10000 shuffles, fixed seed);
- tour time: completed tours divided by the baseline's median for their world, medians
  compared with a permutation test, and the slowdown must also exceed max_slowdown;
- crashes: runs where a stack process died, more than the baseline.
- near misses per run (within 0.7 m): reported as worse or better, never failing: five times
  as frequent as contacts, so a change in how close the drone gets shows in them first.
The same tests the other way round mark what got better. Within each world the failed-tour
and tour-time tests only warn, at per_world_alpha: a world has too few runs to fail on (add
runs of that world to settle it). Runs whose simulation fell below min_rtf of real time are warned about too.
Runs the simulation itself broke (run_one.sh records them apart, in infra.jsonl, and
run_suite.sh flies them again) are not results of either side.
"""
import argparse
import json
import math
import random
import statistics
import sys
from pathlib import Path

import yaml


def load(d):
    """{world: [result rows whose setup worked]}: a run whose stack died before the tour's
    end has no result ('run' null) but counts, as a failed tour and a crash."""
    out = {}
    for f in sorted(Path(d).glob('*/results.jsonl')):
        rows = [json.loads(line) for line in f.read_text().splitlines() if line.strip()]
        out[f.parent.name] = [r for r in rows if r.get('setup_ok') and not r.get('infra')]
    return out


def fisher_greater(miss_b, n_b, miss_c, n_c):
    """P(the candidate misses at least miss_c of n_c) when both miss at the same rate."""
    k, n = miss_b + miss_c, n_b + n_c
    if k == 0:
        return 1.0
    total = math.comb(n, k)
    return sum(math.comb(n_c, x) * math.comb(n_b, k - x)
               for x in range(miss_c, min(k, n_c) + 1)) / total


def permutation_greater(base, cand, stat=statistics.median, shuffles=10000):
    """P(stat(cand) - stat(base) at least as large) when the labels do not matter."""
    if not base or not cand:
        return 1.0
    observed = stat(cand) - stat(base)
    pool = list(base) + list(cand)
    rng = random.Random(1)
    hits = 0
    for _ in range(shuffles):
        rng.shuffle(pool)
        if stat(pool[len(base):]) - stat(pool[:len(base)]) >= observed - 1e-12:
            hits += 1
    return (hits + 1) / (shuffles + 1)


def stats(rows):
    runs = [r['run'] for r in rows if r.get('run')]   # the tours flown to the end
    contacts = [r['mover_contacts'] + r['static_contacts'] for r in runs]
    return {
        'runs': len(rows),
        'failed': sum(1 for r in rows if not r.get('run') or r['run']['reached'] < r['run']['legs']),
        'legs': sum(r['legs'] for r in runs),
        'missed': sum(r['legs'] - r['reached'] for r in runs),
        'contacts': contacts,
        'near': sum(r['mover_near_misses'] + r['static_near_misses'] for r in runs),
        'near_runs': [r['mover_near_misses'] + r['static_near_misses'] for r in runs],
        'times': [r['time_s'] for r in runs if r['reached'] == r['legs']],
        'crashed': sum(r['died'] > 0 for r in rows),
        'recoveries': [r['recoveries'] for r in rows],
        'rtf': [r['rtf'] for r in runs if r.get('rtf') is not None],
        'map_ms': [r['map_insert_ms'] for r in rows if r.get('map_insert_ms') is not None],
        # inspection worlds: the share of the structure inspected, per completed-or-not tour
        'coverage': [r['inspection']['coverage'] for r in runs if r.get('inspection')],
        'err_h': [r['est_err_h_rms'] for r in runs if r.get('est_err_h_rms') is not None],
    }


def med(v, fmt='{:.1f}'):
    return fmt.format(statistics.median(v)) if v else '-'


def table(rows, header, markdown):
    if markdown:
        lines = ['| ' + ' | '.join(header) + ' |', '|' + '---|' * len(header)]
        lines += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
        return '\n'.join(lines)
    widths = [max(len(str(r[i])) for r in [header] + rows) for i in range(len(header))]
    fmt = lambda r: '  '.join(str(c).ljust(w) for c, w in zip(r, widths))  # noqa: E731
    return '\n'.join([fmt(header), fmt(['-' * w for w in widths])] + [fmt(r) for r in rows])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('base')
    ap.add_argument('candidate')
    ap.add_argument('--gate', default=str(Path(__file__).with_name('gate.yaml')))
    ap.add_argument('--markdown', action='store_true')
    a = ap.parse_args()
    gate = yaml.safe_load(Path(a.gate).read_text())
    alpha = gate['alpha']
    world_alpha = gate.get('per_world_alpha', alpha)
    base, cand = load(a.base), load(a.candidate)
    worlds = [w for w in base if w in cand and base[w] and cand[w]]
    if not worlds:
        print('nothing to compare: no world has runs on both sides')
        return 2

    rows, warnings = [], []
    sb_all, sc_all = [], []
    norm_b, norm_c = [], []
    for w in worlds:
        sb, sc = stats(base[w]), stats(cand[w])
        sb_all.append(sb)
        sc_all.append(sc)
        ref = statistics.median(sb['times']) if sb['times'] else None
        if ref:
            norm_b += [t / ref for t in sb['times']]
            norm_c += [t / ref for t in sc['times']]
        # The same tests within the world: too few runs to fail on (with five worlds, one
        # of them would come out worse by chance alone far too often), so a warning to look
        # at, or to settle with more runs of that world. Each at per_world_alpha: two suites
        # of the same code (main 8985d6b, 2026-12-06) had world medians 25 % apart, and at
        # alpha in every world four suites in ten would warn by chance.
        p = fisher_greater(sb['failed'], sb['runs'], sc['failed'], sc['runs'])
        if p < world_alpha:
            warnings.append(f'{w}: more failed tours ({sc["failed"]}/{sc["runs"]} vs '
                            f'{sb["failed"]}/{sb["runs"]}, p {p:.3f})')
        if ref and sc['times']:
            slow = statistics.median(sc['times']) / ref - 1
            p = permutation_greater(sb['times'], sc['times'])
            if p < world_alpha and slow > gate['tour_time']['max_slowdown']:
                warnings.append(f'{w}: tours {slow:.0%} slower (median, p {p:.3f})')
        for name, s in (('base', sb), ('candidate', sc)):
            rows.append([w if name == 'base' else '', name, s['runs'], s['failed'],
                         f"{s['legs'] - s['missed']}/{s['legs']}", med(s['times']),
                         sum(s['contacts']), s['near'], med(s['recoveries'], '{:.0f}'), s['crashed'],
                         f"{min(s['rtf']):.2f}" if s['rtf'] else '-', med(s['map_ms'], '{:.0f}'),
                         med([100 * c for c in s['coverage']], '{:.0f}'), med(s['err_h'], '{:.2f}')])
    print(table(rows, ['world', 'side', 'runs', 'failed tours', 'goals', 'tour [s]', 'contacts', 'near misses',
                       'recoveries/run', 'crashed', 'lowest rtf', 'map ms/scan', 'coverage %',
                       'est. err h [m]'], a.markdown))
    print()

    tot = lambda ss, k: sum((s[k] for s in ss), [] if k == 'contacts' else 0)  # noqa: E731
    keys = ('runs', 'failed', 'legs', 'missed', 'contacts', 'crashed')
    B = {k: tot(sb_all, k) for k in keys}   # contacts: the per-run lists, joined
    C = {k: tot(sc_all, k) for k in keys}
    B['near_runs'] = sum((s['near_runs'] for s in sb_all), [])
    C['near_runs'] = sum((s['near_runs'] for s in sc_all), [])
    checks = []

    def verdict(p_worse, p_better, large=True):
        if p_worse < alpha and large:
            return 'FAIL'
        if p_better < alpha:
            return 'better'
        return 'pass'

    pw = fisher_greater(B['failed'], B['runs'], C['failed'], C['runs'])
    pb = fisher_greater(C['failed'], C['runs'], B['failed'], B['runs'])
    checks.append(['failed tours', f"{B['failed']}/{B['runs']}", f"{C['failed']}/{C['runs']}",
                   f'{pw:.3f}', verdict(pw, pb)])

    mean = statistics.fmean
    pw = permutation_greater(B['contacts'], C['contacts'], mean)
    pb = permutation_greater([-x for x in B['contacts']], [-x for x in C['contacts']], mean)
    per_run = lambda s: mean(s['contacts']) if s['contacts'] else 0.0  # noqa: E731
    checks.append(['contacts per run', f'{per_run(B):.2f}', f'{per_run(C):.2f}', f'{pw:.3f}',
                   verdict(pw, pb)])

    # Near misses (within 0.7 m) come five times as often as contacts: a change in how close
    # the drone gets shows in them long before contacts can (a 50 % cut: seen in 85 % of
    # suites against 29 % for contacts, same-code pair of 2026-12-06). Reported, never failing.
    pw = permutation_greater(B['near_runs'], C['near_runs'], mean)
    pb = permutation_greater([-x for x in B['near_runs']], [-x for x in C['near_runs']], mean)
    nr = lambda v: mean(v) if v else 0.0  # noqa: E731
    near_verdict = 'worse' if pw < alpha else 'better' if pb < alpha else 'pass'
    checks.append(['near misses per run (not gated)', f"{nr(B['near_runs']):.2f}",
                   f"{nr(C['near_runs']):.2f}", f'{pw:.3f}', near_verdict])

    slowdown = statistics.median(norm_c) - statistics.median(norm_b) if norm_b and norm_c else 0.0
    pw = permutation_greater(norm_b, norm_c)
    pb = permutation_greater([-x for x in norm_b], [-x for x in norm_c])
    checks.append(['tour time (/ base median)', med(norm_b, '{:.2f}'), med(norm_c, '{:.2f}'),
                   f'{pw:.3f}', verdict(pw, pb, slowdown > gate['tour_time']['max_slowdown'])])

    # Inspection coverage (inspection worlds only): lower than the baseline's fails.
    cov_b = sum((s['coverage'] for s in sb_all), [])
    cov_c = sum((s['coverage'] for s in sc_all), [])
    if cov_b and cov_c:
        pw = permutation_greater([-x for x in cov_b], [-x for x in cov_c], mean)
        pb = permutation_greater(cov_b, cov_c, mean)
        drop = mean(cov_b) - mean(cov_c)
        checks.append(['inspection coverage', f'{mean(cov_b):.1%}', f'{mean(cov_c):.1%}',
                       f'{pw:.3f}', verdict(pw, pb, drop > gate.get('coverage', {}).get('max_drop', 0.02))])
    # The localisation's error against the true pose: reported, never failing (a change of
    # estimator is judged by what it does to the checks above).
    eb = sum((s['err_h'] for s in sb_all), [])
    ec = sum((s['err_h'] for s in sc_all), [])
    if eb and ec:
        pw = permutation_greater(eb, ec)
        pb = permutation_greater([-x for x in eb], [-x for x in ec])
        checks.append(['estimate error h rms [m] (not gated)', med(eb, '{:.2f}'), med(ec, '{:.2f}'),
                       f'{pw:.3f}', 'worse' if pw < alpha else 'better' if pb < alpha else 'pass'])

    checks.append(['runs with a crash', B['crashed'], C['crashed'], '-',
                   'FAIL' if C['crashed'] > B['crashed'] else 'pass'])
    print(table(checks, ['check', 'base', 'candidate', 'p (worse)', 'result'], a.markdown))

    t = gate.get('targets', {})
    if t:
        print()
        for name, s in (('base', B), ('candidate', C)):
            rate = (s['legs'] - s['missed']) / s['legs'] if s['legs'] else 0.0
            print(f"targets, {name}: goals {rate:.1%} (target {t['goal_rate']:.0%}: "
                  f"{'met' if rate >= t['goal_rate'] else 'not met'}), contacts per run "
                  f"{per_run(s):.2f} (target {t['contacts_per_run']}: "
                  f"{'met' if per_run(s) <= t['contacts_per_run'] else 'not met'})")

    # A run whose simulation fell behind real time gave the stack more time to compute than
    # it has on a vehicle: too many slots at once, or a busy machine.
    for name, d in (('base', base), ('candidate', cand)):
        slow = [r['run']['rtf'] for w in worlds for r in d[w]
                if r.get('run') and r['run'].get('rtf') is not None
                and r['run']['rtf'] < gate.get('min_rtf', 0.9)]
        if slow:
            warnings.append(f'{name}: {len(slow)} run(s) below {gate.get("min_rtf", 0.9)} of real '
                            f'time (lowest {min(slow):.2f}): fewer slots (BENCH_SLOTS)')
    if warnings:
        print()
        print('warnings (do not fail the gate):')
        for line in warnings:
            print(f'  {line}')
    failed = [c[0] for c in checks if c[-1] == 'FAIL']
    print()
    verdict_line = 'FAIL (' + ', '.join(failed) + ')' if failed else 'PASS'
    if not failed and warnings:
        verdict_line += f' with {len(warnings)} warning(s)'
    print(f'GATE: {verdict_line}')
    return 1 if failed else 0


sys.exit(main())
