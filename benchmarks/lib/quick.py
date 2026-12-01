# Copyright 2026 bburda
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The quick run: short settings for each lane and the one report that answers the questions."""
from __future__ import annotations

import json
from pathlib import Path

from benchmarks.scaler.load_gen import _LEVELS

# Short settings for the lanes the quick run executes, in the order it runs them.
QUICK_LANES = {
    'footprint': {'duration': 30, 'interval': 1, 'repeats': 2},
    'load': {'duration': 30, 'interval': 1, 'repeats': 1},
    'fault': {'faults': '4', 'pre_s': 5.0, 'window_s': 30.0, 'interval': 0.2},
    'disk': {'faults': '0,10', 'occurrences': '1', 'rosbag_faults': 3, 'window_s': 10.0,
             'idle_s': 0.0, 'payload_bytes': 1024},
    'jitter': {'duration': 30, 'repeats': 1, 'burst': 4},
    'churn': {'duration': 90, 'interval': 2, 'churn_sec': 2.0, 'churn_count': 10},
}


def _read(run_dir, lane, name):
    path = Path(run_dir) / lane / name
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text())
    except ValueError:
        return None


def _mib(kib):
    return f'{kib / 1024:.1f} MiB'


def _kib_b(n):
    return f'{n / 1024:.1f} KiB'


def host_line(meta):
    """Return the host and load line of one lane, from its run_metadata.json."""
    if not meta:
        return '_Host: not recorded._'
    load = meta.get('host_load1')
    load_txt = f'{load:.1f}' if isinstance(load, (int, float)) else '?'
    high = (' (above the core count: the numbers are not comparable to a clean run)'
            if meta.get('high_host_load') else '')
    mem_kb = meta.get('mem_total_kb')
    mem = f', {mem_kb // 1024 // 1024} GiB' if mem_kb else ''
    return (f"_Host: {meta.get('cpu_model', '?')} x{meta.get('nproc', '?')}{mem}, "
            f"kernel {meta.get('kernel', '?')}, "
            f'load1 {load_txt} at the end of the lane{high}._')


def _graph_text(size):
    return (f"{size.get('entities', '?')} nodes (per node: topics "
            f"{size.get('topics_per_node', '?')}, services {size.get('services_per_node', '?')}, "
            f"parameters {size.get('params_per_node', '?')}), topics at "
            f"{size.get('msg_rate_hz', '?')} Hz")


def _unanswered(why):
    return f'Not measured: {why}.'


def _lane_state(run_dir, lane, summary):
    """Return None when the lane ran and is complete, else a short note."""
    if summary is None:
        lane_dir = Path(run_dir) / lane
        errors = sorted(lane_dir.glob('*.error')) if lane_dir.is_dir() else []
        reason = errors[0].read_text().strip().splitlines()[-1] if errors else 'no result written'
        return f'the {lane} lane produced no result ({reason})'
    status = summary.get('status')
    if status not in (None, 'ok'):
        return f'the {lane} lane finished {status}'
    return None


def _with_note(sentence, method, note):
    return sentence + (f' ({note}.)' if note else '') + '\n\n' + method


def answer_footprint(run_dir):
    """Answer: memory and CPU of the gateway and the fault manager."""
    s = _read(run_dir, 'footprint', 'summary.json')
    meta = _read(run_dir, 'footprint', 'run_metadata.json')
    cell = (s or {}).get('cell') or {}
    if 'uss_kib_median' not in cell:
        return _unanswered(_lane_state(run_dir, 'footprint', s) or 'no sample'), False, meta
    args = (meta or {}).get('args', {})
    size = args.get('size', {})
    sentence = (f"With a graph of {cell.get('entity_count', '?')} discovered entities the "
                f"gateway uses {_mib(cell['uss_kib_median'])} of memory and "
                f"{cell['cpu_cores_median']:.2f} CPU cores")
    if cell.get('fm_status') == 'ok':
        sentence += (f", the fault manager {_mib(cell['fm_uss_kib_median'])} and "
                     f"{cell['fm_cpu_cores_median']:.2f} cores, together "
                     f"{_mib(cell['sum_uss_kib_median'])} and "
                     f"{cell['sum_cpu_cores_median']:.2f} cores "
                     f"({cell['sum_num_threads_median']:.0f} threads).")
    else:
        sentence += f"; the fault manager was not measured ({cell.get('fm_status', 'absent')})."
    method = (f"_Method: footprint lane, {args.get('repeats', '?')} fresh container(s) x "
              f"{args.get('duration', '?')} s after the warm-up gate, "
              f"{cell.get('steady_count', '?')} repeats steady; memory is USS (private pages) "
              'from /proc smaps_rollup, CPU from /proc stat deltas, median over steady '
              f'repeats. Graph: {_graph_text(size)}._')
    return _with_note(sentence, method, _lane_state(run_dir, 'footprint', s)), True, meta


def _jitter_pick(rows, prefix):
    sel = [r for r in rows if r['scenario'].startswith(prefix)]
    if not sel:
        return None
    p99 = sorted(r['p99_us'] for r in sel if r.get('p99_us') is not None)
    return {'p99': p99[len(p99) // 2] if p99 else None,
            'lower': any(r.get('p99_lower_bound') for r in sel),
            'max': max(r['max_us'] for r in sel)}


def _p99(row):
    if row['p99'] is None:
        return 'unknown'
    return f"{'>=' if row['lower'] else ''}{row['p99']} us"


def answer_jitter(run_dir):
    """Answer: does Medkit delay a time-critical thread."""
    s = _read(run_dir, 'jitter', 'summary.json')
    meta = _read(run_dir, 'jitter', 'run_metadata.json')
    rows = (s or {}).get('rows') or []
    alone, drivers, medkit = (_jitter_pick(rows, p) for p in ('baseline', 'harness', 'Medkit'))
    if not (alone and drivers and medkit):
        why = _lane_state(run_dir, 'jitter', s) or 'a scenario is missing'
        return _unanswered(why), False, meta
    params = (s or {}).get('params', {})
    sentence = ('A 1 ms SCHED_FIFO timer thread wakes with a 99th percentile latency of '
                f'{_p99(alone)} alone, {_p99(drivers)} next to the load drivers '
                f'without Medkit and {_p99(medkit)} next to Medkit under the same load '
                f"(worst case {alone['max']}, {drivers['max']} and {medkit['max']} us); the "
                'difference between the last two is what Medkit adds.')
    if not (s or {}).get('preempt_rt'):
        sentence += (' The kernel is not PREEMPT_RT, so this shows the scheduling cost of '
                     'Medkit on this host and is not a real-time guarantee.')
    method = ('_Method: jitter lane, cyclictest `-p 80 -i 1000` pinned to CPU '
              f"{params.get('cpu', '?')} for {params.get('duration_s', '?')} s per scenario, "
              'fresh container each; the load is repeated fault bursts plus 32 HTTP clients._')
    return _with_note(sentence, method, _lane_state(run_dir, 'jitter', s)), True, meta


def answer_load(run_dir):
    """Answer: how many HTTP clients the gateway serves, and at what latency."""
    s = _read(run_dir, 'load', 'summary.json')
    meta = _read(run_dir, 'load', 'run_metadata.json')
    cells = {c.get('level'): c for c in (s or {}).get('cells', [])}
    if not all(k in cells for k in ('off', 'light', 'heavy')) or any(
            'p50_ms' not in cells[k] for k in ('light', 'heavy') if k in cells):
        why = _lane_state(run_dir, 'load', s) or 'a load level is missing'
        return _unanswered(why), False, meta
    parts = []
    for level in ('light', 'heavy'):
        workers, rate, sse = _LEVELS[level]
        c = cells[level]
        streams = (f" plus {sse} event streams ({c.get('sse_open', '?')} held open)"
                   if sse else '')
        parts.append(f'{workers} clients at {rate:g} requests/s each{streams}: median latency '
                     f"{c['p50_ms']:.1f} ms, 95th percentile {c['p95_ms']:.1f} ms, "
                     f"{c.get('error_count', 0)} of {c.get('request_count', 0)} requests failed "
                     f"({c.get('error_rate', 0.0):.1%}), gateway "
                     f"{c['cpu_cores_median']:.2f} cores and {_mib(c['uss_kib_median'])}")
    idle = cells['off']
    sentence = (f'The gateway serves {parts[0]}; and {parts[1]} (idle gateway: '
                f"{idle['cpu_cores_median']:.2f} cores, {_mib(idle['uss_kib_median'])}).")
    args = (meta or {}).get('args', {})
    method = ('_Method: load lane, in-container HTTP clients on /components, /apps and /areas, '
              f"{args.get('repeats', '?')} repeat(s) of {args.get('duration', '?')} s per "
              'level, each in a fresh container after the warm-up gate; latency percentiles '
              'over every request of the window._')
    return _with_note(sentence, method, _lane_state(run_dir, 'load', s)), True, meta


def answer_faults(run_dir):
    """Answer: what a burst of faults with recordings costs in memory, CPU and disk."""
    fs = _read(run_dir, 'fault', 'summary.json')
    ds = _read(run_dir, 'disk', 'summary.json')
    meta = _read(run_dir, 'fault', 'run_metadata.json')
    rows = [r for r in (fs or {}).get('rows', []) if r.get('status') == 'ok']
    rb = [r for r in rows if r['mode'] == 'rosbag']
    if not rb:
        why = _lane_state(run_dir, 'fault', fs) or 'no burst with recording'
        return _unanswered(why), False, meta
    r = rb[-1]
    back = 'returned to its baseline' if r['recovered'] else 'did not return to its baseline'
    sentence = (f"A burst of {r['n']} faults with rosbag recording enabled raises the memory of "
                'the gateway and the fault manager by at most '
                f"{r['sum_peak_uss_delta_mib']:.1f} MiB and their CPU to at most "
                f"{r['sum_peak_cpu_cores']:.2f} cores; capture takes "
                f"{r['capture_duration_s']:.1f} s, {r['rosbag_got']} of {r['n']} faults got "
                f'their own recording, and memory {back} '
                f"(fault manager residual {r['fm_residual_mib']:.1f} MiB).")
    disk_ok = False
    seq = next((x for x in (ds or {}).get('rosbag', [])
                if x['variant'].startswith('sequential')), None)
    marginal = (ds or {}).get('distinct_marginal_bytes')
    per_fault = seq['growth'].get('rosbag_bytes_per_fault') if seq else None
    if per_fault is not None:
        disk_ok = True
        sentence += f' On disk a recording costs {_kib_b(per_fault)} per fault'
        if marginal is not None:
            sentence += f' and the fault store {_kib_b(marginal)} per additional fault code'
        sentence += '.'
    else:
        why = _lane_state(run_dir, 'disk', ds) or 'no rosbag row'
        sentence += f' The disk cost was not measured ({why}).'
    method = ('_Method: fault lane (fresh container per cell, faults reported at once, memory '
              'and CPU sampled every 0.2 s for 30 s, peaks relative to the baseline before the '
              'burst) and disk lane (store and rosbag directory sizes before and after, fresh '
              'container per scenario)._')
    notes = [n for n in (_lane_state(run_dir, 'fault', fs),
                         _lane_state(run_dir, 'disk', ds) if ds else None) if n]
    return _with_note(sentence, method, '; '.join(notes)), disk_ok, meta


def answer_growth(run_dir):
    """Answer: does memory grow over time."""
    s = _read(run_dir, 'churn', 'summary.json')
    meta = _read(run_dir, 'churn', 'run_metadata.json')
    if not s or s.get('status') != 'ok' or 'static' not in s:
        why = (s or {}).get('reason') or _lane_state(run_dir, 'churn', s) or 'no result'
        return _unanswered(why), False, meta
    st, ch = s['static'], s['churn']
    window = (meta or {}).get('args', {}).get('duration', '?')
    sentence = (f"Over a {window} s window the gateway's memory slope is "
                f"{st.get('uss_slope_b_s', 0):.0f} B/s on a static graph "
                f"[95% CI {st.get('uss_slope_lo95', 0):.0f}, "
                f"{st.get('uss_slope_hi95', 0):.0f}] and "
                f"{ch.get('uss_slope_b_s', 0):.0f} B/s while the graph keeps changing; the "
                f"leak gate says: {s.get('verdict', '?')}. A window this short only screens: "
                'run the `heap` lane for 30 minutes or more for a leak verdict.')
    method = ('_Method: churn lane, USS slope over the steady window with an '
              'autocorrelation-corrected confidence interval; static graph as the control, '
              'churning graph recycles 10 nodes every 2 s at a constant node count._')
    return sentence + '\n\n' + method, True, meta


QUESTIONS = (
    ('How much memory and CPU do the gateway and the fault manager take?', answer_footprint),
    ('Does Medkit delay time-critical nodes?', answer_jitter),
    ('How many HTTP clients does it serve, and at what latency?', answer_load),
    ('What does a burst of faults with recordings cost in memory, CPU and disk?',
     answer_faults),
    ('Does memory grow over a long run?', answer_growth),
)


def build_report(run_dir, size, commit):
    """Return the quick report text and the number of questions left unanswered."""
    lines = ['# Medkit benchmark - quick report', '',
             f'_Tree: {commit}. Simulated robot: {_graph_text(size)}. '
             'Every lane has its own report in a folder next to this file. Short runs: use '
             'them to size a robot, not to compare builds._', '']
    missing = 0
    for i, (question, answer) in enumerate(QUESTIONS, 1):
        text, ok, meta = answer(run_dir)
        missing += 0 if ok else 1
        lines += [f'## {i}. {question}', '', text, '', host_line(meta), '']
    return '\n'.join(lines) + '\n', missing
