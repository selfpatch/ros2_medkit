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
"""The quick run: the lane runs it makes and the one report of tables built from them."""
from __future__ import annotations

import json
from pathlib import Path

from benchmarks.scaler.load_gen import _LEVELS

NODE_COUNTS = '10,50,100,200'
TOPIC_COUNTS = (10, 20)
_GRAPH = {'services_per_node': 1, 'params_per_node': 3, 'msg_types': 3, 'msg_rate_hz': 2.0}
_WINDOW_S = 10
_FAULT_COUNTS = '1,4,16'

# What a recording buffers: the fault manager's own defaults (docs/config/fault-manager.rst).
RECORDING_NOTE = (
    'MCAP recording is `snapshots.rosbag.enabled` at the fault manager defaults: topics mode '
    '`entity`, so it subscribes to every topic on the graph and keeps the last 5 s '
    '(`duration_sec`) in a ring buffer capped at 256 MB (`max_buffer_mb`), and writes nothing '
    'until a fault. Each node publishes its topics in turn as std_msgs String, std_msgs Int32 '
    'and geometry_msgs Twist (`msg_types` 3): a node with 2 topics uses String and Int32, a '
    'node with 10 or 20 topics cycles through all three. The messages have empty default '
    'contents and go out at 2 Hz per topic, so the buffer is small; a real robot with large '
    'messages buffers more.')


def quick_runs():
    """Return the lane runs of the quick report, in order."""
    def timing(repeats=1):
        return {'duration': _WINDOW_S, 'interval': 1, 'repeats': repeats}

    runs = []
    for rosbag in (False, True):
        tag = 'rosbag' if rosbag else 'plain'
        runs.append({'lane': 'scaling', 'tag': f'nodes_{tag}',
                     'args': {'entities': NODE_COUNTS, 'refresh_ms': '30000',
                              'topics_per_node': 2, 'msg_types': 3, 'rosbag': rosbag,
                              **timing()}})
    for topics in TOPIC_COUNTS:
        for rosbag in (False, True):
            tag = 'rosbag' if rosbag else 'plain'
            runs.append({'lane': 'footprint', 'tag': f'topics{topics}_{tag}',
                         'args': {'entities': 50, 'topics_per_node': topics, 'load': 'off',
                                  'rosbag': rosbag, **_GRAPH, **timing()}})
    runs.append({'lane': 'load', 'args': {'entities': 50, 'duration': 20, 'interval': 1,
                                          'repeats': 1}})
    runs.append({'lane': 'fault', 'args': {'faults': _FAULT_COUNTS, 'pre_s': 5.0,
                                           'window_s': 20.0, 'interval': 0.2}})
    runs.append({'lane': 'disk', 'args': {'faults': '0,10', 'occurrences': '1',
                                          'rosbag_faults': 3, 'window_s': 8.0, 'idle_s': 0.0,
                                          'payload_bytes': 1024}})
    runs.append({'lane': 'jitter', 'args': {'duration': 30, 'repeats': 1, 'burst': 4}})
    return runs


def _read(run_dir, folder, name):
    path = Path(run_dir) / folder / name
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


def _lane_state(run_dir, folder, summary):
    """Return None when the lane ran and is complete, else a short note."""
    if summary is None:
        lane_dir = Path(run_dir) / folder
        errors = sorted(lane_dir.glob('*.error')) if lane_dir.is_dir() else []
        reason = errors[0].read_text().strip().splitlines()[-1] if errors else 'no result written'
        return f'the {folder} lane produced no result ({reason})'
    status = summary.get('status')
    if status not in (None, 'ok'):
        return f'the {folder} lane finished {status}'
    return None


def _resources(cell):
    """Return one table cell: gateway and fault manager memory and CPU."""
    if not cell or 'uss_kib_median' not in cell:
        return None
    if cell.get('fm_status') != 'ok' or 'fm_uss_kib_median' not in cell:
        return None  # a cell without a measured fault manager is not a result
    text = (f"gw {_mib(cell['uss_kib_median'])}, {cell['cpu_cores_median']:.2f} cores; "
            f"fm {_mib(cell['fm_uss_kib_median'])}, {cell['fm_cpu_cores_median']:.2f} cores")
    if not cell.get('steady', True):
        text += ' (not steady)'
    return text


def _table(header, rows):
    lines = ['| ' + ' | '.join(header) + ' |', '|' + '---|' * len(header)]
    lines += ['| ' + ' | '.join(row) + ' |' for row in rows]
    return lines


def _size_section(run_dir):
    """Return (lines, missing, meta) of the memory and CPU over the robot size."""
    scal = {t: _read(run_dir, f'scaling_nodes_{t}', 'summary.json') for t in ('plain', 'rosbag')}
    meta = _read(run_dir, 'scaling_nodes_plain', 'run_metadata.json')
    by_nodes = {t: {int(r.get('node_count', 0)): r for r in (s or {}).get('rows', [])}
                for t, s in scal.items()}
    missing = 0
    rows = []
    for nodes in [int(n) for n in NODE_COUNTS.split(',')]:
        cells = [_resources(by_nodes[t].get(nodes)) for t in ('plain', 'rosbag')]
        missing += sum(c is None for c in cells)
        listed = by_nodes['plain'].get(nodes, {}).get('entity_count', '?')
        rows.append([f'{nodes} nodes x 2 topics ({listed} entities listed)']
                    + [c or 'not measured' for c in cells])
    for topics in TOPIC_COUNTS:
        cells = []
        for t in ('plain', 'rosbag'):
            summary = _read(run_dir, f'footprint_topics{topics}_{t}', 'summary.json')
            cells.append(_resources((summary or {}).get('cell')))
        missing += sum(c is None for c in cells)
        rows.append([f'50 nodes x {topics} topics']
                    + [c or 'not measured' for c in cells])
    args = (meta or {}).get('args', {})
    lines = ['## 1. What do the gateway and the fault manager cost at my robot size?', '']
    lines += _table(['robot size', 'recording off', 'MCAP recording on'], rows)
    lines += ['']
    for t in ('plain', 'rosbag'):
        s = scal[t]
        lines.append(f"Growth with the node count, recording {'off' if t == 'plain' else 'on'}: "
                     f"{(s or {}).get('verdict') or 'not measured'}.")
    lines += ['', f'_Method: scaling lane (node counts, 2 topics per node) and footprint lane '
              f'(50 nodes, 10 and 20 topics per node), {_WINDOW_S} s window per cell after the '
              f"warm-up gate, {args.get('repeats', 1)} repeat(s), a fresh container per cell; "
              'memory is USS from /proc smaps_rollup, CPU from /proc stat deltas; each node '
              'also has 1 service and 3 parameters. The 50-node row of the topics series is '
              'the 50-node point of the scaling lane; the growth fit covers the node counts '
              'only. ' + RECORDING_NOTE + ' The right-hand column is the standing cost of '
              'recording: the fault manager buffers the window all the time._', '',
              host_line(meta), '']
    return lines, int(missing > 0), meta


def _requests_section(run_dir):
    s = _read(run_dir, 'load', 'summary.json')
    meta = _read(run_dir, 'load', 'run_metadata.json')
    cells = {c.get('level'): c for c in (s or {}).get('cells', [])}
    rows, missing = [], 0
    for level in ('off', *_LEVELS):
        c = cells.get(level)
        if level == 'off':
            clients = 'no load'
        else:
            workers, rate, sse = _LEVELS[level]
            clients = f'{workers} clients x {rate:g}/s, {sse} streams'
        if c is None or 'uss_kib_median' not in c or (
                level != 'off' and 'p50_ms' not in c):
            rows.append([level, clients] + ['not measured'] * 4)
            missing += 1
            continue
        if level == 'off':
            rows.append([level, clients, '-', '-', '-',
                         f"{c['cpu_cores_median']:.2f} cores, {_mib(c['uss_kib_median'])}"])
            continue
        failed = f"{c.get('error_count', 0)} of {c.get('request_count', 0)}"
        streams = f" ({c.get('sse_open', '?')} streams open)" if c.get('sse_requested') else ''
        rows.append([level, clients + streams, f"{c['p50_ms']:.1f} ms",
                     f"{c['p95_ms']:.1f} ms", failed,
                     f"{c['cpu_cores_median']:.2f} cores, {_mib(c['uss_kib_median'])}"])
    lines = ['## 2. How many requests does the gateway serve, and at what latency?', '']
    lines += _table(['level', 'load', 'p50', 'p95', 'requests failed', 'gateway CPU, memory'],
                    rows)
    args = (meta or {}).get('args', {})
    note = _lane_state(run_dir, 'load', s)
    lines += ['', '_Method: load lane, in-container HTTP clients, each cycling through GET '
              '/components, /apps and /areas (the heavy and xheavy levels add the data of the '
              f"first component), {args.get('repeats', 1)} repeat(s) of "
              f"{args.get('duration', '?')} s per "
              'level after the warm-up gate, each in a fresh container, counted from the start '
              'of the window; the gateway runs with room for the event streams; graph of 50 '
              'nodes x 2 topics.' + (f' ({note}.)' if note else '') + '_', '', host_line(meta), '']
    return lines, int(missing > 0), meta


def _faults_section(run_dir):
    fs = _read(run_dir, 'fault', 'summary.json')
    ds = _read(run_dir, 'disk', 'summary.json')
    meta = _read(run_dir, 'fault', 'run_metadata.json')
    rows_by = {(r.get('n'), r.get('mode')): r for r in (fs or {}).get('rows', [])
               if r.get('status') == 'ok'}
    rows, missing = [], 0
    for n in [int(x) for x in _FAULT_COUNTS.split(',')]:
        for mode, label in (('data', 'snapshots only'), ('rosbag', 'MCAP recording')):
            r = rows_by.get((n, mode))
            if r is None:
                rows.append([str(n), label] + ['not measured'] * 4)
                missing += 1
                continue
            got = str(r['rosbag_got']) if mode == 'rosbag' else '-'
            rows.append([str(n), label,
                         f"{r['peak_uss_delta_mib']:.1f} MiB, {r['peak_cpu_cores']:.2f} cores",
                         f"{r['fm_peak_uss_delta_mib']:.1f} MiB, "
                         f"{r['fm_peak_cpu_cores']:.2f} cores",
                         got, 'yes' if r['recovered'] else 'no'])
    seq = next((x for x in (ds or {}).get('rosbag', [])
                if x['variant'].startswith('sequential')), None)
    per_fault = seq['growth'].get('rosbag_bytes_per_fault') if seq else None
    lines = ['## 3. What does a burst of faults cost?', '']
    lines += _table(['faults at once', 'capture', 'gateway peak', 'fault manager peak',
                     'recordings written', 'memory back to baseline'], rows)
    if per_fault is None:
        missing += 1
        lines += ['', 'Disk per recording: not measured.']
    else:
        lines += ['', f'Disk: a recording costs {_kib_b(per_fault)} per fault.']
    marginal = (ds or {}).get('distinct_marginal_bytes')
    if marginal is not None:
        lines[-1] = (lines[-1][:-1]
                     + f' and the fault store {_kib_b(marginal)} per additional fault code.')
    notes = [n for n in (_lane_state(run_dir, 'fault', fs),
                         _lane_state(run_dir, 'disk', ds) if ds else None) if n]
    lines += ['', '_Method: fault lane (fresh container per cell, faults reported at once, peaks '
              'over a 20 s window sampled every 0.2 s, relative to the baseline before the burst; '
              'peaks are the largest rise of USS and the highest CPU) and disk lane (store and '
              'rosbag directory sizes before and after, fresh container per scenario). '
              'Recording is on in the fault manager at its defaults. Recordings written counts '
              'bag files: faults that confirm while a recording is open share its bag.'
              + (f" ({'; '.join(notes)}.)" if notes else '') + '_', '', host_line(meta), '']
    return lines, int(missing > 0), meta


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


def _above(medkit, control):
    """Return True when Medkit's p99 is above the control's (unknown counts as above)."""
    if medkit['p99'] is None or control['p99'] is None:
        return True
    return medkit['p99'] > control['p99']


def _jitter_section(run_dir):
    s = _read(run_dir, 'jitter', 'summary.json')
    meta = _read(run_dir, 'jitter', 'run_metadata.json')
    rows = (s or {}).get('rows') or []
    alone, drivers, medkit = (_jitter_pick(rows, p) for p in ('baseline', 'harness', 'Medkit'))
    lines = ['## 4. Does Medkit delay time-critical nodes?', '']
    if not (alone and drivers and medkit):
        why = _lane_state(run_dir, 'jitter', s) or 'a scenario is missing'
        return lines + [f'Not measured: {why}.', '', host_line(meta), ''], 1, meta
    params = (s or {}).get('params', {})
    sentence = ('A 1 ms SCHED_FIFO timer thread wakes with a 99th percentile latency of '
                f'{_p99(alone)} alone, {_p99(drivers)} next to the load drivers '
                f'without Medkit and {_p99(medkit)} next to Medkit under the same load '
                f"(worst case {alone['max']}, {drivers['max']} and {medkit['max']} us); ")
    if _above(medkit, drivers):
        sentence += 'the difference between the last two is what Medkit adds.'
    else:
        sentence += ('Medkit is not above the control, so no added latency was measured on '
                     'this host; the difference between the two is run-to-run spread.')
    if not (s or {}).get('preempt_rt'):
        sentence += (' The kernel is not PREEMPT_RT, so this shows the scheduling cost of '
                     'Medkit on this host and is not a real-time guarantee.')
    note = _lane_state(run_dir, 'jitter', s)
    lines += [sentence + (f' ({note}.)' if note else ''), '',
              '_Method: jitter lane, cyclictest `-p 80 -i 1000` pinned to CPU '
              f"{params.get('cpu', '?')} for {params.get('duration_s', '?')} s per scenario, "
              'fresh container each; the load is repeated fault bursts plus 32 HTTP clients '
              'and 4 event streams._', '', host_line(meta), '']
    return lines, 0, meta


def build_report(run_dir, commit, wall_s):
    """Return the quick report text and the number of tables that are not filled."""
    lines = ['# Medkit benchmark - quick report', '',
             f'_Tree: {commit}. Run time {wall_s / 60:.0f} min. Short runs: use them to size a '
             'robot, not to compare builds. Every lane has its own report in a folder next to '
             'this file._', '']
    missing = 0
    for section in (_size_section, _requests_section, _faults_section, _jitter_section):
        part, gap, _ = section(run_dir)
        lines += part
        missing += gap
    return '\n'.join(lines) + '\n', missing
