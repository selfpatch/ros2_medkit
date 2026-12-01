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
"""Benchmark harness CLI for the ros2_medkit gateway."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import statistics
import subprocess
import time

from benchmarks.lib import disk
from benchmarks.lib import docker_helpers as dh
from benchmarks.lib import extras, jitter, quick, report, runmeta, runner, sampler
from benchmarks.lib.config_sweep import apply_override_at, OVERRIDE_ROOT
from benchmarks.lib.fault_injector import build_fault_rows, inject_faults
from benchmarks.lib.leak_parse import parse_heaptrack_summary, parse_memcheck_summary
from benchmarks.lib.metrics import slope_ci95
from benchmarks.scaler import load_gen
import yaml

REPO = Path(__file__).resolve().parents[1]
RESULTS = Path(__file__).resolve().parent / 'results'
GATEWAY_PORT = 8080
SUBSTRATE = 'synthetic'
# The gateway's own default (gateway_params.yaml), used when no refresh is set.
DEFAULT_REFRESH_MS = 30000
# The range the gateway accepts for refresh_interval_ms; it falls back to the default outside.
MIN_REFRESH_MS, MAX_REFRESH_MS = 100, 60000

SYN_COMPOSE = str(Path(__file__).resolve().parent / 'profiles' / 'synthetic.compose.yml')
# Fault lane uses a dedicated service in the same compose file.
_FAULT_SERVICE = 'bench-fault'
_FAULT_PROC = 'gateway_node'
_DEFAULT_FAULTS = '1,2,4,8,16'


def _refresh_list(text):
    """Argparse type: comma-separated gateway refresh intervals in the gateway's range."""
    for part in text.split(','):
        try:
            value = int(part)
        except ValueError:
            raise argparse.ArgumentTypeError(f'{part!r} is not an integer') from None
        if not MIN_REFRESH_MS <= value <= MAX_REFRESH_MS:
            raise argparse.ArgumentTypeError(
                f'{value} ms is outside the gateway range {MIN_REFRESH_MS}-{MAX_REFRESH_MS} ms')
    return text


def _positive_float(text):
    value = float(text)
    if value <= 0:
        raise argparse.ArgumentTypeError(f'{text} must be greater than 0')
    return value


def load_env(level):
    """Environment that makes the gateway accept the level's SSE streams."""
    streams = load_gen._LEVELS.get(level, (0, 0, 0))[2]
    return {'BENCH_SSE_CLIENTS': str(streams)} if streams else {}


def _run_dir(root, lane):
    d = (root or RESULTS / time.strftime('%Y%m%d-%H%M%S')) / lane
    d.mkdir(parents=True, exist_ok=True)
    return d


def _resolve_root(args, root):
    """Resolve the run-dir root for a lane.

    An explicit ``root`` (internal callers like cmd_all) wins; otherwise the
    global ``--run-dir`` is honored so several lane invocations write into ONE
    shared run dir (CI runs scaling and footprint as separate processes and then
    compares them together); otherwise None -> a fresh timestamped dir per lane.
    """
    if root is not None:
        return root
    rd = getattr(args, 'run_dir', None)
    return (RESULTS / rd) if rd else None


def _strip(cell):
    # Drop non-numeric / non-aggregatable keys before aggregate_cell (which medians
    # every remaining key). load_stats is a dict; status/container/_meta are not data.
    return {k: v for k, v in cell.items()
            if k not in ('status', 'container', '_meta', 'load_stats', 'probe')}


def _aggregate_steady(reps):
    """Aggregate steady-state stats over the repeats that reached steady state.

    The gateway and the fault manager are judged independently: a repeat where
    only the fault manager is unsteady keeps its gateway numbers. The counts are
    disclosed so a median is not silently inflated by an unsettled run.
    """
    def is_fm(k):
        return k.startswith('fm_') or k.startswith('sum_')

    steady = [r for r in reps if r.get('steady', True)]
    used = steady if steady else reps
    cell = report.aggregate_cell(
        [{k: v for k, v in _strip(r).items() if not is_fm(k)} for r in used])
    cell['steady'] = bool(reps) and len(steady) == len(reps)
    cell['steady_count'] = f'{len(steady)}/{len(reps)}'
    fm_present = [r for r in reps if r.get('fm_status') not in (None, 'absent')]
    if fm_present:
        ok = [r for r in fm_present if r.get('fm_status') == 'ok']
        fm_steady = [r for r in ok if r.get('fm_steady', True)]
        fm_used = fm_steady if fm_steady else ok
        if fm_used:
            fm_cell = report.aggregate_cell(
                [{k: v for k, v in _strip(r).items()
                  if k.startswith('fm_') and k not in ('fm_status', 'fm_status_reason',
                                                       'fm_steady', 'fm_steady_reason')}
                 for r in fm_used])
            for k, v in fm_cell.items():
                if k != 'repeats':
                    cell[k] = v
            # Sum per repeat (one window), then take the median: a sum of two
            # independent medians can pair different repeats.
            pair_steady = [r for r in ok if r.get('steady', True) and r.get('fm_steady', True)]
            pair = pair_steady if pair_steady else ok
            for k in runner._SUM_KEYS:
                sums = [r[f'sum_{k}'] for r in pair if f'sum_{k}' in r]
                if sums:
                    cell[f'sum_{k}_median'] = statistics.median(sums)
            cell['fm_status'] = 'ok'
        else:
            cell['fm_status'] = fm_present[0].get('fm_status', 'failed')
        reason = next((r['fm_status_reason'] for r in fm_present
                       if r.get('fm_status_reason')), None)
        if reason:
            cell['fm_status_reason'] = reason
        cell['fm_steady'] = bool(ok) and len(fm_steady) == len(fm_present)
        cell['fm_steady_count'] = f'{len(fm_steady)}/{len(fm_present)}'
    return cell


def _incomplete(reps):
    """Return True when a sampled process died or was lost in any repeat."""
    return any(r.get('fm_status') in ('incomplete', 'failed')
               or r.get('status') in ('incomplete', 'failed') for r in reps)


def _args_dict(args):
    """Return vars(args) with the 'func' callable entry removed."""
    return {k: v for k, v in vars(args).items() if k != 'func'}


def check_host_load(strict=False):
    """Check host load and warn (or abort) when it exceeds cpu_count.

    Returns a dict with keys ``host_load1`` and ``high_host_load``.
    When ``strict`` is True and load is high, raises RuntimeError so the
    caller can abort the lane before starting containers.
    """
    load1 = os.getloadavg()[0]
    nproc = os.cpu_count() or 1
    high = load1 > nproc
    if high:
        print(f'WARNING: host load1={load1:.2f} exceeds cpu_count={nproc}; '
              'footprint/CPU numbers under high load are not comparable across runs.')
        if strict:
            raise RuntimeError(
                f'--strict: aborting lane (load1={load1:.2f} > cpu_count={nproc})')
    return {'host_load1': load1, 'high_host_load': high}


def runner_fm_sampled(meta):
    return dh.FAULT_MANAGER_EXE in (meta.get('processes') or {})


def _write_metadata(out_dir, args, cell_meta, refresh_ms):
    """Write run_metadata.json for any lane.

    ``args`` is the parsed argparse.Namespace for the lane.
    ``cell_meta`` is the ``_meta`` dict from the first successful cell (or {}).
    ``refresh_ms`` is the actual refresh interval used (int or "unknown").
    """
    load_info = check_host_load(strict=False)
    meta = runmeta.collect(
        args=_args_dict(args),
        demo_name=SUBSTRATE,
        cell_meta=cell_meta,
        refresh_ms=refresh_ms,
    )
    # Overwrite host_load1 with the value captured at write time (end of lane),
    # and propagate the high_host_load flag.
    meta['host_load1'] = load_info['host_load1']
    meta['high_host_load'] = load_info['high_host_load']
    # What was measured: compare refuses a baseline with a different setup.
    meta['setup'] = {'demo': SUBSTRATE,
                     'fault_manager': runner_fm_sampled(meta)}
    (out_dir / 'run_metadata.json').write_text(json.dumps(meta, indent=2, default=str))
    return meta


def _load_label(level):
    """Return a cell label that includes the load level."""
    return 'default' if level == 'off' else f'default+load={level}'


# Graph size options shared by the lanes that run one synthetic graph. A value set
# on the command line wins over the preset, which wins over these defaults.
SIZE_DEFAULTS = {'entities': 10, 'topics_per_node': 2, 'services_per_node': 1,
                 'params_per_node': 3, 'msg_types': 3, 'msg_rate_hz': 2.0}
# The graph sizes the scaling lane sweeps, named by their node count.
SIZE_PRESETS = {f'nodes{n}': {'entities': n} for n in (10, 50, 100, 200)}
_SIZE_ENV = {'entities': 'BENCH_ENTITIES', 'topics_per_node': 'BENCH_TOPICS_PER_NODE',
             'services_per_node': 'BENCH_SERVICES_PER_NODE',
             'params_per_node': 'BENCH_PARAMS_PER_NODE', 'msg_types': 'BENCH_MSG_TYPES',
             'msg_rate_hz': 'BENCH_MSG_RATE_HZ'}


def resolve_size(args, default_entities=None):
    """Return the graph size a lane runs: defaults, then preset, then options."""
    size = dict(SIZE_DEFAULTS)
    if default_entities is not None:
        size['entities'] = default_entities
    size.update(SIZE_PRESETS.get(getattr(args, 'preset', None), {}))
    for key in SIZE_DEFAULTS:
        value = getattr(args, key, None)
        if value is not None:
            size[key] = value
    return size


def size_env(size):
    return {_SIZE_ENV[k]: str(v) for k, v in size.items()}


def _footprint_substrate(args):
    """(compose file, service, gateway proc, api base, env, refresh_ms) for the lane.

    The lane runs the benchmark image with a generated graph of the requested size.
    It also takes the extra plugin and process options.
    """
    extra = extras.build_extra_env(
        getattr(args, 'plugin', None), getattr(args, 'plugin_param', None),
        getattr(args, 'gateway_param', None), getattr(args, 'extra_cmd', None))
    env = dict(os.environ, **size_env(resolve_size(args)), **extra)
    return SYN_COMPOSE, 'bench', 'gateway_node', '/api/v1', env, DEFAULT_REFRESH_MS


def cmd_footprint(args, root=None):
    check_host_load(strict=getattr(args, 'strict', False))
    load_level = getattr(args, 'load', 'off')
    out = _run_dir(_resolve_root(args, root), 'footprint')
    args.size = resolve_size(args)
    file, service, proc, api_base, env, refresh_ms = _footprint_substrate(args)
    env.update(load_env(load_level))
    expect = getattr(args, 'expect_entity', None) or []
    probe_fn = None
    plugins = [spec.split('=', 1)[1] for spec in (getattr(args, 'plugin', None) or [])]
    extra_cmd = getattr(args, 'extra_cmd', None)
    end_cmd = getattr(args, 'end_cmd', None)
    if expect or plugins or extra_cmd or end_cmd:
        probe_fn = lambda c: extras.check_extras(  # noqa: E731
            c, plugins, bool(extra_cmd), expect,
            lambda: extras.check_entities(c, GATEWAY_PORT, api_base, dh.curl_status_body,
                                          expect),
            end_cmd=end_cmd)
    reps, status = [], 'ok'
    for rep in range(args.repeats):
        try:
            cell = runner.run_cell(file, 'bench_fp', service, proc, api_base,
                                   GATEWAY_PORT, env, args.duration, args.interval,
                                   str(out / f'rep{rep}.csv'),
                                   load_level=load_level if load_level != 'off' else None,
                                   probe_fn=probe_fn)
            reps.append(cell)
            (out / f'rep{rep}.json').write_text(json.dumps(cell, indent=2, default=str))
        except Exception as exc:
            status = 'partial'
            (out / f'rep{rep}.error').write_text(str(exc))
    if _incomplete(reps):
        status = 'partial'
    cell = _aggregate_steady(reps) if reps else {}
    cell['label'] = _load_label(load_level)
    first_meta = reps[0].get('_meta', {}) if reps else {}
    _write_metadata(out, args, first_meta, refresh_ms)
    probes = [r['probe'] for r in reps if r.get('probe')]
    if any(p.get('problems') for p in probes):
        status = 'partial'
    (out / 'summary.json').write_text(json.dumps(
        {'status': status, 'cell': cell, 'probes': probes}, indent=2, default=str))
    if reps:
        meta = json.loads((out / 'run_metadata.json').read_text())
        # Surface thread breakdown in metadata for the footprint report header.
        if first_meta.get('threads'):
            meta['threads'] = first_meta['threads']
        md = report.render_footprint_markdown([cell], meta)
        for p in probes[:1]:
            if 'found' in p:
                md += ('\n**Extra entities the gateway lists:** '
                       f"found {p['found']}, missing {p['missing']} "
                       f"({p['listed_total']} entities listed in total)\n")
            if 'extra_process_alive' in p:
                alive = p['extra_process_alive']
                md += f'\n**Extra process alive at the end of the window:** {alive}\n'
            if p.get('end_cmd_output') is not None:
                md += f"\n**End command output:** `{p['end_cmd_output']}`\n"
            if 'plugin_load_failures' in p:
                md += f"\n**Plugins that failed to load:** {p['plugin_load_failures'] or 'none'}\n"
            for prob in p.get('problems', []):
                md += f'\n**PROBLEM: {prob}; the lane is partial.**\n'
        (out / 'report.md').write_text(md)
        report.render_footprint_chart([cell], str(out / 'footprint.png'))
    print(f'footprint: {status} -> {out}')


def scaling_rows(cells):
    rows = []
    for c in cells:
        r = dict(c)
        ec = c['entity_count']
        r['uss_per_entity'] = c['uss_kib_median'] / ec if ec else 0
        rows.append(r)
    return rows


def _syn_cell(entities, args, out, tag, refresh_ms=DEFAULT_REFRESH_MS):
    env = dict(os.environ, BENCH_ENTITIES=str(entities),
               BENCH_TOPICS_PER_NODE=str(args.topics_per_node),
               BENCH_MSG_TYPES=str(args.msg_types),
               BENCH_GATEWAY_PARAMS_JSON=json.dumps({'refresh_interval_ms': refresh_ms}))
    cell = runner.run_cell(SYN_COMPOSE, f'bench_syn_{tag}', 'bench', 'gateway_node',
                           '/api/v1', GATEWAY_PORT, env, args.duration, args.interval,
                           str(out / f'{tag}.csv'))
    cell['node_count'] = entities
    return cell


def cmd_scaling(args, root=None):
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'scaling')
    counts = [int(x) for x in args.entities.split(',')]
    refreshes = [int(x) for x in args.refresh_ms.split(',')]
    cells, status = [], 'ok'
    first_meta = {}
    for refresh in refreshes:
        for ec in counts:
            reps = []
            for rep in range(args.repeats):
                try:
                    cell = _syn_cell(ec, args, out, f'r{refresh}_e{ec}_{rep}', refresh)
                    reps.append(cell)
                    if not first_meta:
                        first_meta = cell.get('_meta', {})
                except Exception as exc:
                    status = 'partial'
                    (out / f'r{refresh}_e{ec}_{rep}.error').write_text(str(exc))
            if reps:
                status = 'partial' if _incomplete(reps) else status
                cell = _aggregate_steady(reps)
                cell['refresh_ms'] = refresh
                cells.append(cell)
            (out / 'partial.json').write_text(json.dumps({'status': status, 'cells': cells},
                                                         indent=2, default=str))
    rows = scaling_rows(cells)

    # B2: fit one power-law per refresh group, never pool across refresh rates
    from collections import defaultdict
    by_refresh = defaultdict(list)
    for r in rows:
        by_refresh[r.get('refresh_ms', '?')].append(r)

    verdicts, fits = [], []
    for refresh_val, group in sorted(by_refresh.items()):
        g_ecs = [r['entity_count'] for r in group]
        g_uss = [r['uss_kib_median'] for r in group]
        v, f = report.scaling_verdict(g_ecs, g_uss)
        f['refresh_ms'] = refresh_val
        verdicts.append(f'refresh={refresh_val}ms: {v}')
        fits.append(f)

    # Use the first fit as the primary for scaling markdown header; chart uses all groups.
    fit = fits[0] if fits else {'exponent': 0, 'r2': 0, 'ci_lo': 0, 'ci_hi': 0}
    verdict = '; '.join(verdicts)
    # Report the swept refresh value (first entry) as the applied refresh_ms.
    applied_refresh = refreshes[0] if refreshes else 'unknown'
    meta = _write_metadata(out, args, first_meta, applied_refresh)
    (out / 'summary.json').write_text(json.dumps(
        {'status': status, 'rows': rows, 'fits': fits, 'fit': fit, 'verdict': verdict},
        indent=2, default=str))
    (out / 'report.md').write_text(report.render_scaling_markdown(rows, verdict, fit, meta=meta))
    # Build per-group (rows, fit) pairs for the chart so each series uses its own fit.
    groups_with_fits = []
    for refresh_val, group in sorted(by_refresh.items()):
        group_fit = next((f for f in fits if f.get('refresh_ms') == refresh_val), fit)
        groups_with_fits.append((group, group_fit))
    report.render_scaling_chart(groups_with_fits, str(out / 'scaling.png'))
    print(f'scaling: {status} :: {verdict} -> {out}')


PARAMS_BAKE = Path(__file__).resolve().parent / '_params.yaml'  # gitignored


def load_override_sets(path):
    return yaml.safe_load(Path(path).read_text())


def _materialize(override):
    """Gateway params file text: the override on an empty parameter tree of the gateway node."""
    base = {}
    node = base
    for key in OVERRIDE_ROOT:
        node = node.setdefault(key, {})
    return yaml.safe_dump(apply_override_at(base, OVERRIDE_ROOT, override))


def _flatten(tree, prefix=''):
    """Return the dotted parameter names of a nested override."""
    keys = []
    for k, v in tree.items():
        name = f'{prefix}{k}'
        keys += _flatten(v, name + '.') if isinstance(v, dict) else [name]
    return keys


def _effective_probe(keys):
    """Return a probe that reads the gateway's effective value of each parameter."""
    def probe(container):
        values = {}
        for key in keys:
            text = dh.ros_bash(
                container, f'ros2 param get /diagnostics/ros2_medkit_gateway {key}')
            values[key] = text.strip().split(':', 1)[-1].strip()
        return {'effective': values}
    return probe


def cmd_sweep(args, root=None):
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'sweep')
    sets = load_override_sets(
        str(Path(__file__).resolve().parent / 'configs' / 'overrides.yaml'))
    variants = {'default': {}, **sets}
    cells, status = [], 'ok'
    first_meta = {}
    keys = sorted({k for override in sets.values() for k in _flatten(override)})
    probe = _effective_probe(keys)
    effective = {}
    # The default variant runs the gateway's own refresh interval.
    sweep_refresh_ms = DEFAULT_REFRESH_MS
    for label, override in variants.items():
        PARAMS_BAKE.write_text(_materialize(override))
        reps = []
        for rep in range(args.repeats):
            try:
                env = dict(os.environ, BENCH_ENTITIES=str(args.entities),
                           BENCH_PARAMS_FILE='/ws/params.yaml',
                           BENCH_PARAMS_HOST_FILE=str(PARAMS_BAKE))
                cell = runner.run_cell(SYN_COMPOSE, f'bench_sweep_{label}_{rep}', 'bench',
                                       'gateway_node', '/api/v1', GATEWAY_PORT, env,
                                       args.duration, args.interval,
                                       str(out / f'{label}_{rep}.csv'), probe_fn=probe)
                reps.append(cell)
                effective.setdefault(label, cell.get('probe', {}).get('effective', {}))
                if not first_meta:
                    first_meta = cell.get('_meta', {})
            except Exception as exc:
                status = 'partial'
                (out / f'{label}_{rep}.error').write_text(str(exc))
        if reps:
            status = 'partial' if _incomplete(reps) else status
            cell = _aggregate_steady(reps)
            cell['label'] = label
            cells.append(cell)
        (out / 'partial.json').write_text(json.dumps({'status': status, 'cells': cells},
                                                     indent=2, default=str))
    # Every variant must change the parameter it is named for.
    problems = []
    for label, override in sets.items():
        for key in _flatten(override):
            if label in effective and 'default' in effective and \
                    effective[label].get(key) == effective['default'].get(key):
                problems.append(f'{label}: {key} is {effective[label].get(key)!r}, '
                                'the same as the default')
    if problems:
        status = 'partial'
    (out / 'effective_params.json').write_text(
        json.dumps({'effective': effective, 'problems': problems}, indent=2))
    sweep_meta = _write_metadata(out, args, first_meta, sweep_refresh_ms)
    (out / 'summary.json').write_text(json.dumps({'status': status, 'cells': cells},
                                                 indent=2, default=str))
    (out / 'report.md').write_text(report.render_sweep_markdown(cells, meta=sweep_meta))
    report.render_sweep_bar(cells, str(out / 'sweep.png'))
    for line in problems:
        print(f'sweep: PROBLEM {line}')
    print(f'sweep: {status} -> {out}')


def cmd_heap(args, root=None):
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'heap')
    env = dict(os.environ, TOOL='heaptrack', BENCH_ENTITIES=str(args.entities))
    project = 'bench_heap'
    dh.compose_up(SYN_COMPOSE, project, env=env, service='bench')
    status = 'ok'
    heap_meta = {}
    failed = False
    try:
        container = dh.service_container(SYN_COMPOSE, project, 'bench')
        if not runner.ready_in(container, GATEWAY_PORT, '/api/v1'):
            raise RuntimeError('gateway never became ready')
        pid = dh.resolve_gateway_pid(container)
        clk = dh.getconf_clk_tck(container)
        read = lambda p, f: dh.read_proc(container, p, f)  # noqa: E731
        # Capture per-cell meta while the container is alive.
        try:
            heap_meta['image_digest'] = dh.image_digest_of_container(container)
        except Exception:
            heap_meta['image_digest'] = 'unknown'
        try:
            heap_meta['gateway_sha'] = dh.read_gateway_sha(container)
        except Exception:
            heap_meta['gateway_sha'] = 'unknown'
        try:
            heap_meta['allocator'] = dh.read_allocator_from_maps(container, pid)
        except Exception:
            heap_meta['allocator'] = 'unknown'
        # A4: run the warmup gate so the slope is measured on settled memory, not startup ramp
        warmup_converged = runner._warmup_gate(read, pid, container, GATEWAY_PORT, '/api/v1')
        samples = sampler.sample_window(read, pid, clk, lambda: 0.0,
                                        args.duration, args.interval, str(out / 'heap.csv'))
        dh.run(['docker', 'exec', container, 'kill', '-INT', '1'])
        time.sleep(8)
        # pipefail makes the pipeline fail if heaptrack_print fails (without it
        # the exit code is tail's, which is 0 even on empty input). bash (not the
        # default dash sh) is required for `set -o pipefail`.
        raw = dh.run(['docker', 'exec', container, 'bash', '-c',
                      'set -o pipefail; heaptrack_print /tmp/heaptrack.gateway.* '
                      '| tail -n 200'])
        # Fail loud if the trace was not finalized: an empty/summary-less output
        # would otherwise parse as zero leaked / zero sites and report clean.
        if ('total memory leaked' not in raw
                and 'peak heap memory consumption' not in raw):
            raise RuntimeError(
                'heaptrack_print produced no summary (trace not finalized?); '
                'rerun with a longer settle or inspect the container logs')
        summary = parse_heaptrack_summary(raw)
        ci = slope_ci95([s.t for s in samples], [s.uss_kib * 1024 for s in samples])
        # B4: honest verdict - only SUSPECTED when warmup converged AND sites attributed
        has_sites = bool(summary.top_sites)
        verdict = report.leak_verdict(ci, summary.total_leaked_bytes,
                                      warmup_converged=warmup_converged,
                                      has_sites=has_sites)
        heap_run_meta = _write_metadata(out, args, heap_meta, refresh_ms='unknown')
        (out / 'report.md').write_text(
            report.render_heap_markdown(summary, ci, verdict, meta=heap_run_meta))
        (out / 'summary.json').write_text(json.dumps(
            {'status': status, 'verdict': verdict, 'warmup_converged': warmup_converged,
             'total_leaked': summary.total_leaked_bytes}, indent=2))
        print(f'heap: {status} :: {verdict} -> {out}')
    except Exception as exc:
        status = 'failed'
        failed = True
        (out / 'error.txt').write_text(str(exc))
        print(f'heap: failed -> {out}: {exc}')
    finally:
        dh.compose_down(SYN_COMPOSE, project)
    if failed:
        raise SystemExit(1)


def cmd_memcheck(args, root=None):
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'memcheck')
    env = dict(os.environ, TOOL='valgrind', BENCH_ENTITIES=str(args.entities))
    project = 'bench_memcheck'
    dh.compose_up(SYN_COMPOSE, project, env=env, service='bench')
    memcheck_meta = {}
    try:
        container = dh.service_container(SYN_COMPOSE, project, 'bench')
        # Gate on readiness: under valgrind the gateway is slow to start, but a
        # crashed/early-exiting gateway must be reported as an error, not parsed
        # as a clean run. Allow a generous timeout for the valgrind slowdown.
        if not runner.ready_in(container, GATEWAY_PORT, '/api/v1', timeout_s=900):
            raise RuntimeError('gateway never became ready under valgrind')
        try:
            memcheck_meta['image_digest'] = dh.image_digest_of_container(container)
        except Exception:
            memcheck_meta['image_digest'] = 'unknown'
        try:
            memcheck_meta['gateway_sha'] = dh.read_gateway_sha(container)
        except Exception:
            memcheck_meta['gateway_sha'] = 'unknown'
        memcheck_meta['allocator'] = 'glibc'  # valgrind replaces allocator
        time.sleep(args.settle)
        # valgrind is PID 1 (it wraps the gateway executable directly), so SIGINT
        # triggers a clean shutdown and the leak walk.
        dh.run(['docker', 'exec', container, 'kill', '-INT', '1'])
        # valgrind walks the whole heap on exit (slow for a DDS process), so poll
        # for the LEAK SUMMARY rather than guessing a fixed sleep. The summary
        # goes to stderr, which `docker logs` forwards on the stderr stream, so
        # capture it with merge_stderr. Fail loud if it never finalizes instead
        # of parsing empty output as a clean (0, 0) run.
        logs = ''
        deadline = time.monotonic() + 180
        while time.monotonic() < deadline:
            logs = dh.run(['docker', 'logs', container], merge_stderr=True)
            if 'LEAK SUMMARY' in logs:
                break
            time.sleep(5)
        if 'LEAK SUMMARY' not in logs:
            raise RuntimeError('valgrind did not emit a LEAK SUMMARY (the gateway '
                               'did not finalize under valgrind); the lane cannot '
                               'report leak data')
        s = parse_memcheck_summary(logs)
        _write_metadata(out, args, memcheck_meta, refresh_ms='unknown')
        (out / 'report.md').write_text(report.render_memcheck_markdown(s))
        (out / 'summary.json').write_text(json.dumps(
            {'status': 'ok', 'definitely_lost': s.definitely_lost_bytes}, indent=2))
        print(f'memcheck: definitely lost {s.definitely_lost_bytes} B -> {out}')
    finally:
        dh.compose_down(SYN_COMPOSE, project)


def cmd_attribute(args, root=None):
    out = _run_dir(_resolve_root(args, root), 'attribute')
    env = dict(os.environ, TOOL='heaptrack', BENCH_ENTITIES=str(args.attribute_at))
    project = 'bench_attr'
    dh.compose_up(SYN_COMPOSE, project, env=env, service='bench')
    try:
        container = dh.service_container(SYN_COMPOSE, project, 'bench')
        if not runner.ready_in(container, GATEWAY_PORT, '/api/v1'):
            raise RuntimeError('gateway never became ready')
        time.sleep(args.settle)
        dh.run(['docker', 'exec', container, 'kill', '-INT', '1'])
        time.sleep(8)
        raw = dh.run(['docker', 'exec', container, 'sh', '-c',
                      'heaptrack_print --print-allocations /tmp/heaptrack.gateway.* '
                      '| tail -n 200'])
        summary = parse_heaptrack_summary(raw)
        lines = [f'# Swell attribution at N={args.attribute_at}', '',
                 'Top allocation call-sites:', '']
        for b, site in summary.top_sites:
            lines.append(f'- {b / 1024 / 1024:.2f} MiB :: {site}')
        (out / 'report.md').write_text('\n'.join(lines) + '\n')
        print(f'attribute: -> {out}')
    finally:
        dh.compose_down(SYN_COMPOSE, project)


def cmd_load(args, root=None):
    """Measure gateway footprint under off/light/heavy HTTP load levels.

    The load generator runs INSIDE the synthetic gateway container
    (DooD-correct: the orchestrator cannot reach the container over the
    network).  For each load level the function:

    1. Brings up the synthetic gateway+graph container.
    2. Starts the load generator in the background inside the container.
    3. Samples the gateway footprint for args.duration seconds.
    4. Reads the load_stats.json back from the container.
    5. Reports USS/CPU/threads + p50/p95 latency vs level.

    ``/ws/benchmarks`` holds the harness inside the benchmark image, so the load
    generator is always present.
    """
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'load')
    levels = ['off', 'light', 'heavy']
    cells, status = [], 'ok'
    first_meta = {}

    for level in levels:
        reps = []
        for rep in range(args.repeats):
            tag = f'l{level}_r{rep}'
            env = dict(os.environ, **size_env(resolve_size(args, 50)), **load_env(level))
            try:
                cell = runner.run_cell(
                    SYN_COMPOSE, f'bench_load_{tag}', 'bench', 'gateway_node',
                    '/api/v1', GATEWAY_PORT, env, args.duration, args.interval,
                    str(out / f'{tag}.csv'),
                    load_level=level, load_duration=args.duration)
                if not first_meta:
                    first_meta = cell.get('_meta', {})
                cell['level'] = level
                reps.append(cell)
                (out / f'{tag}.json').write_text(json.dumps(cell, indent=2, default=str))
            except Exception as exc:
                status = 'partial'
                (out / f'{tag}.error').write_text(str(exc))

        if reps:
            status = 'partial' if _incomplete(reps) else status
            agg = _aggregate_steady(reps)
            agg['label'] = level
            agg['level'] = level
            # Aggregate latency stats: median p50 and median p95 across all
            # reps that produced load_stats.  Using the last rep only would
            # give a single-sample number without any cross-rep robustness.
            import statistics as _stats
            ls_list = [r['load_stats'] for r in reps if r.get('load_stats')]
            p50_vals = [ls['p50_ms'] for ls in ls_list if 'p50_ms' in ls]
            p95_vals = [ls['p95_ms'] for ls in ls_list if 'p95_ms' in ls]
            agg['p50_ms'] = _stats.median(p50_vals) if p50_vals else 0.0
            agg['p95_ms'] = _stats.median(p95_vals) if p95_vals else 0.0
            agg['error_count'] = sum(ls.get('error_count', 0) for ls in ls_list)
            agg['request_count'] = sum(ls.get('request_count', 0) for ls in ls_list)
            agg['error_rate'] = (round(agg['error_count'] / agg['request_count'], 4)
                                 if agg['request_count'] else 0.0)
            asked = max((ls.get('sse_requested', 0) for ls in ls_list), default=0)
            agg['sse_requested'] = asked
            agg['sse_open'] = min((ls.get('sse_open', 0) for ls in ls_list), default=0)
            if agg['sse_open'] < asked:
                status = 'partial'
            # Thread census from THIS level's own reps (not the first lane's
            # meta): thread counts change with load, so reusing the off-level
            # census would misreport the breakdown under heavy load.
            level_meta = next((r.get('_meta', {}) for r in reps if r.get('_meta')), {})
            agg['threads'] = level_meta.get('threads', {})
            cells.append(agg)

        (out / 'partial.json').write_text(json.dumps({'status': status, 'cells': cells},
                                                     indent=2, default=str))

    _write_metadata(out, args, first_meta, refresh_ms='unknown')
    (out / 'summary.json').write_text(json.dumps({'status': status, 'cells': cells},
                                                 indent=2, default=str))
    (out / 'report.md').write_text(report.render_load_markdown(cells))
    print(f'load: {status} -> {out}')


def _fault_burst(container, n, mode, out, tag, args):
    """Run one (N, mode) burst measurement cell.

    Brings up the fault-enabled container (already up; caller manages lifecycle),
    waits for warmup, injects N faults, returns the summarize_burst dict and
    rosbag_got count.
    """
    from statistics import median as _med

    from benchmarks.lib.burst import sample_burst_procs, summarize_burst
    from benchmarks.lib.metrics import Sample

    pid = dh.resolve_gateway_pid(container, _FAULT_PROC)
    fm_pid = dh.resolve_pid_by_exe(container, dh.FAULT_MANAGER_EXE)
    clk = dh.getconf_clk_tck(container)
    read = lambda p, f: dh.read_proc(container, p, f)  # noqa: E731
    host_load = lambda: os.getloadavg()[0]  # noqa: E731

    # Warmup: wait for gateway to be ready and USS to settle before sampling.
    if not runner.ready_in(container, GATEWAY_PORT, '/api/v1'):
        raise RuntimeError('gateway never became ready')
    warmup_ok = runner._warmup_gate(read, pid, container, GATEWAY_PORT, '/api/v1',
                                    fm_pid=fm_pid)
    if not warmup_ok:
        # Gateway did not reach steady state; mark so the caller can flag the
        # cell as not-steady rather than silently measuring a ramping baseline.
        raise RuntimeError('warmup gate did not converge before fault burst')

    csv_path = str(out / f'{tag}.csv')

    def trigger_fn():
        accepted = inject_faults(container, n)
        if accepted != n:
            raise RuntimeError(f'fault manager accepted {accepted} of {n} injected faults')

    by_proc, t_trigger = sample_burst_procs(
        read_fn=read,
        pids={'gateway': pid, 'fault_manager': fm_pid},
        clk_tck=clk,
        host_load_fn=host_load,
        pre_s=args.pre_s,
        window_s=args.window_s,
        interval=args.interval,
        csv_paths={'gateway': csv_path, 'fault_manager': str(out / f'{tag}.fm.csv')},
        trigger_fn=trigger_fn,
    )
    # Sum series: one tick samples both processes back to back, so pair by index.
    by_proc['sum'] = [
        Sample(g.t, g.uss_kib + f.uss_kib, g.pss_kib + f.pss_kib,
               g.rss_kib + f.rss_kib, g.total_ticks + f.total_ticks,
               g.num_threads + f.num_threads, g.host_load1)
        for g, f in zip(by_proc['gateway'], by_proc['fault_manager'])]

    offsets = sorted(abs(g.t - f.t) for g, f in zip(by_proc['gateway'], by_proc['fault_manager']))
    sampler_offset_s = offsets[len(offsets) // 2] if offsets else 0.0

    results = {}
    for name, samples in by_proc.items():
        # Baseline: median USS over pre-trigger samples.
        pre_samples = [s for s in samples if s.t < t_trigger] or samples[:1]
        results[name] = summarize_burst(
            samples=samples,
            t_trigger=t_trigger,
            baseline_uss_kib=float(_med([s.uss_kib for s in pre_samples])),
            window_s=args.window_s,
            clk_tck=clk,
        )
    burst_result = dict(results['gateway'])
    burst_result['fault_manager'] = results['fault_manager']
    burst_result['sum'] = results['sum']
    burst_result['processes'] = runner._process_meta(container, pid, fm_pid)
    burst_result['sampler_offset_s'] = sampler_offset_s

    # Recordings that reached disk: bag entries in the fault manager's rosbag directory.
    rosbag_got = 0
    if mode == 'rosbag':
        text = dh.exec_via_file(
            container, 'ls -1 /var/lib/ros2_medkit/rosbags 2>/dev/null | wc -l',
            timeout=60, shell='sh')
        rosbag_got = int(text.strip().splitlines()[-1])

    return burst_result, rosbag_got


def cmd_fault(args, root=None):
    """Fault/snapshot burst lane: measure snapshot capture cost vs N concurrent faults.

    For each N in --faults, runs two modes (data-snapshot only, data+rosbag).
    The lane runs gateway_node + fault_manager_node in one container.

    Metrics per (N, mode): peak USS delta, peak CPU, capture duration,
    residual, recovered, rosbag_got/N.
    """
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'fault')
    n_list = [int(x) for x in args.faults.split(',')]
    modes = ['data', 'rosbag']

    burst_results = {}
    rosbag_counts = {}
    status = 'ok'
    first_meta = {}

    for mode in modes:
        rosbag_env = '1' if mode == 'rosbag' else '0'
        env = dict(os.environ, BENCH_ROSBAG=rosbag_env)
        project = f'bench_fault_{mode}'

        for n in n_list:
            # Each (N, mode) cell gets a FRESH container so fault_manager
            # in-memory state (SQLite + rosbag buffer + heap) does not
            # accumulate across N values.  Without this, the pre-burst
            # baseline for N=4 already holds N=1+N=2 faults and
            # peak_uss_delta is not comparable across N.
            dh.compose_down(SYN_COMPOSE, project)
            dh.compose_up(SYN_COMPOSE, project, env=env, service=_FAULT_SERVICE)
            try:
                container = dh.service_container(SYN_COMPOSE, project, _FAULT_SERVICE)
                # Wait for the gateway HTTP to be ready (so gateway_node exists
                # and the fault_manager has come up) before resolving the PID.
                if not runner.ready_in(container, GATEWAY_PORT, '/api/v1'):
                    raise RuntimeError('gateway never became ready')
                # Capture metadata once from the first live container.
                if not first_meta:
                    try:
                        pid0 = dh.resolve_gateway_pid(container, _FAULT_PROC)
                        first_meta['image_digest'] = dh.image_digest_of_container(container)
                        first_meta['gateway_sha'] = dh.read_gateway_sha(container)
                        first_meta['allocator'] = dh.read_allocator_from_maps(container, pid0)
                    except Exception:
                        pass

                tag = f'm{mode}_n{n}'
                try:
                    burst, rosbag_got = _fault_burst(container, n, mode, out, tag, args)
                    burst_results[(n, mode)] = burst
                    first_meta.setdefault('processes', burst.get('processes', {}))
                    rosbag_counts[(n, mode)] = rosbag_got
                    (out / f'{tag}.json').write_text(
                        json.dumps({'n': n, 'mode': mode,
                                    'burst': burst, 'rosbag_got': rosbag_got},
                                   indent=2, default=str))
                except Exception as exc:
                    status = 'partial'
                    (out / f'{tag}.error').write_text(str(exc))
            finally:
                dh.compose_down(SYN_COMPOSE, project)

    rows = build_fault_rows(n_list, modes, burst_results, rosbag_counts)
    meta = _write_metadata(out, args, first_meta, refresh_ms='n/a')
    (out / 'summary.json').write_text(
        json.dumps({'status': status, 'rows': rows}, indent=2, default=str))
    if rows:
        (out / 'report.md').write_text(report.render_fault_markdown(rows, meta))
        report.render_fault_chart(rows, str(out / 'fault.png'))
    print(f'fault: {status} -> {out}')


_DISK_SERVICE = 'bench-disk'
_BUILD_NOTE = ('Built RelWithDebInfo (-g): the full install carries debug info '
               "and static libraries; 'stripped' strips every ELF file and static library")


def cmd_disk(args, root=None):
    """Disk lane: install size, store growth, capture bytes per fault, log growth.

    Every scenario is a fresh container so one store never carries over into the
    next. Fault codes are reported at CRITICAL severity from a source node that
    publishes one topic, so each report confirms and captures a snapshot.
    """
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'disk')
    faults = [int(x) for x in args.faults.split(',')]
    occurrences = [int(x) for x in args.occurrences.split(',')]
    base_env = dict(os.environ, BENCH_PAYLOAD_BYTES=str(args.payload_bytes))
    report_data = {'build_note': _BUILD_NOTE, 'payload_bytes': args.payload_bytes}
    status = 'ok'
    first_meta = {}

    def scenario(tag, env_extra, flood_args=None, idle_s=0.0, expect_rosbags=0):
        nonlocal status
        try:
            res = disk.run_scenario(SYN_COMPOSE, f'bench_disk_{tag}', _DISK_SERVICE,
                                    dict(base_env, **env_extra), flood_args,
                                    idle_s, expect_rosbags, window_s=args.window_s)
            (out / f'{tag}.json').write_text(json.dumps(res, indent=2, default=str))
            return {'growth': disk.growth(res)}
        except Exception as exc:
            status = 'partial'
            (out / f'{tag}.error').write_text(str(exc))
            return None

    # Install size: any container of the image shows the same tree.
    project = 'bench_disk_install'
    dh.compose_down(SYN_COMPOSE, project)
    dh.compose_up(SYN_COMPOSE, project, env=base_env, service=_DISK_SERVICE)
    try:
        container = dh.service_container(SYN_COMPOSE, project, _DISK_SERVICE)
        report_data['install'] = disk.measure_install(container)
        first_meta['image_digest'] = dh.image_digest_of_container(container)
        first_meta['gateway_sha'] = dh.read_gateway_sha(container)
    finally:
        dh.compose_down(SYN_COMPOSE, project)

    distinct = []
    for n in faults:
        flood = f'--mode distinct --count {n}' if n else None
        r = scenario(f'distinct_{n}', {}, flood)
        if r:
            r['n'] = n
            distinct.append(r)
    report_data['distinct'] = distinct
    report_data['distinct_marginal_bytes'] = disk.marginal_bytes_per_fault(
        [(r['n'], r['growth']['db_used_bytes']) for r in distinct])

    occ = []
    for variant, env_extra, wait_for in (
            ('default cooldown', {}, 'capture'),
            ('cooldown 0', {'BENCH_COOLDOWN': '0'}, 'capture')):
        for m in occurrences:
            # Each occurrence is a report, then a clear, so the next report is a new
            # one; retain_on_clear keeps the snapshots of the cleared occurrences.
            r = scenario(f"occ_{variant.replace(' ', '_')}_{m}",
                         dict(env_extra, BENCH_RETAIN='1'),
                         f'--mode repeat --count {m} --wait-for {wait_for} --clear-between')
            if r:
                r['n'], r['variant'] = m, variant
                occ.append(r)
    report_data['occurrences'] = occ

    rosbag = []
    k = args.rosbag_faults
    for variant, wait_for, expect in (
            ('sequential (one recording each)', 'rosbag', k),
            ('burst (shared recording)', 'none', 1)):
        r = scenario('rosbag_' + variant.split()[0], {'BENCH_ROSBAG': '1'},
                     f'--mode distinct --count {k} --wait-for {wait_for}',
                     expect_rosbags=expect)
        if r:
            r['variant'] = variant
            rosbag.append(r)
    report_data['rosbag'] = rosbag

    report_data['idle'] = scenario('idle', {}, idle_s=args.idle_s)

    meta = _write_metadata(out, args, first_meta, refresh_ms='n/a')
    (out / 'summary.json').write_text(
        json.dumps({'status': status, **report_data}, indent=2, default=str))
    (out / 'report.md').write_text(disk.render_disk_markdown(report_data, meta))
    print(f'disk: {status} -> {out}')


_JITTER_SERVICE = 'bench-jitter'


_LOAD_PROGRESS = '/tmp/load_progress.json'


def _start_standin(container):
    """Start the stand-in for the gateway and the report service in a container without Medkit."""
    dh.run(['docker', 'exec', '-d', container, 'bash', '-c',
            dh.ROS_PRELUDE + 'cd /ws && exec python3 -m benchmarks.scaler.standin '
            '> /tmp/standin.log 2>&1'])
    if not runner.ready_in(container, GATEWAY_PORT, '/api/v1', timeout_s=60):
        raise RuntimeError('the load stand-in never answered')
    end = time.monotonic() + 60
    while time.monotonic() < end:
        try:
            dh.ros_bash(container, 'ros2 service type /fault_manager/report_fault')
            return
        except RuntimeError:
            time.sleep(1)
    raise RuntimeError('the stand-in report service never appeared')


def _read_progress(container):
    try:
        return json.loads(dh.run(['docker', 'exec', container, 'cat', _LOAD_PROGRESS]))
    except Exception:  # noqa: BLE001 - a missing read is reported as an unmeasured rate
        return None


def cmd_jitter(args, root=None):
    """Jitter lane: cyclictest alone (baseline) and next to Medkit under load.

    The loaded scenario runs the gateway and fault manager, repeated bursts of
    --burst faults and the heavy HTTP client load for the whole cyclictest run.
    """
    from benchmarks.lib import cyclictest
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'jitter')
    params = {'args': cyclictest.build_args(args.duration, args.cpu),
              'cpu': args.cpu, 'duration_s': int(args.duration)}
    rows, status, first_meta = [], 'ok', {}
    for run in range(1, args.repeats + 1):
        loaded = {}
        for key, scenario, medkit, load in (
                ('baseline', 'baseline (no load, no Medkit)', False, False),
                ('harness', 'harness load, no Medkit', False, True),
                ('medkit', 'Medkit + the same load', True, True)):
            project = f'bench_jitter_{int(medkit)}'
            env = dict(os.environ, BENCH_JITTER_MEDKIT='1' if medkit else '0',
                       **load_env('heavy'))
            dh.compose_down(SYN_COMPOSE, project)
            dh.compose_up(SYN_COMPOSE, project, env=env, service=_JITTER_SERVICE)
            try:
                container = dh.service_container(SYN_COMPOSE, project, _JITTER_SERVICE)
                pid = fm_pid = None
                if medkit:
                    if not runner.ready_in(container, GATEWAY_PORT, '/api/v1'):
                        raise RuntimeError('gateway never became ready')
                    pid = dh.resolve_gateway_pid(container, _FAULT_PROC)
                    fm_pid = dh.resolve_pid_by_exe(container, dh.FAULT_MANAGER_EXE)
                    read = lambda p, f: dh.read_proc(container, p, f)  # noqa: E731
                    if not runner._warmup_gate(read, pid, container, GATEWAY_PORT,
                                               '/api/v1', fm_pid=fm_pid):
                        raise RuntimeError('warmup gate did not converge')
                    if not first_meta:
                        first_meta['processes'] = runner._process_meta(container, pid, fm_pid)
                if load:
                    cpus = jitter.load_cpus(container, args.cpu)
                    params['load_cpus'] = cpus
                    if not medkit:
                        _start_standin(container)
                    res, raw = jitter.run_load_window(
                        container, args.duration, args.cpu, args.burst,
                        lambda: runner._start_load_in_container(
                            container, 'heavy', args.duration + 30, GATEWAY_PORT, '/api/v1',
                            cpus=cpus, progress=_LOAD_PROGRESS),
                        lambda: runner._stop_load_in_container(container),
                        lambda path: runner._read_load_stats(container, path), cpus=cpus,
                        read_progress=lambda: _read_progress(container))
                else:
                    res, raw = jitter.run_cyclictest(container, args.duration, args.cpu)
                if medkit:
                    for name, p in (('gateway', pid), ('fault manager', fm_pid)):
                        if p is None or dh.read_cmdline(container, p) in ('', 'unknown'):
                            raise RuntimeError(f'{name} was not running at the end of the window')
                (out / f'run{run}_{key}.txt').write_text(raw)
                rows.append({'scenario': scenario, 'run': run, **res})
                if load:
                    loaded[key] = rows[-1]
            except Exception as exc:
                status = 'partial'
                (out / f'run{run}_{key}.error').write_text(str(exc))
            finally:
                dh.compose_down(SYN_COMPOSE, project)
        if len(loaded) == 2:
            problems = jitter.check_load_parity(loaded['harness'], loaded['medkit'])
            if problems:
                status = 'partial'
                (out / f'run{run}_load_parity.error').write_text('; '.join(problems))
    meta = _write_metadata(out, args, first_meta, refresh_ms='n/a')
    meta['affinity'] = {'cyclictest_cpu': args.cpu, 'load_cpus': params.get('load_cpus')}
    (out / 'run_metadata.json').write_text(json.dumps(meta, indent=2, default=str))
    (out / 'summary.json').write_text(json.dumps(
        {'status': status, 'rows': rows, 'preempt_rt': meta['preempt_rt'],
         'kernel': meta['kernel'], 'params': params}, indent=2, default=str))
    (out / 'report.md').write_text(jitter.render_jitter_markdown(rows, meta, params))
    print(f'jitter: {status} -> {out}')


def cmd_churn(args, root=None):
    """Leak-under-graph-churn gate (no heaptrack, self-contained PASS/FAIL).

    Runs the synthetic gateway twice: against a STATIC graph (control) and against
    a CHURNING graph (bounded node count, topology recycled). Compares the
    steady-window USS slope. A gateway that frees what it rebuilds keeps the churn
    slope at the static level; a churn slope well above static means memory grows
    per graph change. Exits 1 when a churn-driven leak is detected, so the fix can
    be validated with one command (slope must fall to the static level).
    """
    check_host_load(strict=getattr(args, 'strict', False))
    out = _run_dir(_resolve_root(args, root), 'churn')
    base_env = dict(os.environ, **size_env(resolve_size(args, 50)))

    def cell(label, project, churn_env):
        try:
            c = runner.run_cell(
                SYN_COMPOSE, project, 'bench', 'gateway_node', '/api/v1', GATEWAY_PORT,
                dict(base_env, **churn_env), args.duration, args.interval,
                str(out / f'{label}.csv'))
        except Exception as exc:  # noqa: BLE001 - the lane reports a failed cell
            (out / f'{label}.error').write_text(str(exc))
            c = {'status': 'failed'}
        c['label'] = label
        return c

    static = cell('static', 'bench_churn_static', {'BENCH_CHURN_SEC': '0'})
    churn = cell('churn', 'bench_churn_on', {'BENCH_CHURN_SEC': str(args.churn_sec),
                                             'BENCH_CHURN_COUNT': str(args.churn_count)})
    summary = report.churn_summary(static, churn)
    meta = _write_metadata(out, args, churn.get('_meta', {}), refresh_ms='n/a')
    (out / 'summary.json').write_text(json.dumps(summary, indent=2, default=str))
    if summary['status'] != 'ok':
        print(f"churn: partial :: {summary['reason']} -> {out}")
        raise SystemExit(2)
    (out / 'report.md').write_text(
        report.render_churn_markdown(static, churn, summary['verdict'], meta=meta))
    is_leak = summary['leak']
    print(f"churn: {'LEAK' if is_leak else 'PASS'} :: {summary['verdict']} -> {out}")
    if is_leak:
        raise SystemExit(1)


def cmd_quick(args):
    """Short run of the lanes that answer the user's questions, and one report.md.

    The report lists the memory and CPU of the gateway and the fault manager, the
    scheduling delay next to Medkit, the HTTP clients served, the cost of a fault
    burst with recordings and whether memory grows. It exits 1 when a question
    could not be answered.
    """
    check_host_load(strict=getattr(args, 'strict', False))
    shared = _resolve_root(args, None) or RESULTS / time.strftime('%Y%m%d-%H%M%S')
    shared.mkdir(parents=True, exist_ok=True)
    size = resolve_size(args)
    base = {'strict': getattr(args, 'strict', False), 'run_dir': None, 'preset': None, **size}
    lanes = (('footprint', cmd_footprint, {'load': 'off'}), ('load', cmd_load, {}),
             ('fault', cmd_fault, {}), ('disk', cmd_disk, {}),
             ('jitter', cmd_jitter, {'cpu': args.cpu}), ('churn', cmd_churn, {}))
    for lane, fn, extra in lanes:
        print(f'quick: {lane} ...', flush=True)
        lane_args = argparse.Namespace(**base, **quick.QUICK_LANES[lane], **extra)
        try:
            fn(lane_args, root=shared)
        except SystemExit as exc:
            # The churn lane exits 1 for a leak it has reported; any other exit is a failure.
            if not (lane == 'churn' and exc.code == 1):
                (shared / lane).mkdir(exist_ok=True)
                (shared / lane / 'quick.error').write_text(f'exit {exc.code}')
        except Exception as exc:  # noqa: BLE001 - the report names the lane that failed
            (shared / lane).mkdir(exist_ok=True)
            (shared / lane / 'quick.error').write_text(str(exc))
    commit = os.environ.get('BENCH_TREE_COMMIT', 'unknown')
    text, missing = quick.build_report(shared, size, commit)
    (shared / 'report.md').write_text(text)
    print(text)
    print(f"quick: report -> {shared / 'report.md'}")
    if missing:
        raise SystemExit(f'quick: {missing} question(s) not answered')


def cmd_all(args, root=None):
    shared = root or _resolve_root(args, None) or RESULTS / time.strftime('%Y%m%d-%H%M%S')
    import copy as _copy
    footprint_args = _copy.copy(args)
    footprint_args.entities = int(args.entities.split(',')[-1])
    cmd_footprint(footprint_args, root=shared)
    cmd_scaling(args, root=shared)
    sweep_args = _copy.copy(args)
    sweep_args.entities = int(args.entities.split(',')[-1])
    cmd_sweep(sweep_args, root=shared)
    heap_args = _copy.copy(args)
    heap_args.entities = int(args.entities.split(',')[-1])
    heap_args.duration, heap_args.interval = 600, 5
    cmd_heap(heap_args, root=shared)
    fault_args = _copy.copy(args)
    fault_args.faults = _DEFAULT_FAULTS
    fault_args.pre_s = 10.0
    fault_args.window_s = 60.0
    fault_args.interval = 0.2
    cmd_fault(fault_args, root=shared)
    cmd_report(argparse.Namespace(run=shared.name), root=shared)


def _latest_run_dir():
    """Return the most recent results dir, or raise a clear error if there is none.

    Guards against a missing or empty benchmarks/results/ (which would otherwise
    raise FileNotFoundError / IndexError).
    """
    if not RESULTS.is_dir():
        raise RuntimeError(f'no results directory yet: {RESULTS} (run a lane first)')
    candidates = sorted(p for p in RESULTS.iterdir() if p.is_dir())
    if not candidates:
        raise RuntimeError(f'no results found in {RESULTS} (run a lane first)')
    return candidates[-1]


def _find_run_dir(run_arg):
    """Resolve --run arg: 'latest' -> most recent results dir, else join with RESULTS."""
    if run_arg == 'latest':
        return _latest_run_dir()
    p = Path(run_arg)
    if p.is_absolute():
        return p
    return RESULTS / run_arg


def cmd_compare(args):
    from benchmarks.lib.compare import (
        diff,
        incomplete_reason,
        extract_metrics,
        host_matches,
        load_baseline,
        setup_mismatch,
    )

    run_dir = _find_run_dir(args.run)
    baseline_path = Path(args.baseline)

    if not baseline_path.exists():
        print(f'ERROR: baseline not found: {baseline_path}', flush=True)
        raise SystemExit(2)

    baseline = load_baseline(baseline_path)

    # Collect EVERY lane's run_metadata.json. high_host_load is written per lane,
    # so a noisy run on any single lane must gate the whole comparison - reading
    # only the first lane would let a noisy lane through ungated.
    lane_metas = []
    for lane_dir in sorted(run_dir.iterdir()):
        meta_path = lane_dir / 'run_metadata.json'
        if meta_path.exists():
            lane_metas.append((lane_dir.name, json.loads(meta_path.read_text())))

    high_lanes = [name for name, m in lane_metas if m.get('high_host_load')]
    if high_lanes:
        print('ERROR: run was taken under high host load (high_host_load=true on '
              f"lane(s): {', '.join(high_lanes)}) - comparison would be "
              'unreliable.', flush=True)
        raise SystemExit(2)

    # Host fingerprint is per machine, identical across lanes - use any lane.
    run_meta = lane_metas[0][1] if lane_metas else {}
    ok, reason = host_matches(baseline, run_meta)
    if not ok:
        print(f'ERROR: host mismatch - {reason}\n'
              'Cannot compare runs from different hardware.', flush=True)
        raise SystemExit(2)

    mismatches = []
    metas = dict(lane_metas)
    compared = sorted({d.name for d in run_dir.iterdir()
                       if d.is_dir() and ((d / 'summary.json').exists() or d.name in metas)})
    for name in compared:
        why = setup_mismatch(baseline, name, (metas.get(name) or {}).get('setup'))
        if why:
            mismatches.append(f'{name}: {why}')
    if mismatches:
        print('ERROR: the run was measured with a different setup than the baseline:\n  '
              + '\n  '.join(mismatches) + '\nRegenerate the baseline with `update-baseline` '
              'from a run with the same setup.', flush=True)
        raise SystemExit(2)

    unfit = []
    for lane_dir in sorted(run_dir.iterdir()):
        if lane_dir.is_dir() and (lane_dir / 'summary.json').exists():
            why = incomplete_reason(lane_dir.name,
                                    json.loads((lane_dir / 'summary.json').read_text()))
            if why:
                unfit.append(why)
    if unfit:
        print('ERROR: the run has incomplete lane(s), it cannot be compared:\n  '
              + '\n  '.join(unfit), flush=True)
        raise SystemExit(2)

    any_regression = False
    all_rows = []

    for lane_dir in sorted(run_dir.iterdir()):
        if not lane_dir.is_dir():
            continue
        summary_path = lane_dir / 'summary.json'
        if not summary_path.exists():
            continue
        lane = lane_dir.name
        summary = json.loads(summary_path.read_text())
        metrics = extract_metrics(lane, summary)
        if not metrics:
            continue
        rows = diff(baseline, lane, metrics)
        all_rows.extend(rows)

    if not all_rows:
        print('No comparable lanes found in run.')
        return

    header = f"{'Metric':<40} {'Baseline':>12} {'New':>12} {'Delta%':>8} {'Verdict'}"
    print(header)
    print('-' * len(header))
    for row in all_rows:
        bv = f"{row['baseline_val']:.4g}" if row['baseline_val'] is not None else 'N/A'
        nv = f"{row['new_val']:.4g}" if row['new_val'] is not None else 'N/A'
        dp = f"{row['delta_pct']:+.1f}%" if row['delta_pct'] is not None else 'N/A'
        verdict = row['verdict']
        print(f"{row['metric']:<40} {bv:>12} {nv:>12} {dp:>8} {verdict}")
        if verdict == 'REGRESSION':
            any_regression = True

    if any_regression:
        print('\nFAILED: one or more metrics regressed beyond threshold.')
        raise SystemExit(1)
    else:
        print('\nPASSED: no regressions detected.')


def cmd_update_baseline(args):
    from benchmarks.lib.compare import extract_metrics

    run_dir = _find_run_dir(args.run)

    run_meta = {}
    for lane_dir in sorted(run_dir.iterdir()):
        meta_path = lane_dir / 'run_metadata.json'
        if meta_path.exists():
            run_meta = json.loads(meta_path.read_text())
            break

    # gateway_sha can differ per lane (each lane may run another image), so collect
    # every lane's value and describe the real source instead of a generic guess.
    lane_shas = {}
    for lane_dir in sorted(run_dir.iterdir()):
        meta_path = lane_dir / 'run_metadata.json'
        if lane_dir.is_dir() and meta_path.exists():
            lane_shas[lane_dir.name] = json.loads(
                meta_path.read_text()).get('gateway_sha', 'unknown')
    lane_setups = {}
    for lane_dir in sorted(run_dir.iterdir()):
        meta_path = lane_dir / 'run_metadata.json'
        if lane_dir.is_dir() and meta_path.exists():
            lane_setups[lane_dir.name] = json.loads(meta_path.read_text()).get('setup')
    real_shas = sorted({s for s in lane_shas.values() if s != 'unknown'})
    gateway_sha = real_shas[0] if real_shas else 'unknown'
    if lane_shas and all(s != 'unknown' for s in lane_shas.values()) and len(real_shas) == 1:
        comment = (
            f'Baseline from run {run_dir.name}. gateway_sha {gateway_sha} is the '
            'measured gateway commit for every lane in this run.'
        )
    elif lane_shas:
        per_lane = ', '.join(f'{k}={v}' for k, v in sorted(lane_shas.items()))
        comment = (
            f'Baseline from run {run_dir.name}. gateway_sha per lane: {per_lane}. '
            "Top-level gateway_sha is the first measured commit; 'unknown' means "
            "that lane's image predated SHA capture."
        )
    else:
        comment = (
            f'Baseline from run {run_dir.name}. gateway_sha unknown '
            '(no lane run_metadata.json found).'
        )

    baseline: dict = {
        '_comment': comment,
        'gateway_sha': gateway_sha,
        'host': {
            'cpu_model': run_meta.get('cpu_model', 'unknown'),
            'nproc': run_meta.get('nproc', 0),
            'mem_total_kb': run_meta.get('mem_total_kb', 0),
        },
    }

    for lane_dir in sorted(run_dir.iterdir()):
        if not lane_dir.is_dir():
            continue
        summary_path = lane_dir / 'summary.json'
        if not summary_path.exists():
            continue
        lane = lane_dir.name
        summary = json.loads(summary_path.read_text())
        metrics = extract_metrics(lane, summary)
        if metrics:
            baseline[lane] = {k: v for k, v in metrics.items() if v is not None}
            lane_setup = lane_setups.get(lane)
            if lane_setup:
                baseline.setdefault('setup', {})[lane] = lane_setup

    out_dir = Path(__file__).resolve().parent / 'baseline'
    out_dir.mkdir(exist_ok=True)

    out_path = Path(args.output) if args.output else out_dir / f'{args.name}.json'
    out_path.write_text(json.dumps(baseline, indent=2))
    print(f'Baseline written: {out_path}')


def cmd_report(args, root=None):
    run_dir = root or (RESULTS / args.run if args.run else _latest_run_dir())
    parts = [p / 'report.md' for p in sorted(run_dir.iterdir()) if (p / 'report.md').exists()]
    (run_dir / 'REPORT.md').write_text('\n\n---\n\n'.join(p.read_text() for p in parts))
    print(f"combined report -> {run_dir / 'REPORT.md'}")


def main():
    p = argparse.ArgumentParser(prog='benchmarks')
    p.add_argument('--strict', action='store_true',
                   help='Abort the lane if host load exceeds cpu_count at lane start.')
    p.add_argument('--run-dir', dest='run_dir', default=None,
                   help='Write this lane into benchmarks/results/<run-dir> instead '
                        'of a fresh timestamp dir, so multiple lanes can share one '
                        "run dir for a single 'compare'.")
    p.add_argument('--image', default=None,
                   help='Run the synthetic lanes from this prebuilt image instead of '
                        'building ros2-medkit-benchmark:local (it must hold the harness '
                        'at /ws/benchmarks).')
    sub = p.add_subparsers(dest='cmd', required=True)

    def size_options(sp):
        sp.add_argument('--preset', choices=list(SIZE_PRESETS),
                        help='Graph size by node count; the options below override it.')
        sp.add_argument('--entities', type=int, help='Synthetic nodes.')
        sp.add_argument('--topics-per-node', dest='topics_per_node', type=int,
                        help='Publishers per node.')
        sp.add_argument('--services-per-node', dest='services_per_node', type=int,
                        help='Services per node.')
        sp.add_argument('--params-per-node', dest='params_per_node', type=int,
                        help='Parameters per node.')
        sp.add_argument('--msg-types', dest='msg_types', type=int,
                        help='Distinct message types across the topics.')
        sp.add_argument('--msg-rate-hz', dest='msg_rate_hz', type=_positive_float,
                        help='Publish rate of every topic.')

    def common(sp):
        sp.add_argument('--duration', type=float, default=300)
        sp.add_argument('--interval', type=float, default=1)
        sp.add_argument('--repeats', type=int, default=5)

    fp = sub.add_parser('footprint')
    common(fp)
    fp.add_argument('--load', choices=['off', 'light', 'heavy'], default='off',
                    help='Run an in-container HTTP load generator during the sample window.')
    size_options(fp)
    fp.add_argument('--plugin', action='append', metavar='NAME=PATH',
                    help='Load an extra gateway plugin .so (repeatable).')
    fp.add_argument('--plugin-param', dest='plugin_param', action='append',
                    metavar='NAME.KEY=VALUE', help='Plugin setting; VALUE is read as YAML.')
    fp.add_argument('--gateway-param', dest='gateway_param', action='append',
                    metavar='KEY=VALUE', help='Extra gateway parameter; VALUE is read as YAML.')
    fp.add_argument('--extra-cmd', dest='extra_cmd', default=None,
                    help='One extra command line started in the container (a publisher).')
    fp.add_argument('--end-cmd', dest='end_cmd', default=None,
                    help='Command run once in the container after the window; its output '
                         'is stored in the lane summary.')
    fp.add_argument('--expect-entity', dest='expect_entity', action='append', metavar='ID',
                    help='Entity the gateway must list after the window (repeatable); '
                         'missing ones mark the run partial.')
    fp.set_defaults(func=cmd_footprint)

    sc = sub.add_parser('scaling')
    common(sc)
    sc.add_argument('--entities', default='10,50,100,200')
    sc.add_argument('--refresh-ms', dest='refresh_ms', type=_refresh_list,
                    default=str(DEFAULT_REFRESH_MS),
                    help='Comma-separated gateway refresh_interval_ms values to fit.')
    sc.add_argument('--topics-per-node', dest='topics_per_node', type=int, default=2)
    sc.add_argument('--msg-types', dest='msg_types', type=int, default=3)
    sc.set_defaults(func=cmd_scaling)

    sw = sub.add_parser('sweep')
    common(sw)
    sw.add_argument('--entities', type=int, default=50)
    sw.set_defaults(func=cmd_sweep)

    hp = sub.add_parser('heap')
    common(hp)
    hp.add_argument('--entities', type=int, default=50)
    hp.set_defaults(func=cmd_heap, duration=1800, interval=5)

    mc = sub.add_parser('memcheck')
    mc.add_argument('--entities', type=int, default=10)
    mc.add_argument('--settle', type=float, default=30)
    mc.set_defaults(func=cmd_memcheck)

    at = sub.add_parser('attribute')
    at.add_argument('--attribute-at', dest='attribute_at', type=int, default=200)
    at.add_argument('--settle', type=float, default=30)
    at.set_defaults(func=cmd_attribute)

    ld = sub.add_parser('load')
    common(ld)
    size_options(ld)
    ld.set_defaults(func=cmd_load)

    fl = sub.add_parser('fault',
                        help='Fault/snapshot burst lane: measure capture cost vs N faults.')
    fl.add_argument('--faults', default=_DEFAULT_FAULTS,
                    help='Comma-separated list of N values to test (default: %(default)s).')
    fl.add_argument('--pre-s', dest='pre_s', type=float, default=10.0,
                    help='Baseline sampling duration before trigger (seconds).')
    fl.add_argument('--window-s', dest='window_s', type=float, default=60.0,
                    help='Post-trigger sampling window (seconds).')
    fl.add_argument('--interval', type=float, default=0.2,
                    help='Sample interval (seconds); default 0.2 for burst resolution.')
    fl.set_defaults(func=cmd_fault)

    dk = sub.add_parser(
        'disk',
        help='Disk lane: install size, fault store growth, capture bytes, log growth.')
    dk.add_argument('--faults', default='0,10,100,1000',
                    help='Distinct fault counts to report, one fresh container each.')
    dk.add_argument('--occurrences', default='1,10,50',
                    help='Reports of ONE fault code (past snapshots.max_per_fault=10).')
    dk.add_argument('--rosbag-faults', dest='rosbag_faults', type=int, default=5,
                    help='Faults reported in each rosbag scenario.')
    dk.add_argument('--window-s', dest='window_s', type=float, default=30.0,
                    help="Shortest time between a scenario's two probes (the same for every "
                         'scenario, N=0 included).')
    dk.add_argument('--idle-s', dest='idle_s', type=float, default=0.0,
                    help='Window of the no-fault scenario when longer than --window-s.')
    dk.add_argument('--payload-bytes', dest='payload_bytes', type=int, default=1024,
                    help='Size of the String the source node publishes (captured per fault).')
    dk.set_defaults(func=cmd_disk)

    jt = sub.add_parser(
        'jitter',
        help='cyclictest latency alone and next to a loaded Medkit; flags a non-RT kernel.')
    jt.add_argument('--duration', type=float, default=120, help='Seconds per cyclictest run.')
    jt.add_argument('--repeats', type=int, default=3, help='Runs per scenario.')
    jt.add_argument('--cpu', type=int, default=2, help='CPU the measurement thread is pinned to.')
    jt.add_argument('--burst', type=int, default=4, help='Faults per injected burst.')
    jt.set_defaults(func=cmd_jitter)

    ch = sub.add_parser(
        'churn',
        help='Leak-under-graph-churn gate: static vs churning graph USS slope; '
             'exit 1 if memory grows under churn.')
    common(ch)
    size_options(ch)
    ch.add_argument('--churn-sec', dest='churn_sec', type=float, default=2.0,
                    help='Recycle the churn pool every N seconds.')
    ch.add_argument('--churn-count', dest='churn_count', type=int, default=10,
                    help='Nodes recycled per churn cycle.')
    ch.set_defaults(func=cmd_churn, duration=600, interval=10)

    qk = sub.add_parser(
        'quick',
        help='Short run of the lanes that answer: memory and CPU, scheduling delay, HTTP '
             'clients, fault burst cost, memory growth; writes one report.md.')
    size_options(qk)
    qk.add_argument('--cpu', type=int, default=2,
                    help='CPU the scheduling-delay measurement thread is pinned to.')
    qk.set_defaults(func=cmd_quick)

    al = sub.add_parser('all')
    common(al)
    al.add_argument('--entities', default='10,50,100,200')
    al.add_argument('--refresh-ms', dest='refresh_ms', type=_refresh_list,
                    default=str(DEFAULT_REFRESH_MS))
    al.add_argument('--topics-per-node', dest='topics_per_node', type=int, default=2)
    al.add_argument('--msg-types', dest='msg_types', type=int, default=3)
    al.set_defaults(func=cmd_all)

    rp = sub.add_parser('report')
    rp.add_argument('--run', default=None)
    rp.set_defaults(func=cmd_report)

    cmp = sub.add_parser('compare',
                         help='Compare a run against a stored baseline; exit 1 on regression.')
    cmp.add_argument('--run', required=True,
                     help="Run dir timestamp or 'latest'.")
    cmp.add_argument('--baseline', required=True,
                     help='Path to baseline JSON (e.g. benchmarks/baseline/ci.json).')
    cmp.set_defaults(func=cmd_compare)

    ub = sub.add_parser('update-baseline',
                        help='Write a new baseline JSON from an existing run (explicit only).')
    ub.add_argument('--run', required=True,
                    help="Run dir timestamp or 'latest'.")
    ub.add_argument('--name', default='ci',
                    help='Baseline name (written to benchmarks/baseline/<name>.json).')
    ub.add_argument('--output', default=None,
                    help='Override output path (default: benchmarks/baseline/<name>.json).')
    ub.set_defaults(func=cmd_update_baseline)

    args = p.parse_args()
    # The image records the tree it is built from (a prebuilt --image keeps its own).
    os.environ.setdefault('BENCH_TREE_COMMIT', runmeta.tree_commit(REPO))
    if args.image:
        if subprocess.run(['docker', 'image', 'inspect', args.image],
                          capture_output=True).returncode != 0:
            raise SystemExit(f'--image {args.image}: no such image (it is never built or pulled)')
        os.environ['BENCH_IMAGE'] = args.image
    args.func(args)


if __name__ == '__main__':
    main()
