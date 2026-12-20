#!/usr/bin/env python3
"""Compute KPIs from results/runs/<exp>/run_k logs and write tables + plots to results/.

  python3 src/pursuit_eval/scripts/analyze.py [--runs-dir results/runs] [--out results]
"""
import argparse
import csv
import glob
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
EST = ['fused', 'camera', 'lidar', 'thermal']
COLORS = {'fused': '#1b7837', 'camera': '#d6604d', 'lidar': '#4393c3', 'thermal': '#e08214'}
REACQ_LIMIT = 90.0   # s: a loss not re-acquired within this time counts as a failure


DURATION = {'tracking': 240, 'nocams': 240, 'lowlight': 240, 'mission': 300, 'mission_nocams': 300}


def go_time(ev):
    """Sim time of GO. If the logger joined after the 'go' event, recover it from the mission end."""
    g = next((e['t'] for e in ev if e['event'] == 'go'), None)
    if g is not None:
        return g
    end = next((e for e in ev if e['event'] == 'mission_end'), None)
    if end is not None:
        return end['t'] - end['time']
    return min((e['t'] for e in ev), default=0.0)


def load_run(d):
    rows = list(csv.DictReader(open(os.path.join(d, 'tracking.csv'))))
    ev = [json.loads(line) for line in open(os.path.join(d, 'events.jsonl')) if line.strip()]
    sec = list(csv.DictReader(open(os.path.join(d, 'security.csv')))) if os.path.exists(
        os.path.join(d, 'security.csv')) else []
    return rows, ev, sec


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float('nan')


def detection_kpis(d, lim=1e9):
    """Raw per-sensor measurement error (detected point vs. ground-truth person, map frame)."""
    path = os.path.join(d, 'detections.csv')
    out = {}
    if not os.path.exists(path):
        return out
    for r in csv.DictReader(open(path)):
        if f(r['t']) > lim:
            continue
        e = math.hypot(f(r['det_x']) - f(r['gt_x']), f(r['det_y']) - f(r['gt_y']))
        if math.isfinite(e):
            out.setdefault(r['sensor'], []).append(e)
    return out


def tracking_kpis(rows):
    out = {}
    n = len(rows)
    for k in EST:
        err, cov = [], 0
        for r in rows:
            if r[f'{k}_status'] == 'tracking':
                cov += 1
                e = math.hypot(f(r[f'{k}_x']) - f(r['gt_x']), f(r[f'{k}_y']) - f(r['gt_y']))
                if math.isfinite(e):
                    err.append(e)
        err = np.array(err)
        out[k] = dict(rmse=float(np.sqrt(np.mean(err**2))) if err.size else float('nan'),
                      median=float(np.median(err)) if err.size else float('nan'),
                      p95=float(np.percentile(err, 95)) if err.size else float('nan'),
                      coverage=cov / max(n, 1), n=int(err.size))
    return out


def fusion_split(rows):
    """Fused error split by whether the camera-only filter was tracking at the same instant."""
    both, fused_only, cam_both = [], [], []
    for r in rows:
        if r['fused_status'] != 'tracking':
            continue
        e = math.hypot(f(r['fused_x']) - f(r['gt_x']), f(r['fused_y']) - f(r['gt_y']))
        if not math.isfinite(e):
            continue
        if r['camera_status'] == 'tracking':
            both.append(e)
            cam_both.append(math.hypot(f(r['camera_x']) - f(r['gt_x']), f(r['camera_y']) - f(r['gt_y'])))
        else:
            fused_only.append(e)
    return dict(both=both, fused_only=fused_only, cam_both=cam_both, n=len(rows))


def reacq_kpis(ev, t_end):
    """Loss = FOLLOW -> anything (except DONE); re-acquisition = next entry into FOLLOW."""
    losses = []
    t_go = go_time(ev)
    lost_t, lost_via = None, set()
    for e in ev:
        if e['event'] != 'state':
            continue
        if e['old'] == 'FOLLOW' and e['new'] not in ('DONE',):
            lost_t, lost_via = e['t'], set()
        elif lost_t is not None and e['new'] != 'FOLLOW':
            lost_via.add(e['new'])
        if e['new'] == 'FOLLOW' and lost_t is not None:
            losses.append(dict(t=lost_t - t_go, dt=e['t'] - lost_t, ok=e['t'] - lost_t <= REACQ_LIMIT,
                               via=sorted(lost_via)))
            lost_t = None
    if lost_t is not None:
        dt = t_end - (lost_t - t_go)
        losses.append(dict(t=lost_t - t_go, dt=dt, ok=False if dt > REACQ_LIMIT else None, via=sorted(lost_via)))
    return losses


def mission_kpis(ev):
    end = [e for e in ev if e['event'] == 'mission_end']
    shots = [e for e in ev if e['event'] == 'shot']
    first_follow = next((e['t'] for e in ev if e['event'] == 'state' and e['new'] == 'FOLLOW'), None)
    t_go = go_time(ev)
    return dict(success=bool(end and end[0]['success']), time=end[0]['time'] if end else float('nan'),
                shots=len(shots), hits=sum(1 for s in shots if s['hit']),
                first_contact=(first_follow - t_go) if first_follow is not None else float('nan'))


def security_kpis(sec):
    if not sec:
        return dict(n=0, room_acc=float('nan'), pos_err=float('nan'))
    ok = [r['room'] == r['gt_room'] for r in sec]
    pe = [math.hypot(f(r['x']) - f(r['gt_x']), f(r['y']) - f(r['gt_y'])) for r in sec]
    return dict(n=len(sec), room_acc=float(np.mean(ok)), pos_err=float(np.nanmedian(pe)))


def draw_map(ax):
    desc = os.path.join(REPO, 'src', 'pursuit_description')
    y = yaml.safe_load(open(os.path.join(desc, 'maps', 'office.yaml')))
    img = plt.imread(os.path.join(desc, 'maps', y['image']))
    h, w = img.shape[:2]
    ox, oy = y['origin'][:2]
    r = y['resolution']
    ax.imshow(img, cmap='gray', extent=[ox, ox + w * r, oy, oy + h * r], origin='upper', vmin=0, vmax=255)
    b = yaml.safe_load(open(os.path.join(desc, 'config', 'building.yaml')))
    for name, (x0, y0, x1, y1) in b['rooms'].items():
        ax.text((x0 + x1) / 2, y1 - 0.35, name, ha='center', fontsize=7, color='0.35')
    for c in b['security_cameras']:
        ax.plot(c['pose'][0], c['pose'][1], 'k^', ms=7)
    ax.set_xlim(-8.3, 8.3)
    ax.set_ylim(-5.3, 5.3)
    ax.set_aspect('equal')


def plot_run(rows, ev, path, title):
    t = np.array([f(r['t']) for r in rows])
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13, 4.6), gridspec_kw={'width_ratios': [1.45, 1]})
    draw_map(a1)
    gx, gy = np.array([f(r['gt_x']) for r in rows]), np.array([f(r['gt_y']) for r in rows])
    rx, ry = np.array([f(r['robot_x']) for r in rows]), np.array([f(r['robot_y']) for r in rows])
    fx = np.array([f(r['fused_x']) if r['fused_status'] == 'tracking' else np.nan for r in rows])
    fy = np.array([f(r['fused_y']) if r['fused_status'] == 'tracking' else np.nan for r in rows])
    a1.plot(gx, gy, color='m', lw=1.5, label='person (ground truth)')
    a1.plot(fx, fy, color=COLORS['fused'], lw=1, ls='--', label='fused EKF estimate')
    a1.plot(rx, ry, color='k', lw=1, alpha=0.7, label='robot')
    for e in ev:
        if e['event'] == 'shot':
            i = np.searchsorted(t, e['t'] - go_time(ev))
            i = min(i, len(rx) - 1)
            a1.plot(rx[i], ry[i], 'r*' if e['hit'] else 'kx', ms=12)
    a1.legend(loc='lower right', fontsize=7)
    a1.set_title(title, fontsize=9)
    for k in EST:
        e = np.array([math.hypot(f(r[f'{k}_x']) - f(r['gt_x']), f(r[f'{k}_y']) - f(r['gt_y']))
                      if r[f'{k}_status'] == 'tracking' else np.nan for r in rows])
        a2.plot(t, e, color=COLORS[k], lw=1.2 if k == 'fused' else 0.8, label=k)
    st = [r['state'] for r in rows]
    shade = {'LAST_KNOWN': '#fde0dd', 'GO_TO_ROOM': '#fee391', 'SEARCH': '#d9f0a3', 'PATROL': '#c6dbef'}
    i0 = 0
    for i in range(1, len(st) + 1):
        if i == len(st) or st[i] != st[i0]:
            if st[i0] in shade:
                a2.axvspan(t[i0], t[min(i, len(t) - 1)], color=shade[st[i0]], lw=0)
            i0 = i
    a2.set_ylim(0, 1.2)
    a2.set_xlabel('time since start [s]')
    a2.set_ylabel('position error [m] (only while tracking)')
    a2.legend(fontsize=7, ncol=4, loc='upper right')
    a2.set_title('estimate error; shaded = robot not in FOLLOW', fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs-dir', default=os.path.join(REPO, 'results', 'runs'))
    ap.add_argument('--out', default=os.path.join(REPO, 'results'))
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, 'plots'), exist_ok=True)
    summary = {}
    for exp_dir in sorted(glob.glob(os.path.join(a.runs_dir, '*'))):
        exp = os.path.basename(exp_dir)
        runs = []
        for d in sorted(glob.glob(os.path.join(exp_dir, 'run_*'))):
            if not os.path.exists(os.path.join(d, 'tracking.csv')):
                continue
            rows, ev, sec = load_run(d)
            lim = DURATION.get(exp, 1e9)          # same observation window for every run of an experiment
            rows = [r for r in rows if f(r['t']) <= lim]
            tg = go_time(ev)
            ev = [e for e in ev if e['event'] == 'go' or e['t'] - tg <= lim + 0.5]
            if len(rows) < 50:
                continue
            t_end = f(rows[-1]['t'])
            r = dict(run=os.path.basename(d), duration=t_end, tracking=tracking_kpis(rows),
                     losses=reacq_kpis(ev, t_end), mission=mission_kpis(ev), security=security_kpis(sec))
            r['_det'] = detection_kpis(d, lim)
            r['_split'] = fusion_split(rows)
            runs.append(r)
            plot_run(rows, ev, os.path.join(a.out, 'plots', f'{exp}_{r["run"]}.png'), f'{exp} / {r["run"]}')
        if runs:
            summary[exp] = runs
    split = {}
    for exp, runs in summary.items():
        acc = dict(both=[], fused_only=[], cam_both=[], n=0)
        for r in runs:
            sp = r.pop('_split')
            for k in ('both', 'fused_only', 'cam_both'):
                acc[k] += sp[k]
            acc['n'] += sp['n']
        split[exp] = acc
    det = {exp: {} for exp in summary}
    for exp, runs in summary.items():
        for r in runs:
            for sname, errs in r.pop('_det').items():
                det[exp].setdefault(sname, []).extend(errs)
    det_summary = {exp: {sn: dict(n=len(e), median=float(np.median(e)), p95=float(np.percentile(e, 95)),
                                  outliers=float(np.mean(np.array(e) > 1.0)))
                         for sn, e in v.items()} for exp, v in det.items()}
    json.dump(summary, open(os.path.join(a.out, 'summary.json'), 'w'), indent=1)
    json.dump(det_summary, open(os.path.join(a.out, 'detections_summary.json'), 'w'), indent=1)

    lines = ['# KPI results (auto-generated by analyze.py)\n']
    # ---- tracking accuracy table
    lines.append('## Tracking accuracy (position error while the estimator reports "tracking")\n')
    lines.append('| experiment | estimator | RMSE [m] | median [m] | p95 [m] | coverage [% of time] | runs |')
    lines.append('|---|---|---|---|---|---|---|')
    agg = {}
    for exp, runs in summary.items():
        for k in EST:
            rm = [r['tracking'][k]['rmse'] for r in runs if math.isfinite(r['tracking'][k]['rmse'])]
            md = [r['tracking'][k]['median'] for r in runs if math.isfinite(r['tracking'][k]['median'])]
            p95 = [r['tracking'][k]['p95'] for r in runs if math.isfinite(r['tracking'][k]['p95'])]
            cv = [r['tracking'][k]['coverage'] for r in runs]
            agg[(exp, k)] = (np.mean(rm) if rm else np.nan, np.std(rm) if rm else np.nan, np.mean(cv), np.std(cv))
            lines.append(f'| {exp} | {k} | {np.mean(rm) if rm else float("nan"):.3f} ± {np.std(rm) if rm else 0:.3f} '
                         f'| {np.mean(md) if md else float("nan"):.3f} | {np.mean(p95) if p95 else float("nan"):.3f} '
                         f'| {100 * np.mean(cv):.1f} ± {100 * np.std(cv):.1f} | {len(runs)} |')
    # ---- what fusion adds
    lines.append('\n## What fusion adds over the camera (all runs pooled)\n')
    lines.append('| experiment | time both track [%] | RMSE fused / camera there [m] | '
                 'time only fused tracks [%] | fused RMSE there [m] | fused median there [m] |')
    lines.append('|---|---|---|---|---|---|')
    for exp, sp in split.items():
        if not sp['n']:
            continue
        rm = lambda v: float(np.sqrt(np.mean(np.square(v)))) if v else float('nan')  # noqa: E731
        lines.append(f'| {exp} | {100 * len(sp["both"]) / sp["n"]:.1f} | {rm(sp["both"]):.3f} / {rm(sp["cam_both"]):.3f} | '
                     f'{100 * len(sp["fused_only"]) / sp["n"]:.1f} | {rm(sp["fused_only"]):.3f} | '
                     f'{np.median(sp["fused_only"]) if sp["fused_only"] else float("nan"):.3f} |')
    # ---- raw detections
    lines.append('\n## Raw detector accuracy (every detection vs. ground truth)\n')
    lines.append('| experiment | sensor | detections | median error [m] | p95 [m] | > 1 m (false/ghost) |')
    lines.append('|---|---|---|---|---|---|')
    for exp, v in det_summary.items():
        for sn in ('camera', 'lidar', 'thermal'):
            if sn in v:
                x = v[sn]
                lines.append(f'| {exp} | {sn} | {x["n"]} | {x["median"]:.2f} | {x["p95"]:.2f} | '
                             f'{100 * x["outliers"]:.1f} % |')
    # ---- re-acquisition
    lines.append('\n## Re-acquisition after losing the person (FOLLOW -> ... -> FOLLOW)\n')
    lines.append(f'Success = re-acquired within {REACQ_LIMIT:.0f} s. Losses still open at the end of a run with less '
                 'than that time left are excluded.\n')
    lines.append('| experiment | losses | success rate | mean time [s] | median time [s] | max [s] | '
                 'long losses (>5 s) | median time long [s] |')
    lines.append('|---|---|---|---|---|---|---|---|')
    reacq = {}
    for exp, runs in summary.items():
        L = [x for r in runs for x in r['losses'] if x['ok'] is not None]
        if not L:
            continue
        dts = np.array([x['dt'] for x in L if x['ok']])
        longl = [x for x in L if x['dt'] > 5.0 or x['ok'] is False]
        dl = np.array([x['dt'] for x in longl if x['ok']])
        reacq[exp] = (L, dts, longl, dl)
        lines.append(f'| {exp} | {len(L)} | {100 * np.mean([x["ok"] for x in L]):.0f} % | '
                     f'{dts.mean() if dts.size else float("nan"):.1f} | {np.median(dts) if dts.size else float("nan"):.1f} | '
                     f'{dts.max() if dts.size else float("nan"):.1f} | {len(longl)} '
                     f'({100 * np.mean([bool(x["ok"]) for x in longl]) if longl else float("nan"):.0f} % ok) | '
                     f'{np.median(dl) if dl.size else float("nan"):.1f} |')
    # ---- mission
    lines.append('\n## Mission (find, follow and tag)\n')
    lines.append('| experiment | runs | success | time-to-hit mean ± std [s] | first contact [s] | shots / hits |')
    lines.append('|---|---|---|---|---|---|')
    for exp, runs in summary.items():
        if not any(r['mission']['shots'] or r['mission']['success'] for r in runs) and 'mission' not in exp:
            continue
        ok = [r['mission']['success'] for r in runs]
        tt = [r['mission']['time'] for r in runs if r['mission']['success']]
        fc = [r['mission']['first_contact'] for r in runs if math.isfinite(r['mission']['first_contact'])]
        lines.append(f'| {exp} | {len(runs)} | {sum(ok)}/{len(runs)} ({100 * np.mean(ok):.0f} %) | '
                     f'{np.mean(tt) if tt else float("nan"):.1f} ± {np.std(tt) if tt else 0:.1f} | '
                     f'{np.mean(fc) if fc else float("nan"):.1f} | '
                     f'{sum(r["mission"]["shots"] for r in runs)} / {sum(r["mission"]["hits"] for r in runs)} |')
    # ---- security cams
    lines.append('\n## Security-camera reports\n')
    lines.append('| experiment | reports | room correct | median position error [m] |')
    lines.append('|---|---|---|---|')
    for exp, runs in summary.items():
        n = sum(r['security']['n'] for r in runs)
        if n == 0:
            continue
        acc = np.nansum([r['security']['room_acc'] * r['security']['n'] for r in runs]) / n
        pe = np.nanmean([r['security']['pos_err'] for r in runs if r['security']['n']])
        lines.append(f'| {exp} | {n} | {100 * acc:.1f} % | {pe:.2f} |')
    open(os.path.join(a.out, 'kpi_tables.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # ---- aggregate plots
    exps = [e for e in ('tracking', 'nocams', 'lowlight') if (e, 'fused') in agg]
    if exps:
        fig, axs = plt.subplots(1, 2, figsize=(11, 3.8))
        w = 0.8 / len(EST)
        for i, k in enumerate(EST):
            xs = np.arange(len(exps)) + (i - 1.5) * w
            axs[0].bar(xs, [agg[(e, k)][0] for e in exps], w, yerr=[agg[(e, k)][1] for e in exps],
                       color=COLORS[k], label=k, capsize=2)
            axs[1].bar(xs, [100 * agg[(e, k)][2] for e in exps], w, yerr=[100 * agg[(e, k)][3] for e in exps],
                       color=COLORS[k], label=k, capsize=2)
        for ax, yl in zip(axs, ['RMSE while tracking [m]', 'time with a valid track [%]']):
            ax.set_xticks(np.arange(len(exps)))
            ax.set_xticklabels(exps, fontsize=8)
            ax.set_ylabel(yl)
            ax.grid(axis='y', alpha=0.3)
        axs[0].legend(fontsize=8)
        fig.suptitle('Sensor ablation: single-sensor EKFs vs fused EKF on the same runs', fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, 'plots', 'ablation_tracking.png'), dpi=150)
        plt.close(fig)
    if reacq:
        fig, ax = plt.subplots(figsize=(6.5, 3.8))
        labels = {'tracking': 'with security cameras', 'nocams': 'without security cameras',
                  'lowlight': 'low light (with cameras)'}
        for name in [n for n in ('tracking', 'nocams', 'lowlight') if n in reacq]:
            L, _, longl, _ = reacq[name]
            if not longl:
                continue
            tt = sorted(x['dt'] for x in longl if x['ok'])
            ax.step([0] + tt + [REACQ_LIMIT], 100 * np.array([0] + list(range(1, len(tt) + 1)) + [len(tt)]) / len(longl),
                    where='post', lw=2, label=f'{labels.get(name, name)} (n={len(longl)})')
        ax.set_xlim(0, REACQ_LIMIT)
        ax.set_ylim(0, 105)
        ax.set_xlabel('time since contact was lost [s]')
        ax.set_ylabel('long losses re-acquired [%]')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc='lower right')
        ax.set_title('Re-acquisition after losses longer than 5 s', fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, 'plots', 'reacquisition.png'), dpi=150)
        plt.close(fig)
    mexps = [e for e in summary if 'mission' in e]
    if mexps:
        fig, ax = plt.subplots(figsize=(6.5, 3.8))
        for e in mexps:
            tt = sorted(r['mission']['time'] for r in summary[e] if r['mission']['success'])
            n = len(summary[e])
            ax.step([0] + tt, np.arange(len(tt) + 1) / n * 100, where='post', label=e, lw=2)
        ax.set_xlabel('time since start [s]')
        ax.set_ylabel('missions completed (target tagged) [%]')
        ax.set_ylim(0, 105)
        ax.grid(alpha=0.3)
        ax.legend()
        ax.set_title('Mission success vs time', fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, 'plots', 'mission_cdf.png'), dpi=150)
        plt.close(fig)


if __name__ == '__main__':
    main()
