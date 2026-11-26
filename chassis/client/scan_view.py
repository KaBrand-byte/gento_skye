#!/usr/bin/env python3
"""scan_view.py RUN_SCANS_DIR - render the lidar snapshots of a run (saved by dock.py, fetched by orin_task.sh).

RUN_SCANS_DIR/scans/<job>/NNN.npy (int16 mm, robot frame: x forward, y left, z up) + index.jsonl, and the
chassis' robot_model.json next to scans/.  Writes RUN_SCANS_DIR/img/<job>-NNN.png (top view with forward up, side
view; coloured by height; the robot's collision boxes drawn in) and RUN_SCANS_DIR/index.html listing them in order
with what each snapshot was taken for.  No robot needed: runs on the Orin after a run, or anywhere on a copy.
"""
import html
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))                    # chassis/: robot_model.py
import robot_model as RM  # noqa: E402

VIEW = dict(x=(-2.0, 3.5), y=(-2.5, 2.5), z=(-0.1, 2.0))    # m around the robot
MAX_POINTS = 80000


def load_cfg(run_dir):
    cfg = json.loads(json.dumps(RM.DEFAULT))
    try:
        with open(os.path.join(run_dir, 'robot_model.json')) as fh:
            user = json.load(fh)
    except (OSError, ValueError):
        return cfg
    for k, v in user.items():
        if k in ('phases', 'tray'):
            cfg[k].update(v)
        else:
            cfg[k] = v
    return cfg


def load_points(path):
    p = np.load(path).astype(np.float32) / 1000.0
    keep = ((p[:, 0] > VIEW['x'][0]) & (p[:, 0] < VIEW['x'][1]) & (p[:, 1] > VIEW['y'][0]) & (p[:, 1] < VIEW['y'][1])
            & (p[:, 2] > VIEW['z'][0]) & (p[:, 2] < VIEW['z'][1]))
    p = p[keep]
    if len(p) > MAX_POINTS:
        p = p[np.random.default_rng(0).choice(len(p), MAX_POINTS, replace=False)]
    return p


def snapshots(run_dir):
    """[(job, meta)] in the order they were taken."""
    out = []
    root = os.path.join(run_dir, 'scans')
    for job in sorted(os.listdir(root)) if os.path.isdir(root) else []:
        try:
            with open(os.path.join(root, job, 'index.jsonl')) as fh:
                metas = [json.loads(line) for line in fh if line.strip()]
        except (OSError, ValueError):
            continue
        out += [(job, m) for m in sorted(metas, key=lambda m: m['i'])]
    return out


def render(run_dir, job, meta, cfg, plt):
    p = load_points(os.path.join(run_dir, 'scans', job, meta['file']))
    fig, (top, side) = plt.subplots(1, 2, figsize=(14, 6.2), gridspec_kw=dict(width_ratios=[1, 1.25]))
    for ax in (top, side):
        ax.set_facecolor('#111111')
    if len(p):
        top.scatter(-p[:, 1], p[:, 0], c=p[:, 2], s=0.3, cmap='viridis', vmin=0.0, vmax=1.8, linewidths=0)
        side.scatter(p[:, 0], p[:, 2], c=p[:, 2], s=0.3, cmap='viridis', vmin=0.0, vmax=1.8, linewidths=0)
    colours = {'chassis': '#ff7f0e', 'torso': '#d62728', 'tray': '#e377c2', 'arms': '#ffffff',
               'upper_arms': '#bbbbbb', 'elbows': '#999999'}
    for name, b in RM.boxes(cfg):
        c = colours.get(name, '#ffffff')
        top.add_patch(plt.Rectangle((-b[3], b[0]), b[3] - b[2], b[1] - b[0], fill=False, ec=c, lw=0.8))
        side.add_patch(plt.Rectangle((b[0], b[4]), b[1] - b[0], b[5] - b[4], fill=False, ec=c, lw=0.8))
    top.set_xlim(-VIEW['y'][1], -VIEW['y'][0]); top.set_ylim(*VIEW['x']); top.set_aspect('equal')
    top.set_xlabel('left  <-  y (m)  ->  right'); top.set_ylabel('forward x (m)')
    top.set_xticks(np.arange(-2, 3)); top.set_xticklabels([str(-v) for v in np.arange(-2, 3)])
    top.set_title('top view (forward up)', fontsize=10)
    side.set_xlim(*VIEW['x']); side.set_ylim(*VIEW['z']); side.set_aspect('equal')
    side.set_xlabel('forward x (m)'); side.set_ylabel('height z (m)'); side.set_title('side view', fontsize=10)
    for ax in (top, side):
        ax.grid(color='#444444', lw=0.4)
    fig.suptitle('%s  #%d  %s  %d points / %d frames  map pose %s\n%s' % (
        job, meta['i'], meta.get('stamp', ''), meta.get('points', 0), meta.get('frames', 0), meta.get('pose'),
        meta.get('step', '')[:150]), fontsize=9)
    fig.tight_layout()
    os.makedirs(os.path.join(run_dir, 'img'), exist_ok=True)
    name = '%s-%03d.png' % (job, meta['i'])
    fig.savefig(os.path.join(run_dir, 'img', name), dpi=80)
    plt.close(fig)
    return name


def page(run_dir, rows):
    title = os.path.basename(os.path.normpath(run_dir))
    out = ['<!doctype html><meta charset="utf-8"><title>%s</title>' % html.escape(title),
           '<style>body{font-family:sans-serif;background:#222;color:#ddd;margin:16px}img{max-width:100%%}'
           'h2{margin-top:32px}.m{color:#aaa;font-size:13px}</style>',
           '<h1>%s</h1><p>%d lidar snapshots, robot frame (x forward, y left, z up); boxes: robot collision model'
           '</p>' % (html.escape(title), len(rows))]
    job = None
    for j, meta, img in rows:
        if j != job:
            out.append('<h2>%s</h2>' % html.escape(j)); job = j
        out.append('<p class="m">#%d %s - %s</p><img src="img/%s" loading="lazy">' % (
            meta['i'], html.escape(meta.get('stamp', '')), html.escape(meta.get('step', '')), html.escape(img)))
    with open(os.path.join(run_dir, 'index.html'), 'w', encoding='utf-8') as fh:
        fh.write('\n'.join(out))


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if not argv:
        print(__doc__); return 1
    run_dir = argv[0]
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    cfg = load_cfg(run_dir)
    rows = []
    for job, meta in snapshots(run_dir):
        try:
            rows.append((job, meta, render(run_dir, job, meta, cfg, plt)))
        except Exception as e:                              # one bad file does not stop the rest
            print('%s #%s not rendered: %r' % (job, meta.get('i'), e))
    page(run_dir, rows)
    print('%d snapshots rendered: %s' % (len(rows), os.path.join(run_dir, 'index.html')))
    return 0


if __name__ == '__main__':
    sys.exit(main())
