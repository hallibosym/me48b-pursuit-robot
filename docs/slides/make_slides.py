#!/usr/bin/env python3
"""Build the 15-minute presentation (docs/slides/slides.pptx) from the figures and results/summary.json.

    python3 -m venv /tmp/pptx && /tmp/pptx/bin/pip install python-pptx
    /tmp/pptx/bin/python docs/slides/make_slides.py
"""
import json
import math
import os

import numpy as np
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN
from pptx.util import Inches, Pt

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
FIG = os.path.join(REPO, 'docs', 'figures')
PLOTS = os.path.join(REPO, 'results', 'plots')
NAVY = RGBColor(0x1F, 0x3A, 0x5F)
CORAL = RGBColor(0xD9, 0x5D, 0x39)
GREY = RGBColor(0x55, 0x55, 0x55)
LIGHT = RGBColor(0xF2, 0xF4, 0xF7)

SECTIONS = {1: 'Problem & KPIs', 2: 'System & simulation', 3: 'Perception & fusion',
            4: 'Behaviour, results & demo'}

# ------------------------------------------------------------------ numbers from the evaluation
S = json.load(open(os.path.join(REPO, 'results', 'summary.json')))


def trk(exp, est, key):
    v = [r['tracking'][est][key] for r in S.get(exp, []) if math.isfinite(r['tracking'][est][key])]
    return float(np.mean(v)) if v else float('nan')


def reacq(exp):
    L = [x for r in S.get(exp, []) for x in r['losses'] if x['ok'] is not None]
    ok = [x for x in L if x['ok']]
    longl = [x for x in L if x['dt'] > 5.0 or x['ok'] is False]
    dl = [x['dt'] for x in longl if x['ok']]
    return dict(n=len(L), rate=100 * len(ok) / max(len(L), 1),
                med=float(np.median([x['dt'] for x in ok])) if ok else float('nan'),
                nlong=len(longl), rate_long=100 * np.mean([bool(x['ok']) for x in longl]) if longl else float('nan'),
                med_long=float(np.median(dl)) if dl else float('nan'))


def mission(exp):
    R = S.get(exp, [])
    ok = [r for r in R if r['mission']['success']]
    tt = [r['mission']['time'] for r in ok]
    return dict(n=len(R), ok=len(ok), t=float(np.mean(tt)) if tt else float('nan'),
                sd=float(np.std(tt)) if tt else float('nan'),
                shots=sum(r['mission']['shots'] for r in R), hits=sum(r['mission']['hits'] for r in R))


def fmt(x, d=2):
    return '–' if not math.isfinite(x) else f'{x:.{d}f}'


# ------------------------------------------------------------------ slide helpers
prs = Presentation()
prs.slide_width, prs.slide_height = Inches(13.333), Inches(7.5)
BLANK = prs.slide_layouts[6]
count = [0]


def text(slide, x, y, w, h, lines, size=18, color=GREY, bold=False, align=PP_ALIGN.LEFT, bullet=False):
    """Text box. lines: str or list; an item (1, 'text') is a sub-point (smaller, dash)."""
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    for i, ln in enumerate(lines if isinstance(lines, list) else [lines]):
        lvl = 0
        if isinstance(ln, tuple):
            lvl, ln = ln
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        prefix = '–  ' if lvl else ('•  ' if bullet else '')
        p.text = prefix + ln
        p.alignment = align
        p.space_after = Pt(6)
        if lvl:
            p.left_indent = Inches(0.35)
        for r in p.runs:
            r.font.name = 'Arial'
            r.font.size = Pt(size - 2 * lvl)
            r.font.color.rgb = color if not lvl else GREY
            r.font.bold = bold and not lvl
    return tb


def slide(title, section, notes=''):
    count[0] += 1
    s = prs.slides.add_slide(BLANK)
    bar = s.shapes.add_shape(1, 0, 0, prs.slide_width, Inches(1.0))
    bar.fill.solid()
    bar.fill.fore_color.rgb = NAVY
    bar.line.fill.background()
    text(s, 0.45, 0.17, 11.5, 0.7, title, size=28, color=RGBColor(255, 255, 255), bold=True)
    text(s, 0.45, 7.0, 9, 0.4, f'{section}. {SECTIONS[section]}  ·  [Presenter {section}]', size=11, color=GREY)
    text(s, 12.2, 7.0, 0.8, 0.4, str(count[0]), size=11, color=GREY, align=PP_ALIGN.RIGHT)
    if notes:
        s.notes_slide.notes_text_frame.text = notes
    return s


def pic(s, path, x, y, w=None, h=None):
    if os.path.exists(path):
        return s.shapes.add_picture(path, Inches(x), Inches(y), Inches(w) if w else None, Inches(h) if h else None)
    text(s, x, y, w or 4, 0.5, f'[missing {os.path.basename(path)}]', size=12, color=CORAL)


def table(s, x, y, w, rows, col_w=None, size=13, highlight_rows=()):
    nr, nc = len(rows), len(rows[0])
    t = s.shapes.add_table(nr, nc, Inches(x), Inches(y), Inches(w), Inches(0.38 * nr)).table
    for j in range(nc):
        if col_w:
            t.columns[j].width = Inches(col_w[j])
    for i, row in enumerate(rows):
        for j, v in enumerate(row):
            c = t.cell(i, j)
            c.text = str(v) if str(v) else ' '
            p = c.text_frame.paragraphs[0]
            p.runs[0].font.name = 'Arial'
            p.runs[0].font.size = Pt(size)
            p.runs[0].font.bold = i == 0 or i in highlight_rows
            p.runs[0].font.color.rgb = RGBColor(255, 255, 255) if i == 0 else GREY
            c.fill.solid()
            c.fill.fore_color.rgb = NAVY if i == 0 else (RGBColor(0xFD, 0xEB, 0xE4) if i in highlight_rows else LIGHT)
    return t


# ------------------------------------------------------------------ 1. title
count[0] += 1
s = prs.slides.add_slide(BLANK)
bg = s.shapes.add_shape(1, 0, 0, prs.slide_width, prs.slide_height)
bg.fill.solid()
bg.fill.fore_color.rgb = NAVY
bg.line.fill.background()
text(s, 0.8, 2.0, 11.7, 1.6, 'Multi-Sensor Person Tracking and Pursuit Robot\nwith Building-Wide Camera Assistance',
     size=34, color=RGBColor(255, 255, 255), bold=True)
text(s, 0.8, 4.1, 11.7, 0.6, 'ME 48B Introduction to Mobile Robotics: term project', size=20,
     color=RGBColor(0xF4, 0xA2, 0x61))
text(s, 0.8, 4.9, 11.7, 1.0, '[Member 1]  ·  [Member 2]  ·  [Member 3]  ·  [Member 4]\nBogazici University · 22 December 2026',
     size=16, color=RGBColor(0xDD, 0xDD, 0xDD))
s.notes_slide.notes_text_frame.text = 'Presenter 1 opens. ~20 s.'

# ------------------------------------------------------------------ section 1: problem & KPIs
s = slide('The task: find, follow and tag a person indoors', 1,
          'Explain the scenario in one breath: patrol robot, person moves through an office, the robot loses sight '
          'when the person turns into a room, and the fixed security cameras tell it where to look.')
text(s, 0.5, 1.3, 6.2, 5.5, [
    'A patrol robot must detect, track and follow a moving person through an office building',
    'Sight is lost at corners, doors and when the person sprints (1.0 m/s vs robot 0.45 m/s)',
    'Fixed security cameras (like any real building) report which room the person is in',
    'Final goal: aim a pan-tilt turret and tag the person with a simulated launcher',
    'Fully simulated: Gazebo Harmonic + ROS 2 Jazzy + Nav2; ground truth used only for scoring',
], size=19, bullet=True)
pic(s, os.path.join(FIG, 'camera_views.png'), 6.9, 1.4, w=6.0)
text(s, 6.9, 4.45, 6.0, 0.8, 'Top: robot RGB, depth, thermal. Bottom: three of the four security cameras.', size=12)

s = slide('What we measure: KPIs and protocol', 1,
          'Stress that every KPI is measured against simulator ground truth, on repeated seeded runs, and that the '
          'ablation filters run on the SAME data as the fused one: a fair comparison.')
table(s, 0.5, 1.35, 12.3, [
    ['KPI', 'Definition', 'Compared'],
    ['Tracking error', 'RMSE / median / p95 of estimate vs. ground truth while a track is reported; coverage = % '
                       'of time with a valid track', 'fused vs camera-only vs LiDAR-only vs thermal-only'],
    ['Re-acquisition', 'each loss of contact (FOLLOW → … → FOLLOW): success within 90 s and time to re-acquire',
     'with vs without security cameras'],
    ['Mission', 'success rate and time-to-hit (find → follow → tag) in a 300 s budget', 'with vs without security cameras'],
    ['Robustness', 'the same tracking KPIs in a dark building', 'normal vs low light'],
], col_w=[2.2, 6.6, 3.5], size=14)
text(s, 0.5, 4.2, 12.3, 2.5, [
    'Protocol: 5 seeded runs per condition (random walk on the building graph, pauses, random sprints)',
    'Single-sensor "shadow" EKFs run in parallel on identical data: a fair ablation',
    'One launch command, launch arguments switch sensors, cameras, firing and lighting',
], size=17, bullet=True)

s = slide('What we changed from the proposal, and why', 1,
          'Be upfront: these are deliberate scope decisions, all documented in the report and README.')
table(s, 0.5, 1.35, 12.3, [
    ['Proposal', 'Delivered', 'Reason'],
    ['ROS 2 Humble + Gazebo Fortress', 'ROS 2 Jazzy + Gazebo Harmonic', 'what runs natively on Ubuntu 24.04'],
    ['TurtleBot 4', 'TurtleBot3 Waffle + our sensor/turret SDF', 'TB4 sim not packaged for Jazzy; TB3 is'],
    ['YOLO person detector', 'colour (HSV) + depth detector', 'Gazebo person is a simple model, so no GPU training needed'],
    ['Real launcher', 'pan-tilt turret + ray-cast referee', 'safe, measurable hit/miss with miss distance'],
    ['—', 'person sprints, single-sensor shadow EKFs', 'needed to create and to measure losses fairly'],
], col_w=[3.3, 4.4, 4.6], size=14)

# ------------------------------------------------------------------ section 2: system & simulation
s = slide('Simulated building and robot', 2,
          'building.yaml is the single source of truth: world generator, room polygons, security cameras and the '
          "person's waypoint graph all come from it. Room SW has no camera on purpose.")
pic(s, os.path.join(FIG, 'map_vs_walls.png'), 0.5, 1.3, w=5.6)
text(s, 6.4, 1.3, 6.5, 5.5, [
    '16 m × 10 m office: corridor + 4 rooms, 5 doors, 9 furniture boxes',
    '4 security cameras (320×240, 4 Hz); room SW deliberately uncovered',
    'Person: 1.75 m, magenta suit, 310 K; seeded random walk 0.32 m/s + sprints 1.0 m/s',
    'TurtleBot3 Waffle + 360° LiDAR, RGB-D 69° FOV, thermal 160×120, IMU, pan-tilt turret',
    'Map: slam_toolbox on a scripted tour (left: map in black, true walls in red)',
    'Bug found & fixed: stock TB3 IMU link was not attached, so robot_localization diverged',
], size=17, bullet=True)

s = slide('ROS 2 architecture', 2,
          'Walk the data flow: bridge → detectors → EKF → manager → Nav2 / turret. Standard stack (blue): ros_gz_bridge, '
          'robot_localization, AMCL, Nav2. Ours (green): perception, behaviour, evaluation. Red nodes are the only ones '
          'that see ground truth: they live on the simulation side.')
pic(s, os.path.join(FIG, 'node_graph_tb.png'), 1.2, 1.1, h=5.55)
text(s, 0.5, 6.62, 12.3, 0.4, 'ros2 launch pursuit_bringup demo.launch.py  use_camera:= use_lidar:= use_thermal:= '
     'use_security:= lowlight:= fire:=', size=13, color=NAVY)

# ------------------------------------------------------------------ section 3: perception & fusion
s = slide('Three detectors → range & bearing in the map frame', 3,
          'Each detector outputs the same message: sensor origin + list of (range, bearing) candidates in the map frame.')
table(s, 0.5, 1.35, 12.3, [
    ['Sensor', 'Detection', 'Range', 'Strength / weakness'],
    ['RGB-D camera', 'HSV segmentation of the suit', 'median depth in blob + body radius',
     'identity + accurate; 69° FOV, needs light'],
    ['2D LiDAR', 'range-jump clusters not on the static map', 'cluster centre',
     '360°, very precise; no identity'],
    ['Thermal', 'pixels > 303 K', 'silhouette height (pinhole)', 'works in the dark; coarse range'],
    ['Security cams', 'same colour detector', 'feet pixel → floor plane z = 0', 'room + floor position, building-wide'],
], col_w=[2.0, 3.6, 3.4, 3.3], size=14)
text(s, 0.5, 4.5, 12.3, 2.3, [
    'Pose at the sensor time stamp: interpolate /odometry/filtered history + AMCL map→odom',
    'RGB is paired with the depth frame of the same stamp; stale poses are refused, never guessed',
], size=17, bullet=True)

s = slide('Target EKF: constant-velocity model, gated fusion', 3,
          'Range/bearing measurement is non-linear in the Cartesian state, hence the EKF. Bearing-only update for '
          'thermal frames without a reliable range.')
text(s, 0.5, 1.3, 6.4, 5.6, [
    'State x = [px, py, vx, vy] in the map frame, white-acceleration noise σa = 0.6 m/s²',
    'h(x) = [‖p − s‖, atan2(py − sy, px − sx)]: Jacobian H, Joseph-form update',
    'Noise: camera σr = 0.08 + 0.06 r, LiDAR σr = 0.06 m, thermal σr = 0.1 r; σθ 1.5–2°',
    'Data association: nearest candidate inside a χ² gate (99 %)',
    'Lost → coast with decaying velocity; re-acquire only from a ranged camera/thermal detection',
    'Identity rule: LiDAR (no identity) may only update a track the camera/thermal confirmed < 4 s ago',
], size=17, bullet=True)
text(s, 7.2, 1.4, 5.7, 5.2, [
    'Lesson learned: time synchronisation',
    (1, 'First version: Python TF lookups at the image stamp mostly failed → stale transform'),
    (1, 'Result: 18–28° bearing error while the robot turned, RMSE ≈ 8 m'),
    (1, 'Fix: own pose history interpolated at the stamp, refuse stale poses'),
    (1, 'Bearing error → ≈ 1.3°'),
], size=17, color=NAVY)

s = slide('Result: fusion vs single sensors', 3,
          'Read the bar chart: left is accuracy while tracking, right is how much of the time each filter has a track. '
          'Fusion keeps the accuracy of the best sensor and the coverage of the union.')
pic(s, os.path.join(PLOTS, 'ablation_tracking.png'), 0.3, 1.2, w=8.3)
rows = [['Estimator', 'RMSE [m]', 'median [m]', 'coverage']]
for est in ('fused', 'camera', 'lidar', 'thermal'):
    rows.append([est, fmt(trk('tracking', est, 'rmse')), fmt(trk('tracking', est, 'median')),
                 f"{100 * trk('tracking', est, 'coverage'):.0f} %"])
table(s, 8.8, 1.4, 4.2, rows, col_w=[1.2, 1.0, 1.1, 0.9], size=13, highlight_rows=(1,))
ll = [['Low light', 'RMSE [m]', 'coverage']]
for est in ('fused', 'camera', 'thermal'):
    ll.append([est, fmt(trk('lowlight', est, 'rmse')), f"{100 * trk('lowlight', est, 'coverage'):.0f} %"])
table(s, 8.8, 3.9, 4.2, ll, col_w=[1.4, 1.4, 1.4], size=13, highlight_rows=(1,))
text(s, 0.5, 4.75, 8.2, 2.2, [
    f"Fusion buys coverage: track {100 * trk('tracking', 'fused', 'coverage'):.0f} % of the time vs "
    f"{100 * trk('tracking', 'camera', 'coverage'):.0f} % camera-only; same median error (0.10 m)",
    'Camera-only is slightly more accurate while it tracks, but only tracks the easy moments',
    'LiDAR alone follows chair edges (no identity) → RMSE > 1 m',
    'In the dark the camera is blind; thermal + LiDAR keep the fused RMSE at 0.22 m',
], size=14, bullet=True)
text(s, 8.8, 6.25, 4.2, 0.5, '5 runs × 240 s per condition', size=11)

# ------------------------------------------------------------------ section 4: behaviour, results, demo
s = slide('Pursuit behaviour: state machine on Nav2 actions', 4,
          'FOLLOW drives 1.2 m behind the predicted position. On loss: last known → camera room → spin search → patrol. '
          'Fire only when the three conditions hold.')
pic(s, os.path.join(FIG, 'state_machine.png'), 0.3, 1.2, w=8.6)
text(s, 9.1, 1.3, 3.9, 5.6, [
    'NavigateToPose goals 1.2 m behind the person, predicted 0.8 s ahead',
    'Security report fresher than 3 s → GO_TO_ROOM',
    'Fire: range ≤ 3 m, line of sight, aim error < 4°',
    'Referee: actual joint angles + true poses, 8 m/s projectile',
], size=15, bullet=True)

nc, n0 = reacq('tracking'), reacq('nocams')
s = slide('Result: re-acquisition with vs without security cameras', 4,
          'Short losses (person briefly out of view) are recovered by the EKF alone. The cameras matter for the long '
          'losses: when the person is in another room. Without them 2 of 18 long losses were never recovered.')
pic(s, os.path.join(PLOTS, 'reacquisition.png'), 0.3, 1.2, w=7.2)
table(s, 7.8, 1.4, 5.2, [
    ['', 'with cameras', 'without'],
    ['losses', nc['n'], n0['n']],
    ['re-acquired ≤ 90 s', f"{nc['rate']:.0f} %", f"{n0['rate']:.0f} %"],
    ['median time [s]', fmt(nc['med'], 1), fmt(n0['med'], 1)],
    ['long losses (> 5 s)', nc['nlong'], n0['nlong']],
    ['  re-acquired', f"{nc['rate_long']:.0f} %", f"{n0['rate_long']:.0f} %"],
    ['  median time [s]', fmt(nc['med_long'], 1), fmt(n0['med_long'], 1)],
    ['time with a track', f"{100 * trk('tracking', 'fused', 'coverage'):.0f} %",
     f"{100 * trk('nocams', 'fused', 'coverage'):.0f} %"],
], col_w=[2.2, 1.5, 1.5], size=14, highlight_rows=(5, 7))
text(s, 7.8, 5.0, 5.2, 1.8, ['Short losses: the EKF prediction + a spin is enough (slightly faster without cameras). '
                             'Long losses: only the cameras recover all of them. Room correct in 98.6 % of 7 648 '
                             'camera reports, median floor error 0.14 m.'], size=13)

mc, m0 = mission('mission'), mission('mission_nocams')
s = slide('Result: full mission (find → follow → tag)', 4,
          'Start: the person hides somewhere in the building. Without cameras the robot can only patrol.')
pic(s, os.path.join(PLOTS, 'mission_cdf.png'), 0.3, 1.2, w=7.2)
table(s, 7.8, 1.4, 5.2, [
    ['', 'with cameras', 'without'],
    ['success', f"{mc['ok']}/{mc['n']}", f"{m0['ok']}/{m0['n']}"],
    ['time-to-hit [s]', f"{fmt(mc['t'], 1)} ± {fmt(mc['sd'], 1)}", f"{fmt(m0['t'], 1)} ± {fmt(m0['sd'], 1)}"],
    ['shots / hits', f"{mc['shots']} / {mc['hits']}", f"{m0['shots']} / {m0['hits']}"],
], col_w=[2.0, 1.6, 1.6], size=14, highlight_rows=(2,))
text(s, 7.8, 3.2, 5.2, 3.0, [
    'Same seed and hidden start room for both variants: with cameras faster in all 5 pairs',
    'Without cameras the robot searches room by room; with them it drives straight to the reported room',
    '10 of 11 shots hit, at 1.0–2.9 m, torso height',
], size=14, bullet=True)

s = slide('Demo', 4, 'Play docs/media/demo.mp4 (sped up). Point out: camera report, room change, follow, turret, hit.')
pic(s, os.path.join(FIG, 'demo_frame.png'), 0.4, 1.2, w=9.0)
text(s, 9.6, 1.3, 3.5, 5.4, [
    'Video: docs/media/demo.mp4 (1 min 51 s)',
    'Part 1 (real time): cam_ne reports the hidden person, robot drives there, follows, fires: HIT',
    'Part 2 (1.5×): sprints → losses → last known position → camera-reported room → re-acquired',
    'Left Gazebo, right RViz with live camera / thermal detections',
], size=15, bullet=True)

s = slide('Conclusions and future work', 4,
          'Close with the main message: fusion + building cameras make the robot robust to losing sight. '
          'Then thank and take questions.')
text(s, 0.5, 1.3, 6.3, 5.6, [
    'End-to-end pursuit in simulation, one launch command, 25 evaluated runs',
    f"Tracking: fused RMSE {trk('tracking', 'fused', 'rmse'):.2f} m (median 0.10 m), track "
    f"{100 * trk('tracking', 'fused', 'coverage'):.0f} % of the time; fusion adds coverage, thermal adds the dark",
    f"Security cameras: {nc['rate']:.0f} % of losses re-acquired (vs {n0['rate']:.0f} %), all long losses, "
    f"+{100 * (trk('tracking', 'fused', 'coverage') - trk('nocams', 'fused', 'coverage')):.0f} pp time with a track",
    f"Mission: 5/5 either way, {m0['t'] / mc['t']:.1f}× faster with cameras; 10/11 shots hit",
    'Lesson: time stamps and system load mattered more than the filter design',
], size=16, bullet=True)
text(s, 7.0, 1.3, 6.0, 5.6, [
    'Future work',
    (1, 'learned person detector (YOLO) + re-identification instead of a coloured suit'),
    (1, 'multiple people and multi-target tracking (JPDA / MHT)'),
    (1, 'interacting-multiple-model filter for walk/sprint/turn'),
    (1, 'predictive interception using the building graph'),
    (1, 'thermal security cameras (re-acquisition in the dark)'),
    (1, 'real TurtleBot 4 hardware test'),
], size=17, color=NAVY)

out = os.path.join(REPO, 'docs', 'slides', 'slides.pptx')
prs.save(out)
print('wrote', out, count[0], 'slides')
