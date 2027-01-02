"""Rebuild the training-log report page (sim/runs/night_summary.html).

Run:  .venv/bin/python sim/build_report.py
Needs: gifs under sim/runs/<run>/; the early rounds' CAD stills and fly-in
under build/v5/ are shown when present (nothing builds them any more; the
page builds without them).
Images are inlined (base64); the referee REELS are not -- a 70 MB .mov does
not belong in a data: URI, so build_report cuts small web-playable .mp4 clips
into runs/_clips/ and the page points at them with relative paths. Keep the
page and that folder together (both live under sim/runs/, which is how Tom
opens it over the SMB mount).
"""
import json
import os, sys, base64, io, subprocess, tempfile
import numpy as np
import imageio.v2 as imageio

# ffmpeg on a long reel is slow, but a wedged encoder must not hang the
# morning report (issue #36).
FFMPEG_TIMEOUT = 600
GIT_TIMEOUT = 60

os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.getcwd()))
import paths
CAD_STILLS = os.path.join(paths.BUILD, 'v5', 'renders')
CAD_MOVIES = os.path.join(paths.BUILD, 'v5', 'movies')

def strip_from_gif(path, n=8, factor=4):
    # legacy-era gifs (dash_*, terrain_v4, ...) live only on machines that
    # trained them -- the 2026-08-02 laptop->mira move copied loco_* runs
    # only. A missing strip renders as a 1px placeholder instead of killing
    # the whole report.
    if not os.path.exists(path):
        print(f"build_report: missing {path} (legacy run not on this "
              f"machine), placeholder used")
        return np.full((1, 1, 3), 24, dtype=np.uint8)
    frames = imageio.mimread(path, memtest=False)
    frames = [f[..., :3] for f in frames]
    idx = np.linspace(0, len(frames) - 1, n).astype(int)
    strip = np.concatenate([frames[i] for i in idx], axis=1)
    return strip[::factor, ::factor]

def to_data_uri(arr):
    buf = io.BytesIO()
    imageio.imwrite(buf, arr, format='png')
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()

def strip_from_mov(path, t0, t1, n=8, factor=4):
    # referee movies are long (200+ s) and big; seek n frames with ffmpeg
    # instead of decoding the whole file. [t0, t1] picks the scenario of
    # interest out of the scorecard-order reel.
    import subprocess, tempfile
    if not os.path.exists(path):
        print(f"build_report: missing {path}, placeholder used")
        return np.full((1, 1, 3), 24, dtype=np.uint8)
    frames = []
    for t in np.linspace(t0, t1, n):
        with tempfile.NamedTemporaryFile(suffix='.png') as f:
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error',
                            '-ss', f'{t:.2f}', '-i', path,
                            '-frames:v', '1', f.name], check=True, timeout=FFMPEG_TIMEOUT)
            frames.append(imageio.imread(f.name)[..., :3])
    strip = np.concatenate(frames, axis=1)
    return strip[::factor, ::factor]

# ---------------------------------------------------------------------------
#  referee reels -> embedded clips
#
#  A run's reel is every scenario's seed-0 take back to back in scorecard
#  order (eval_precision.py --render). Two things make watchable embeds out
#  of it: knowing where each scenario starts, and re-encoding the wanted
#  scenarios small enough to sit in a web page.
# ---------------------------------------------------------------------------
CLIP_DIR = 'runs/_clips'          # gitignored with the rest of runs/
CLIP_W = 520                      # clip width in px (source reels are 640)
CLIP_CRF = 30


def run_mov(run):
    return os.path.join('runs', run, f'{run}.mov')


def reel_chapters(run):
    """[{scenario, start, end}] for runs/<run>/<run>.mov, in reel order.

    eval_precision.py writes reel_index.json alongside new reels. Older reels
    predate it, so we recover the chapters from the movie itself: the caption
    bar (top 44 px: scenario + verdict + headline) is identical for every
    frame of a take and changes only at a take boundary, so a downscaled
    top-band diff gives exact cut points. The result is cached in the same
    reel_index.json, so the scan happens once per reel.
    """
    mov = run_mov(run)
    idx_path = os.path.join('runs', run, 'reel_index.json')
    if os.path.exists(idx_path) and os.path.exists(mov) and \
            os.path.getmtime(idx_path) >= os.path.getmtime(mov):
        with open(idx_path) as f:
            return json.load(f)['chapters']
    if not os.path.exists(mov):
        print(f"build_report: missing {mov}, no clips from it")
        return []

    W, H, FPS = 160, 11, 20
    band = subprocess.run(
        ['ffmpeg', '-v', 'error', '-i', mov,
         '-vf', f'crop=in_w:44:0:0,scale={W}:{H}',
         '-f', 'rawvideo', '-pix_fmt', 'gray', '-'],
        capture_output=True, check=True, timeout=FFMPEG_TIMEOUT).stdout
    a = np.frombuffer(band, np.uint8)
    n = a.size // (W * H)
    a = a[:n * W * H].reshape(n, W * H).astype(np.int16)
    cuts = [0] + [int(i) + 1 for i in
                  np.flatnonzero(np.abs(np.diff(a, axis=0)).max(axis=1) > 10)]
    cuts.append(n)

    # name the chapters from the scorecard: same suite, same order
    names = []
    sc_path = os.path.join('runs', run, 'scorecard.json')
    if os.path.exists(sc_path):
        with open(sc_path) as f:
            # n/a scenarios (robot plant) have no take in the reel
            names = [k for k, v in json.load(f).items()
                     if k != 'summary' and 'not_applicable' not in v]
    chapters = []
    for i, (a0, a1) in enumerate(zip(cuts[:-1], cuts[1:])):
        name = names[i] if i < len(names) else f'take{i + 1}'
        chapters.append(dict(scenario=name, frames=a1 - a0,
                             start=round(a0 / FPS, 3), end=round(a1 / FPS, 3)))
    if len(chapters) != len(names):
        # take count and scorecard disagree (partial render, --scenarios
        # subset): the times are still right, the names are not -- say so
        # rather than mislabel a take.
        print(f"build_report: {run} reel has {len(chapters)} takes but "
              f"{len(names)} scored scenarios; chapter names unreliable")
        for i, ch in enumerate(chapters):
            ch['scenario'] = f'take{i + 1}'
    with open(idx_path, 'w') as f:
        json.dump(dict(movie=os.path.basename(mov), fps=FPS,
                       source='caption-scan', chapters=chapters), f, indent=1)
    print(f"build_report: scanned {run} reel -> {len(chapters)} chapters")
    return chapters


def _encode(mov, t0, t1, out):
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error',
                    '-ss', f'{t0:.2f}', '-to', f'{t1:.2f}', '-i', mov,
                    '-vf', f'scale={CLIP_W}:-2', '-an',
                    '-c:v', 'libx264', '-crf', str(CLIP_CRF),
                    '-preset', 'veryfast', '-pix_fmt', 'yuv420p',
                    '-movflags', '+faststart', out], check=True, timeout=FFMPEG_TIMEOUT)


def clip_from_reel(run, scenarios, name):
    """Cut `scenarios` out of run's reel into runs/_clips/<name>.mp4.

    Returns (src, poster, seconds) relative to the page, or (None, None, 0)
    when the reel isn't on this machine. Non-adjacent scenarios are encoded
    separately and concatenated, so a clip can be "the turns and the stand"
    without dragging the six takes in between along.
    """
    mov = run_mov(run)
    chapters = reel_chapters(run)
    if not chapters:
        return None, None, 0.0
    have = {c['scenario'] for c in chapters}
    missing = [s for s in scenarios if s not in have]
    if missing:
        print(f"build_report: {run} reel has no take for {missing}")
    picked = [c for c in chapters if c['scenario'] in set(scenarios)]
    if not picked:
        return None, None, 0.0
    # merge adjacent takes into one seek range
    spans = []
    for c in picked:
        if spans and abs(spans[-1][1] - c['start']) < 1e-6:
            spans[-1][1] = c['end']
        else:
            spans.append([c['start'], c['end']])
    secs = sum(b - a for a, b in spans)

    os.makedirs(CLIP_DIR, exist_ok=True)
    out = os.path.join(CLIP_DIR, f'{name}.mp4')
    poster = os.path.join(CLIP_DIR, f'{name}.jpg')
    fresh = (os.path.exists(out) and os.path.exists(poster)
             and os.path.getmtime(out) >= os.path.getmtime(mov))
    if not fresh:
        if len(spans) == 1:
            _encode(mov, spans[0][0], spans[0][1], out)
        else:
            with tempfile.TemporaryDirectory() as td:
                parts = []
                for i, (a, b) in enumerate(spans):
                    part = os.path.join(td, f'{i}.mp4')
                    _encode(mov, a, b, part)
                    parts.append(part)
                lst = os.path.join(td, 'list.txt')
                with open(lst, 'w') as f:
                    f.write(''.join(f"file '{q}'\n" for q in parts))
                subprocess.run(['ffmpeg', '-y', '-loglevel', 'error',
                                '-f', 'concat', '-safe', '0', '-i', lst,
                                '-c', 'copy', '-movflags', '+faststart',
                                out], check=True, timeout=FFMPEG_TIMEOUT)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', '0.5',
                        '-i', out, '-frames:v', '1', poster], check=True, timeout=FFMPEG_TIMEOUT)
        print(f"clip {name}: {secs:.0f}s, "
              f"{os.path.getsize(out) // 1024} KB")
    return (os.path.relpath(out, 'runs'), os.path.relpath(poster, 'runs'),
            secs)


def video_file(path, blurb, name=None):
    """<figure> for a clip that is NOT cut from a referee reel -- a probe
    render (runs/_clips/*.mp4), a twin recording (runs/<run>/twin_*.mp4) or
    a bench camera file. Re-encoded once into runs/_clips/<name>.mp4 at the
    reel-clip size so the page stays light; '' when the file isn't here
    (the page must never break on a missing movie -- they are gitignored)."""
    if not os.path.exists(path):
        print(f"build_report: missing {path}, no clip from it")
        return ''
    name = name or os.path.splitext(os.path.basename(path))[0]
    os.makedirs(CLIP_DIR, exist_ok=True)
    out = os.path.join(CLIP_DIR, f'{name}.mp4')
    poster = os.path.join(CLIP_DIR, f'{name}.jpg')
    fresh = (os.path.exists(out) and os.path.exists(poster)
             and os.path.getmtime(out) >= os.path.getmtime(path)
             and os.path.abspath(out) != os.path.abspath(path))
    if os.path.abspath(out) == os.path.abspath(path):
        # already lives in the clip dir at page size: just make the poster
        if not os.path.exists(poster) or \
                os.path.getmtime(poster) < os.path.getmtime(path):
            subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss',
                            '0.5', '-i', path, '-frames:v', '1', poster],
                           check=True, timeout=FFMPEG_TIMEOUT)
    elif not fresh:
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', path,
                        '-vf', f'scale={CLIP_W * 2}:-2', '-an',
                        '-c:v', 'libx264', '-crf', str(CLIP_CRF),
                        '-preset', 'veryfast', '-pix_fmt', 'yuv420p',
                        '-movflags', '+faststart', out], check=True, timeout=FFMPEG_TIMEOUT)
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-ss', '0.5',
                        '-i', out, '-frames:v', '1', poster], check=True, timeout=FFMPEG_TIMEOUT)
        print(f"clip {name}: {os.path.getsize(out) // 1024} KB")
    probe = subprocess.run(['ffprobe', '-v', 'error', '-show_entries',
                            'format=duration', '-of', 'csv=p=0', out],
                           capture_output=True, text=True, timeout=FFMPEG_TIMEOUT).stdout.strip()
    secs = float(probe) if probe else 0.0
    return f"""<figure>
      <video class="film" controls preload="none" playsinline muted loop
             poster="{os.path.relpath(poster, 'runs')}"
             src="{os.path.relpath(out, 'runs')}"></video>
      <figcaption>{blurb} · {secs:.0f}s</figcaption>
    </figure>"""


def scored(run, scenarios):
    """'line_1m 6/8 · turn_180 5/8' -- pass counts straight from the card, so
    a clip's caption can never flatter the take it shows."""
    sc_path = os.path.join('runs', run, 'scorecard.json')
    if not os.path.exists(sc_path):
        return ''
    with open(sc_path) as f:
        sc = json.load(f)
    bits = [f"{s} {sc[s]['successes']}/{sc[s]['n']}"
            for s in scenarios if s in sc and 'successes' in sc[s]]
    return ' · '.join(bits)


def file_figure(name, title, blurb):
    """<figure> for a clip already in runs/_clips/<name>.mp4 (+ .jpg poster),
    e.g. a multi-policy chain rendered outside the referee; '' when absent."""
    src = os.path.join(CLIP_DIR, f'{name}.mp4')
    if not os.path.exists(src):
        return ''
    rel = os.path.relpath(src, 'runs')
    poster = rel[:-4] + '.jpg'
    return f"""<figure>
      <video class="film" controls preload="none" playsinline muted loop
             poster="{poster}" src="{rel}"></video>
      <figcaption><b>{title}</b> · {blurb}</figcaption>
    </figure>"""


def video_figure(run, scenarios, name, blurb):
    """<figure> with a playable clip, or '' when the reel isn't here."""
    src, poster, secs = clip_from_reel(run, scenarios, name)
    if not src:
        return ''
    return f"""<figure>
      <video class="film" controls preload="none" playsinline muted loop
             poster="{poster}" src="{src}"></video>
      <figcaption><b>{run}</b> · {blurb}<br>{scored(run, scenarios)}
        · seed 1/8 takes, verdict burned in · {secs:.0f}s</figcaption>
    </figure>"""


hero    = to_data_uri(strip_from_gif('runs/dash_11v1_hard/dash.gif'))
dash7   = to_data_uri(strip_from_gif('runs/dash_7v4_hard/dash.gif'))
stride  = to_data_uri(strip_from_gif('runs/terrain_v4/walk.gif'))
shuffle = to_data_uri(strip_from_gif('runs/shaped_v6/walk.gif', n=6, factor=6))
lunge   = to_data_uri(strip_from_gif('runs/ppo_baseline/walk.gif', n=6, factor=6))
flyin   = to_data_uri(strip_from_gif(
    os.path.join(CAD_MOVIES, 'assembly_flyin.gif'), n=7, factor=3))
# CPU-referee takes of the MJX-trained policy (mp4; mimread handles them)
mjxwalk  = to_data_uri(strip_from_gif('runs/mjx_cmd_v1/ref_walk.mp4', factor=5))
mjxturn  = to_data_uri(strip_from_gif('runs/mjx_cmd_v1/ref_turn.mp4', factor=5))
mjxstand = to_data_uri(strip_from_gif('runs/mjx_cmd_v1/ref_stand.mp4', factor=5))
mjxpivot = to_data_uri(strip_from_gif('runs/mjx_cmd_v1/ref_pivot_l.mp4', factor=5))
getup    = to_data_uri(strip_from_gif('runs/mjx_getup_v1/ref_getup.mp4', n=6, factor=6))
getup2   = to_data_uri(strip_from_gif('runs/mjx_getup_v2/ref_getup.mp4', n=6, factor=6))

cad_png = os.path.join(CAD_STILLS, 'assembly_mujoco.png')
if os.path.exists(cad_png):
    cad = imageio.imread(cad_png)[..., :3]
    cad_uri = to_data_uri(cad[30:680, 230:670])   # tight crop around the robot
    cad_img = (f'<img src="{cad_uri}" alt="CAD assembly render with the GoPro '
               f'MAX mounted on top of the torso">')
else:
    print(f"build_report: missing {cad_png}, the CAD render is left out")
    cad_uri = ''
    cad_img = '<p class="muted">CAD render not on this machine.</p>'

# marathon-era reels (v5body plant, pelvis v6). The reel is scenario takes in
# scorecard order; the early minute is the walking block (line/backward/
# sidestep), which is the part worth a strip.
v18b_walk = to_data_uri(strip_from_mov('runs/loco_v18b_mix/loco_v18b_mix.mov',
                                       2, 55, factor=5))
v18b_all  = to_data_uri(strip_from_mov('runs/loco_v18b_mix/loco_v18b_mix.mov',
                                       60, 205, n=8, factor=5))
getup12   = to_data_uri(strip_from_mov('runs/getup_v12/getup_v12.mov',
                                       1, 19, n=6, factor=6))
ghost_ab  = to_data_uri(imageio.imread(
    'runs/loco_v18d_still/stand_ghost_ab.png')[..., :3][::2, ::2])
v20_walk = to_data_uri(strip_from_mov('runs/loco_v20mirror/loco_v20mirror.mov',
                                      2, 55, factor=5))
v21_walk = to_data_uri(strip_from_mov('runs/loco_v21sched/loco_v21sched.mov',
                                      2, 55, factor=5))
v20_all  = to_data_uri(strip_from_mov('runs/loco_v20mirror/loco_v20mirror.mov',
                                      60, 205, n=8, factor=5))

# The reels worth watching right now: the policy the robot is actually
# running, the best policy in sim, and the night's negative result. Each
# night's update swaps the run names here; everything else follows from the
# scorecard (see the WATCH section in the page below).
WATCH = [
    ('loco_v26lag_s128',
     ['line_1m', 'backward_1m', 'sidestep_L', 'sidestep_R'],
     'v26lag_walk',
     'deployed student (128,128) · the walking block'),
    ('loco_v26lag_s128', ['turn_180', 'goal_home', 'stand_off'],
     'v26lag_turn_stand',
     'the same student turning, homing, and holding a torque-off stand'),
    ('loco_v25full_c',
     ['line_1m', 'backward_1m', 'sidestep_L', 'sidestep_R'],
     'v25full_c_walk',
     'best card on record (96/144), from-scratch line · the walking block'),
    ('loco_v25full_c', ['turn_180', 'goal_home'],
     'v25full_c_turn',
     'turn-180 at 6 deg heading error, then goal-home'),
    ('loco_v26servo', ['line_1m', 'push_gauntlet'],
     'v26servo_fail',
     'the act-lag negative (10/144) failing under its own trained conditions'),
]
# 2026-09-13 card: the squat, shown not told (Tom: embed videos of what
# was done each night). Probe renders come from render_crouch.py (walker
# plant, act-lag 2 Hz, seeds 0+1 side by side, torso dz burned in); the
# twin clip is the deploy-facing view of the distilled student.
fig_0913 = "\n    ".join(f for f in [
    video_file('runs/_clips/v41rsi_b_crouch07_lag2.mp4',
               '<b>v41rsi_b</b> teacher · crouch 1.0 → 0.7 → 1.0 on the walker '
               'plant under the measured 2 Hz servo, seeds 0 and 1 · the first '
               'real squat: knees −71/−72°, hip drop 3.8 cm, soles flat'),
    video_file('runs/_clips/v40sit_crouch07_lag2.mp4',
               '<b>v40sit</b> (the night before, same command, same plant) · '
               'knees −5°, torso barely moves — what "the policy never explores '
               'the descent" looked like'),
    video_file('runs/_clips/v41rsi_crouch07_lag2.mp4',
               '<b>v41rsi</b> (first RSI run) · a third of the way down, '
               'lopsided, forward lean'),
    video_figure('loco_v41rsi_b', ['squat_reps'], 'v41rsi_b_squat_reps',
                 'the referee\'s squat_reps take (1.5 s holds, no lag): it '
                 'reaches depth and falls — the cadence it never trained'),
    video_file('runs/loco_v41rsi_s128r24/twin_crouch1.mp4',
               '<b>v41rsi student</b> on the SIL twin (the robot\'s own '
               'firmware loop, lag 2 Hz + 85 ms dead time) driven by the same '
               'crouch1 script as the 09·11 bench session · knee −20.6°, yaw '
               'pinch +13.3°', name='v41rsi_s128r24_twin_crouch1'),
] if f)
fig_0913hw = "\n    ".join(f for f in [
    video_file('../hw_sessions/2026-09-13/openloop_deep2_cam0.mp4',
               '<b>open-loop reference squat</b>, robot, both cameras · firmware '
               'minimum-jerk poses over the tether: level-foot 40°, then knee −90°, '
               'then knee −95° with the ankle pinned at −40° · every joint within '
               '0.5° of command · Tom: "that\'s our target"',
               name='hw0913_openloop_deep2_cam0'),
    video_file('../hw_sessions/2026-09-13/v41_crouch2_2cam.mp4',
               '<b>v41rsi_b student on the robot</b>, crouch1 take 2 of 3 · knees '
               '−56/−57°, hips −34/−49°, toe-in 7°/side, back to home · the first '
               'policy squat on hardware', name='hw0913_v41_crouch2_2cam'),
    video_file('../hw_sessions/2026-09-13/v37_crouch1_2cam.mp4',
               '<b>v37knee_b</b> (Thursday\'s image), same crouch1, joint beacons on: '
               'yaw pinch 38.6°, knee −10° · the toe-in is the policy, not the '
               'calibration', name='hw0913_v37_crouch1_2cam'),
    video_file('sim/runs/loco_v41rsi_b_s128r24/twin_crouch1.mp4'.replace('sim/', ''),
               '<b>v41rsi_b student on the SIL twin</b> · knees −63/−66°, pinch 2.4° · '
               'what the firmware loop predicted before the flash',
               name='hw0913_v41_twin_crouch1'),
] if f)
# 2026-10-07 card: the first night on the robot plant (v6ar, 17 servos, arms
# folded), kinematic start. Seed-1 referee takes; k1 shown for the
# comparison, not just k2's passes.
fig_1007 = "\n    ".join(f for f in [
    video_figure('robot_walk_k2', ['line_1m', 'push_gauntlet'],
                 'robot_walk_k2_line_push',
                 'from k1 at the normal imitation weight · the straight line '
                 'and the push course, both passes'),
    video_figure('robot_walk_k2', ['turn_180', 'stand_10s'],
                 'robot_walk_k2_turn_stand',
                 'the turn it cannot do yet (80° short) and the 10 s stand '
                 'it can (6 cm drift)'),
    video_figure('robot_walk_k1', ['line_1m', 'line_rough'],
                 'robot_walk_k1_line_rough',
                 'the kinematic prior alone (w-mimic 4.0) · falls within 1.6 s '
                 'on the flat line, passes the rough one'),
] if f)
# 2026-10-07 afternoon card: the from-scratch control and the lift reference,
# both trained on the Mac (mac_train.py) with the same flags; seed-1 takes.
fig_1007b = "\n    ".join(f for f in [
    video_figure('robot_walk_l0_mac', ['line_1m', 'pursuit'],
                 'robot_walk_l0_mac_line_pursuit',
                 'with the 5 cm swing-lift reference · the straight line '
                 'and pursuit'),
    video_figure('robot_walk_c0_mac', ['line_1m', 'pursuit'],
                 'robot_walk_c0_mac_line_pursuit',
                 'the control: the same flags, no lift reference'),
] if f)
# 2027-01-01 card: night 72 -- R20 closes the longer reach; the walk depends on well-set joint zeros; three arms on R7's recipe.
fig_0101 = "\n    ".join(f for f in [
    video_figure('robot_v9_walk_r20_labc_s128r24d1', ['lab_wander'],
                 'robot_v9_walk_r20_labc_s128r24d1_wander_0101',
                 'the longer-reach controller with more lean correction, wandering among furniture'),
    video_figure('robot_v9_walk_r19_labc_s2_s128r24', ['lab_wander'],
                 'robot_v9_walk_r19_labc_s2_s128r24_wander_0101',
                 'the same room on the current controller, for comparison'),
    video_figure('robot_v9_walk_r20_labc_s128r24d1', ['lab_cables'],
                 'robot_v9_walk_r20_labc_s128r24d1_cables_0101',
                 'the longer-reach policy crossing cables'),
] if f)
# 2026-12-31 card: night 71 -- six seeds: a get-up policy beats its plan on the kneeling motion; a student is chosen for the robot's firmware; the walk trains on a controller with a longer reach.
fig_1231 = "\n    ".join(f for f in [
    video_figure('robot_getup_x10k_kneel_z_s1_s128r24an3', ['recover_prone_fwd'],
                 'robot_getup_x10k_kneel_z_s1_s128r24an3_prone_1231',
                 'the chosen get-up policy, from the front (no pushes in this clip)'),
    video_figure('robot_getup_x10k_kneel_z_s1_s128r24an3', ['recover_supine_fwd'],
                 'robot_getup_x10k_kneel_z_s1_s128r24an3_supine_1231',
                 'the same policy from the back: it rolls onto its front first'),
    video_figure('robot_getup_x5k_ctl_s5_s128r24an3', ['recover_prone_fwd'],
                 'robot_getup_x5k_ctl_s5_s128r24an3_prone_1231',
                 'the old motion for comparison, its best of six seeds: hips lifted with straight legs'),
] if f)
# 2026-12-30 card: night 70 -- torso v9 again; the get-up's overload is in the reference, a kneeling one avoids it; tonight three get-up arms.
fig_1230 = "\n    ".join(f for f in [
    file_figure('getup_ref_kneel_prone_1230', 'New get-up from the front',
                'the planned motion alone, no policy: the hips fold over bent knees first (simulation, 1 of 8 takes, 8/8 stand)'),
    file_figure('getup_ref_kneel_supine_1230', 'New get-up from the back',
                'the same after a roll onto the front (simulation, 1 of 8 takes, 8/8 stand)'),
    video_figure('robot_getup_x9k_kneel_r05_s128r24an3', ['recover_prone_fwd'],
                 'robot_getup_x9k_kneel_r05_s128r24an3_prone_1230',
                 'the best of the new policies on the kneeling motion: 25 of 32 under 30 N pushes'),
    video_figure('robot_getup_x5k_sag_s128r24an3', ['recover_prone_fwd'],
                 'robot_getup_x5k_sag_s128r24an3_prone_1230',
                 'the old motion with last night\'s best get-up policy: straight legs, hips near their limit'),
    video_figure('robot_v9_walk_r17_labc_s5_s128r24', ['line_1m'],
                 'robot_v9_walk_r17_labc_s5_s128r24_line_1m',
                 'walking recipe R17, seed 89'),
] if f)
# 2026-12-29 card: night 69 -- a low-step penalty that starts above 3 cm does not lift the lower foot; the step-height line is parked, tonight fresh candidate seeds.
fig_1229 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec136_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c35_s1_s128r24', ['line_1m'],
                 'robot_legs_prec136_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c35_s1_s128r24_line_1m',
                 'penalty from 3.5 cm (seed 161): every step reaches 3 cm in the trained speed range, about half of it from the body moving; this clip asks for more speed than that'),
    video_figure('robot_legs_prec136_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c35_s3_s128r24', ['line_1m'],
                 'robot_legs_prec136_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c35_s3_s128r24_line_1m',
                 'penalty from 3.5 cm (seed 163): the same recipe, 25 % of the steps reach 3 cm'),
    video_figure('robot_legs_prec135_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c40_s1_s128r24', ['line_1m'],
                 'robot_legs_prec135_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10c40_s1_s128r24_line_1m',
                 'penalty from 4 cm (seed 161): the right foot always reaches 3 cm, the left never'),
] if f)
# 2026-12-28 card: night 68 -- the slower clock does not lift the lower foot and loses the left sidestep; tonight the low-step penalty starts above 3 cm.
fig_1228 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec134_walk_sagdr_vol_i86s2_lg145_l4_f045_ls10_s3_s128r24d1', ['line_1m'],
                 'robot_legs_prec134_walk_sagdr_vol_i86s2_lg145_l4_f045_ls10_s3_s128r24d1_line_1m',
                 'slower rhythm (seed 156): 72 % of its steps reach 3 cm in the trained speed range, the best student of that arm; this clip asks for more speed than that'),
    video_figure('robot_legs_prec134_walk_sagdr_vol_i86s2_lg145_l4_f045_ls10_s1_s128r24', ['line_1m'],
                 'robot_legs_prec134_walk_sagdr_vol_i86s2_lg145_l4_f045_ls10_s1_s128r24_line_1m',
                 'slower rhythm (seed 154): the left foot always reaches 3 cm, the right almost never'),
    video_figure('robot_legs_prec133_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10_s5_s128r24', ['line_1m'],
                 'robot_legs_prec133_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10_s5_s128r24_line_1m',
                 'the rhythm before (seed 155): 98 % of its steps reach 3 cm, with a joint above 180 deg/s 42 % of the time'),
] if f)
# 2026-12-27 card: night 67 -- the 3 cm step: 4 cm reference + low-step penalty meets the rule on one teacher; tonight a slower clock.
fig_1227 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec133_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10_s128r24', ['line_1m'],
                 'robot_legs_prec133_walk_sagdr_vol_i86s2_lg145_l4_f055_ls10_s128r24_line_1m',
                 '4 cm target + a penalty on low steps (seed 150): 98 % of its steps reach 3 cm in the trained speed range; this clip asks for more speed than that'),
    video_figure('robot_legs_prec131_walk_sagdr_vol_i86s2_lg145_l4_f055_s2_s128r24d2', ['line_1m'],
                 'robot_legs_prec131_walk_sagdr_vol_i86s2_lg145_l4_f055_s2_s128r24d2_line_1m',
                 '4 cm target alone (seed 152): 71 % of its steps reach 3 cm, the best of that arm; at the higher speed this clip asks for it falls after 2 s'),
    video_figure('robot_legs_prec128_walk_sagdr_vol_i86s2_lg145_l3_f055_s1_s128r24', ['line_1m'],
                 'robot_legs_prec128_walk_sagdr_vol_i86s2_lg145_l3_f055_s1_s128r24_line_1m',
                 'the starting point, a 3 cm target (seed 137): no step reaches 3 cm'),
] if f)
# 2026-12-26 card: night 66 -- longer command holds closed; in-band step height; tonight a 4 cm reference on the slow clock.
fig_1226 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec130_walk_sagdr_vol_i86s2_lg145_hold9_s6_s128r24', ['line_1m'],
                 'robot_legs_prec130_walk_sagdr_vol_i86s2_lg145_hold9_s6_s128r24_line_1m',
                 'trained with commands held up to 9 s (seed 147): it spins less than most, but the arm as a whole does not'),
    video_figure('robot_legs_prec128_walk_sagdr_vol_i86s2_lg145_l3_f055_s1_s128r24', ['line_1m'],
                 'robot_legs_prec128_walk_sagdr_vol_i86s2_lg145_l3_f055_s1_s128r24_line_1m',
                 'slow rhythm + 3 cm target (night of 12-22): steps of about 2.7 cm in the trained speed range; this clip asks for more speed than that'),
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c136_s128r24', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c136_s128r24_line_1m',
                 'the usual recipe (seed 136), for comparison: steps of about 1.5 cm'),
] if f)
# 2026-12-25 card: night 65 -- slip read at the sole closed; 12 s walks reverse the candidate choice; tonight longer command holds.
fig_1225 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s3_s128r24', ['line_1m'],
                 'robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s3_s128r24_line_1m',
                 'the new lead candidate (IZ seed 106, student d0): no spin in 64 long walks on either plant'),
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c136_s128r24d2', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c136_s128r24d2_line_1m',
                 'yesterday\'s lead (seed 136, d2): fine on short walks, turns away on long ones on the harder plant'),
    video_figure('robot_legs_prec129_walk_sagdr_vol_i86s2_lg145_ss_s1_s128r24', ['line_1m'],
                 'robot_legs_prec129_walk_sagdr_vol_i86s2_lg145_ss_s1_s128r24_line_1m',
                 'slip read at the sole, seed 130: walks like the usual recipe; the feet drag as much'),
] if f)
# 2026-12-24 card: night 64 -- L3 / SL closed; new lead candidate on the one-yield plant; tonight the slip-at-sole arm.
fig_1224 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c136_s128r24d2', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c136_s128r24d2_line_1m',
                 'usual recipe, seed 136, student d2: the new lead candidate (1 guard trip in 64 walks on the one-yield harder plant, no falls at loop gain x1.5)'),
    video_figure('robot_legs_prec127_walk_sagdr_vol_i86s2_lg145_l3_s1_s128r24', ['line_1m'],
                 'robot_legs_prec127_walk_sagdr_vol_i86s2_lg145_l3_s1_s128r24_line_1m',
                 '3 cm target step (L3), seed 137: lifts more on the training plant, but spins in 15 of 16 walks on the harder plant (this clip is the standard referee plant)'),
    video_figure('robot_legs_prec126_walk_sagdr_vol_i86s2_lg145_f055_s1_s128r24', ['line_1m'],
                 'robot_legs_prec126_walk_sagdr_vol_i86s2_lg145_f055_s1_s128r24_line_1m',
                 'slow clock (SL), seed 137: no spin at this seed, but the usual recipe at the same seed barely spins either; walks too short'),
] if f)
# 2026-12-23 card: night 63 -- the slower clock and the 3 cm reference do not lift the feet; the spin line is parked.
fig_1223 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec128_walk_sagdr_vol_i86s2_lg145_l3_f055_s128r24', ['line_1m'],
                 'robot_legs_prec128_walk_sagdr_vol_i86s2_lg145_l3_f055_s128r24_line_1m',
                 'slow clock + 3 cm target step (SL3), seed 136: on the harder plant it spins in 16 of 16 walks (this clip is the standard referee plant)'),
    video_figure('robot_legs_prec127_walk_sagdr_vol_i86s2_lg145_l3_s128r24', ['line_1m'],
                 'robot_legs_prec127_walk_sagdr_vol_i86s2_lg145_l3_s128r24_line_1m',
                 '3 cm target step alone (L3), seed 136: passes the student rule, spins in 16 of 16 walks on the harder plant'),
    video_figure('robot_legs_prec126_walk_sagdr_vol_i86s2_lg145_f055_s128r24', ['line_1m'],
                 'robot_legs_prec126_walk_sagdr_vol_i86s2_lg145_f055_s128r24_line_1m',
                 'slow clock alone (SL), seed 136: as the usual recipe (7 of 16 on the harder plant, 0 of 16 with one roll give)'),
] if f)
# 2026-12-22 card: night 62 -- DC (distil on plant C) not held; the yaw spin is the right foot dragging in its swing; tonight 2x2 slow clock x 3 cm reference.
fig_1222 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c134_s128r24', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c134_s128r24_line_1m',
                 'seed 134, a student that spins in every five-step walk on the harder plant (this clip is the standard referee plant)'),
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c133_s128r24d2', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c133_s128r24d2_line_1m',
                 'seed 133, student d2: no spin trip in 16 walks on the harder plant'),
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s5_s128r24pcd2', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s5_s128r24pcd2_line_1m',
                 'practised on the harder plant during distillation (DC), filmed on that plant: the clip ends early in a fall (4 falls in 8 tries)'),
] if f)
# 2026-12-21 card: night 61 -- PC (train on plant C) stands still, YK (yaw kicks) does not hold, V3 (3 cm lift) does not lift; teachers spin as their students do.
fig_1221 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec124_walk_ppsi_vol_i86s2_lg145_s128r24', ['line_1m'],
                 'robot_legs_prec124_walk_ppsi_vol_i86s2_lg145_s128r24_line_1m',
                 'trained on the plant that spins (PC, seed 129): asked to walk 1 m, it stands'),
    video_figure('robot_legs_prec125_walk_sagdr_vol_i86s2_lg145_yk_s2_s128r24', ['line_1m'],
                 'robot_legs_prec125_walk_sagdr_vol_i86s2_lg145_yk_s2_s128r24_line_1m',
                 'trained with yaw kicks (YK, seed 131): walks, and still spins on the harder plant'),
    video_figure('robot_v9_walk_c1_labc_s128r24', ['line_1m'],
                 'robot_v9_walk_c1_labc_s128r24_line_1m',
                 'torso v9 with a 3 cm reference step: the feet still lift about 1.4 cm'),
] if f)
# 2026-12-20 card: night 60 -- the turn reference and the v9 b1 replicate both fail; five-step walks spin on plant C; new candidate IZ 106 d2.
fig_1220 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s3_s128r24d2', ['circle_return'],
                 'robot_legs_prec119_walk_sagdr_vol_i86_vref_lg145_mir_i86s3_s3_s128r24d2_circle_return',
                 'the new candidate (seed 106, student d2), asked to walk a circle'),
    video_figure('robot_legs_prec123_walk_sagdr_vol_i86s2_lg145_turn_s4_s128r24d1', ['circle_return'],
                 'robot_legs_prec123_walk_sagdr_vol_i86s2_lg145_turn_s4_s128r24d1_circle_return',
                 'the closed turning reference, seed 127, student d1, same task'),
    video_figure('robot_v9_walk_b1r2_labc_s128r24', ['lab_wander'],
                 'robot_v9_walk_b1r2_labc_s128r24_lab_wander',
                 'the torso v9 body wandering in the simulated lab'),
] if f)
# 2026-12-19 card: night 59 -- the turn test is unfinished (one full pair); v9 b1 walks; trips on stride1 0.24 were not reported.
fig_1219 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec123_walk_sagdr_vol_i86s2_lg145_turn_s128r24d2', ['circle_return'],
                 'robot_legs_prec123_walk_sagdr_vol_i86s2_lg145_turn_s128r24d2_circle_return',
                 'turning reference, seed 123, student d2, asked to walk a circle (the referee scores the circle 0 of 8)'),
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c123_s128r24d2', ['circle_return'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c123_s128r24d2_circle_return',
                 'the recipe at the same seed, same task (0 of 8)'),
    video_figure('robot_v9_walk_b1_labc_s128r24', ['lab_route'],
                 'robot_v9_walk_b1_labc_s128r24_lab_route',
                 'the torso v9 body walking the 5.3 m lab route (7 of 8 takes pass)'),
] if f)
# 2026-12-18 card: night 58 -- the calibrated volume reference (--mimic-volume-cal) does not raise the sideways speed; the lever closes.
# The recipe loses the compass on walking + turning. Tonight: --mimic-turn-ref on the recipe, against IL.
fig_1218 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c118_s128r24', ['circle_return'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c118_s128r24_circle_return',
                 'the recipe, seed 118, stock student, walking a circle (the weak spot: on the compass test it turns left at 0.32 of the commanded rate while walking forward)'),
    video_figure('robot_legs_prec122_walk_sagdr_vol_i86s2_lg145_vcal_s1_s128r24', ['sidestep_L'],
                 'robot_legs_prec122_walk_sagdr_vol_i86s2_lg145_vcal_s1_s128r24_sidestep_L',
                 'calibrated stride, seed 117, stock student, stepping left: 0.82 of the commanded sideways speed on the compass test, against 0.75 for the typical student'),
] if f)
# 2026-12-17 card: night 57 -- the mirror loss at 10 / 3 does not remove the forward yaw (neither arm holds); the bias line closes.
# Tonight: the volume line's waiting lever, --mimic-volume-cal (#348), against IL.
fig_1217 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c111_s128r24', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_c111_s128r24_line_1m',
                 'the recipe (mirror weight 1), seed 111, stock student: passes every test, nearly straight (-0.06 rad/s)'),
    video_figure('robot_legs_prec120_walk_sagdr_vol_i86s2_lg145_mir10_s2_s128r24', ['line_1m'],
                 'robot_legs_prec120_walk_sagdr_vol_i86s2_lg145_mir10_s2_s128r24_line_1m',
                 'mirror weight 10, seed 113, stock student: passes, but drifts right (-0.20 rad/s) and turns left at 0.09 of the command'),
] if f)
# 2026-12-16 card: night 56 -- IL's lead replicates (7/9 students vs the control's 2/9; 13/18 vs 5/18 over two nights): LG warm-started
# from prec86 seed 2 becomes the recipe. #413: the env is mirror-exact. Tonight, the bias line's last night: mirror loss 10 / 3 vs 1.
fig_1216 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s4_s128r24', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s4_s128r24_line_1m',
                 'the new recipe (started from prec86 seed 2), seed 107, stock student: passes every test; still drifts right (-0.19 rad/s)'),
    video_figure('robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s25_s128r24', ['line_1m'],
                 'robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s25_s128r24_line_1m',
                 'the old recipe, same seed: drifts right (-0.21 rad/s) and misses the left turns'),
] if f)
# 2026-12-15 card: night 55 -- the forward yaw bias is not inherited: LG from the left-yawing prec86 seed 2 still yaws right
# (-0.11), LG from seed 3 -0.17, LG -0.18. The recipe trains it; the env mirror test (#413) comes before another bias night.
# Tonight: the same three arms replicated at new seeds (IL passed 6/9 students, IZ 4/9, C 3/9).
fig_1215 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s128r24', ['line_1m'],
                 'robot_legs_prec118_walk_sagdr_vol_i86_vref_lg145_mir_i86s2_s128r24_line_1m',
                 'started from the left-drifting checkpoint, seed 103, stock student: it drifts RIGHT after training (-0.14 rad/s)'),
    video_figure('robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s21_s128r24', ['line_1m'],
                 'robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s21_s128r24_line_1m',
                 'the control (usual start), same seed: it drifts right too (-0.23 rad/s)'),
] if f)
# 2026-12-14 card: night 54 -- a symmetric sag DR leaves the forward yaw bias (SH -0.17, HL -0.16, C -0.15); HL does not replicate.
# The bias follows the init: prec16 (root) +0.00, prec86 seeds -0.21 / +0.11 / +0.16 / -0.06, every teacher since inits from seed 0.
# Tonight: LG warm-started from the left-biased prec86 seed 2 and the least-biased seed 3, vs LG.
fig_1214 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec117_walk_sagsym_vol_i86_vref_lg145_mir_h05_s128r24', ['line_1m'],
                 'robot_legs_prec117_walk_sagsym_vol_i86_vref_lg145_mir_h05_s128r24_line_1m',
                 'symmetric foot-off sag, seed 98, stock student: still yaws right at 0.27 rad/s walking straight'),
    video_figure('robot_legs_prec86_walk_sagdr_s2_s128r24', ['line_1m'],
                 'robot_legs_prec86_walk_sagdr_s2_s128r24_line_1m',
                 'prec86 seed 2 (11-17), the same recipe as the init every teacher uses, another seed: it drifts LEFT (+0.16 rad/s)'),
] if f)
# 2026-12-13 card: night 53 -- selection on LG finds no teacher that turns (0 of 9 >= 0.65), but the measure was biased: the compass
# turn probes turn LEFT only and every teacher yaws RIGHT walking straight forward; the right turns reach 0.51-1.12. Tonight: is the
# asymmetric sag DR the cause (on HL), HL replicated, LG control.
fig_1213 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s9_s128r24', ['line_1m'],
                 'robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s9_s128r24_line_1m',
                 'wide gain, seed 90, stock student: passes every check, but yaws right at 0.23 rad/s walking straight'),
    video_figure('robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s8_s128r24d1', ['line_1m'],
                 'robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s8_s128r24d1_line_1m',
                 'wide gain, seed 89, student d1: the smallest yaw bias of the night (0.05 rad/s), turns left and right alike'),
] if f)
# 2026-12-12 card: night 52 -- the narrow yaw-rate kernel (--track-w-sigma 0.25) does not raise the turn either (fwd+turn ratio K 0.49,
# KL 0.30, C 0.49); on LG it costs the turn (8/9 compass misses); the compass reward line parks; tonight selection: nine more LG seeds.
fig_1212 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec115_walk_sagdr_vol_i86_vref_lg13_mir_tw25_s1_s128r24', ['turn_180'],
                 'robot_legs_prec115_walk_sagdr_vol_i86_vref_lg13_mir_tw25_s1_s128r24_turn_180',
                 'narrow yaw-rate reward, seed 87, stock student: the one teacher of nine that turns (0.85 of the command while walking)'),
    video_figure('robot_legs_prec116_walk_sagdr_vol_i86_vref_lg145_mir_tw25_s128r24d1', ['turn_180'],
                 'robot_legs_prec116_walk_sagdr_vol_i86_vref_lg145_mir_tw25_s128r24d1_turn_180',
                 'wide gain + narrow yaw-rate reward, seed 86, student d1: turns 0.08 of the command while walking, misses the compass'),
] if f)
# 2026-12-11 card: night 51 -- the heading kernel (--w-heading 0.5) does not fix the compass (fwd+turn ratio H 0.35, HL 0.49, C 0.57);
# the turn is a teacher property (0.1-1.0 within an arm); HL seed 84 passes on all three students (mean G 1.5 5.3), its d1 is the
# candidate; tonight --track-w-sigma 0.25 (a narrower yaw-rate kernel) on X2 and LG vs X2.
fig_1211 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec114_walk_sagdr_vol_i86_vref_lg145_mir_h05_s1_s128r24d1', ['turn_180'],
                 'robot_legs_prec114_walk_sagdr_vol_i86_vref_lg145_mir_h05_s1_s128r24d1_turn_180',
                 'loop gain 1.0-1.45 + heading reward, seed 84, student d1: the new candidate (3 falls of 56 at 1.5x, turns 0.71 of the command while walking)'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s69_s128r24', ['turn_180'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s69_s128r24_turn_180',
                 'the control (X2), seed 83, stock student: turns 0.38 of the command while walking, misses the compass'),
] if f)
# 2026-12-10 card: night 50 -- LG (loop gain 1.0-1.45) not adopted: 8/18 students over six seeds (bar 13), control 4/18; LG seed 82 passes on all
# three students (mean G 1.5 8.0) and its d2 student is the candidate; the compass misses are under-turning; tonight --w-heading 0.5.
fig_1210 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s7_s128r24d2', ['line_1m'],
                 'robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s7_s128r24d2_line_1m',
                 'loop gain 1.0-1.45, seed 82, student d2: the new candidate (3 falls of 56 at 1.5x loop gain)'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s66_s128r24', ['line_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s66_s128r24_line_1m',
                 'the control (X2), seed 80, stock student: 48 falls of 56 at 1.5x, misses the compass and the step back at 1.25x'),
] if f)
# 2026-12-09 card: night 49 -- the teacher-recipe test: LG (loop gain 1.0-1.45) 6/9 students, W (warm start) 5/9, C (X2) 2/9; LG mean G 1.5
# 9.0 vs C 34.4; LG seed 75 passes on all three students (mean 10.7) and its d1 student is the candidate; tonight LG vs C at three new seeds.
fig_1209 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s128r24d1', ['line_1m'],
                 'robot_legs_prec112_walk_sagdr_vol_i86_vref_lg145_mir_s128r24d1_line_1m',
                 'loop gain 1.0-1.45, seed 75, student d1: the new candidate (9 falls of 56 at 1.5x loop gain, no miss on any check)'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s62_s128r24', ['line_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s62_s128r24_line_1m',
                 'the control (X2, loop gain 1.0-1.3), seed 76, stock student: 36 falls of 56 at 1.5x, misses on the compass'),
] if f)
# 2026-12-08 card: night 48 -- 14 replicate teachers x three students: 21/39 pass; four teachers pass on all three; the fallback teacher
# fb1206s2 (seed 102, mean G 1.5 22.7) displaces X2 41; X2 seed 67 lost the step right; tonight warm start (W) and loop gain 1.45 (LG) vs X2.
fig_1208 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s52_fb1206s2_s128r24', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s52_fb1206s2_s128r24_backward_1m',
                 'fallback teacher seed 102, stock student: the new candidate (its three students all pass, mean 22.7 falls of 56 at 1.5x)'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s53_s128r24', ['sidestep_R'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s53_s128r24_sidestep_R',
                 'X2 seed 67, stock student: a broken teacher, it has lost the step to the right again'),
] if f)
# 2026-12-07 card: nights 45-47 -- eleven new X2 seeds x three students: 17/33 pass; only X2 60 (_s46) passes on all three (mean G 1.5 28.0),
# not below X2 41's 25.6, so the candidate stays X2 41; X2 65 d2 has the lowest G 1.5 yet (9) but its sibling fails x1.5.
fig_1207 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s46_s128r24', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s46_s128r24_backward_1m',
                 'X2 seed 60, stock student: the one new teacher whose three students all pass'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s51_s128r24d2', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s51_s128r24d2_backward_1m',
                 'X2 seed 65, distil seed 2: 9 falls of 56 at 1.5x gain, the best yet, but its sibling fails at x1.5'),
] if f)
# 2026-12-04 card: night 44 -- neither a (256,256) student nor a 4M buffer shrinks the distil-seed spread (agree 25/34 and 19/34,
# pass 35/68 and 37/68 vs 42/68); distil variables stop; candidate X2 41 (_s27) seed-0 student (all 8 of its students pass); runner-up X2 29.
fig_1204 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s27_s128r24', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s27_s128r24_backward_1m',
                 'X2 seed 41, stock student: the new candidate (all eight of its students pass)'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s37_s256r24', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s37_s256r24_backward_1m',
                 'X2 seed 51, a (256,256) student: wider, and no better (50 falls of 56 at 1.5x gain)'),
] if f)
# 2026-12-03 card: night 43 -- 48 distil rounds do not shrink the distil-seed spread (agree 22/34, pass 40/68); 9 teachers pass on
# all four students; candidate stays X2 29 (_s15) d1, runner-up X2 41; tonight capacity (256,256) and a 4M buffer, two arms.
fig_1203 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s27_s128r48', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s27_s128r48_backward_1m',
                 'X2 seed 41, 48-round student: the runner-up teacher (all four of its students pass)'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s28_s128r48', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s28_s128r48_backward_1m',
                 'X2 seed 42, 48-round student: misses on backward steps at 1.25x gain, so X2 42 drops out'),
] if f)
# 2026-12-02 card: night 42 -- the two distils of a teacher agree on only 20 of 34 deploy verdicts (59 %); a teacher now counts only
# when both students pass; candidate X2 29 (_s15) d1; tonight --rounds 48 distils on the same 34 teachers.
fig_1202 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s15_s128r24d1', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s15_s128r24d1_backward_1m',
                 'X2 seed 29, seed-1 distil: the candidate (both of its students pass)'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s31_s128r24d1', ['backward_1m'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s31_s128r24d1_backward_1m',
                 'X2 seed 45, seed-1 distil: its seed-0 sibling passes, this one falls on dir probes at 1.25x gain'),
] if f)
# 2026-12-01 card: night 41 -- the distil seed alone flips the deploy verdict on 4 of 8 teachers (threshold noise at gain 1.25);
# every finalist is now distilled twice; 6 new candidates from X2 seeds 35-44; tonight second distils + replicates.
fig_1201 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24', ['backward_1m'],
                 'robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24_backward_1m',
                 'B seed 14, seed-0 distil: the candidate'),
    video_figure('robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24d1', ['backward_1m'],
                 'robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24d1_backward_1m',
                 'the same teacher, seed-1 distil: misses the bar on backward steps at 1.25x gain'),
] if f)
# 2026-11-30 card: night 40 -- DART distillation kills walking (killed); the stride1 0.6 misses were outside the firmware's command
# envelope: at the clamped 0.24 m/s every teacher and stock student is 0/8; the candidate pool grows to 12; tonight replicates only.
fig_1130 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s12_s128r24', ['sidestep_L'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s12_s128r24_sidestep_L',
                 'X2 seed 26, stock student: steps to the left as its teacher does'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s12_s128r24an3', ['sidestep_L'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s12_s128r24an3_sidestep_L',
                 'the same teacher distilled with DART noise 0.3: the student barely leaves the spot'),
] if f)
# 2026-11-29 card: night 39 -- the left-spring training arm (S) and the band at new seeds (B') both fail their tests; the stride1 0.6
# misses are a distillation gap (teachers 0/8, students fall); tonight DART distils of the existing teachers + X2 replicates.
fig_1129 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec110_walk_lser_vol_i86_vref_lg13_mir_s128r24', ['sidestep_L'],
                 'robot_legs_prec110_walk_lser_vol_i86_vref_lg13_mir_s128r24_sidestep_L',
                 'S seed 14 (X2 trained on the left roll spring): its step to the left on the soft-left plant is still short (+0.20 m)'),
    video_figure('robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s7_s128r24', ['sidestep_R'],
                 'robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s7_s128r24_sidestep_R',
                 'B\' seed 21 (X2 + stand band): steps right where X2 at the same seed did not, but falls more at 1.5x than the test asked'),
] if f)
# 2026-11-28 card: night 38 -- deploy-readiness of X2: the stand band does not hold; 5 deploy candidates (B seed 14 wins);
# the new left-spring plant (E, #358) takes away the step and turn to the left; tonight X2 trained on that spring + the band at new seeds.
fig_1128 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24', ['sidestep_L'],
                 'robot_legs_prec109_walk_sagdr_vol_i86_vref_lg13_mir_band_s128r24_sidestep_L',
                 'B seed 14 (X2 + stand band): today\'s deploy candidate, 15 falls of 56 walking at 1.5x'),
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s7_s128r24', ['sidestep_R'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s7_s128r24_sidestep_R',
                 'X2 seed 21: the one X2 seed of 11 that does not step right'),
] if f)
# 2026-11-27 card: night 37 -- x1.5 margin line night 3: the mirror loss restores the step to the right on 11/11 seeds (X2 L2+mirror,
# X1 L1+mirror); neither meets the bar (WALKS / g* / compass); line parked at X2; tonight the stand band on X2 + X2 replicates.
fig_1127 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s128r24', ['sidestep_R'],
                 'robot_legs_prec107_walk_sagdr_vol_i86_vref_lg13_mir_s128r24_sidestep_R',
                 'X2 seed 14 (L2 + mirror loss): steps right again, the recipe from today'),
    video_figure('robot_legs_prec108_walk_sagdr_vol_i86_vref_lg16_mir_s1_s128r24', ['sidestep_R'],
                 'robot_legs_prec108_walk_sagdr_vol_i86_vref_lg16_mir_s1_s128r24_sidestep_R',
                 'X1 seed 15 (L1 + mirror loss): steps right and keeps L1\'s margin (0 falls of 56 walking at 1.5x)'),
    video_figure('robot_legs_prec101_walk_sagdr_vol_i86_vref_lg16_s1_s128r24', ['sidestep_R'],
                 'robot_legs_prec101_walk_sagdr_vol_i86_vref_lg16_s1_s128r24_sidestep_R',
                 'the control, L1 seed 15 without the mirror loss: braces and does not step right'),
] if f)
# 2026-11-26 card: night 36 -- x1.5 margin line night 2: D1 (dose 1.45), W2 (L1 warm from L2), W1 (L1 warm from M1) all lose
# the sidestep right; L2 (1.3) is the margin recipe at the G 1.25 bar; tonight the mirror loss on L2 and L1.
fig_1126 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec104_walk_sagdr_vol_i86_vref_lg145_s128r24', ['sidestep_R'],
                 'robot_legs_prec104_walk_sagdr_vol_i86_vref_lg145_s128r24_sidestep_R',
                 'D1 seed 14, gain randomised over 1.0-1.45: the one seed of nine that still steps right'),
    video_figure('robot_legs_prec105_walk_sagdr_vol_i86_vref_lg16_il2_s128r24', ['sidestep_R'],
                 'robot_legs_prec105_walk_sagdr_vol_i86_vref_lg16_il2_s128r24_sidestep_R',
                 'W2 seed 14: L1 started from the L2 policy, which steps right; after training under 1.0-1.6 it no longer does'),
    video_figure('robot_legs_prec106_walk_sagdr_vol_i86_vref_lg16_im1_s1_s128r24', ['sidestep_R'],
                 'robot_legs_prec106_walk_sagdr_vol_i86_vref_lg16_im1_s1_s128r24_sidestep_R',
                 'W1 seed 15: L1 started from M1, the cleanest under the gain while walking (1-2 falls of 56 at 1.5x), short of the right-step bar'),
] if f)
# 2026-11-25 card: night 35 -- x1.5 margin line night 1: loop-gain DR moves the margin (L1 g* 2.0, L2 1.75-2.0), the stand
# pull does not; under gain 1.5 while walking M1 falls 56/56, L1 0-6/56, but L1 never sidesteps right.
fig_1125 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec101_walk_sagdr_vol_i86_vref_lg16_s1_s128r24', ['sidestep_R'],
                 'robot_legs_prec101_walk_sagdr_vol_i86_vref_lg16_s1_s128r24_sidestep_R',
                 'L1 seed 15, trained with the loop gain randomised over 1.0-1.6: it stands to 2x the gain and walks under 1.5x, '
                 'but asked to step right it does not move (all four seeds)'),
    video_figure('robot_legs_prec102_walk_sagdr_vol_i86_vref_lg13_s128r24', ['sidestep_R'],
                 'robot_legs_prec102_walk_sagdr_vol_i86_vref_lg13_s128r24_sidestep_R',
                 'L2 seed 14, randomised over 1.0-1.3: it steps right, and stands to 1.75x, but falls on 45 of 56 walking '
                 'episodes at 1.5x'),
    video_figure('robot_legs_prec97_walk_sagdr_vol_i86_vref_s128r24', ['sidestep_R'],
                 'robot_legs_prec97_walk_sagdr_vol_i86_vref_s128r24_sidestep_R',
                 'control: the parent M1 at seed 14, with no gain randomisation: it falls on every walking episode at 1.5x'),
] if f)
# 2026-11-24 card: night 34 -- #263 night 3: the turn reference (T) 0 of 3 and the command slew (S) 1 of 3; the volume line
# pauses on M1; tonight night 1 of the x1.5 margin line (loop-gain DR, stand pull).
fig_1124 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec99_walk_sagdr_vol_i86_vref_turn_s128r24', ['turn_180'],
                 'robot_legs_prec99_walk_sagdr_vol_i86_vref_turn_s128r24_turn_180',
                 'T seed 14, the reference that turns with the hip yaws: 10 of 18 compass headings and 8/8 falls at x1.5 '
                 'on the sag plant, worse than its parent at the same seed'),
    video_figure('robot_legs_prec97_walk_sagdr_vol_i86_vref_s128r24', ['turn_180'],
                 'robot_legs_prec97_walk_sagdr_vol_i86_vref_s128r24_turn_180',
                 'control: the parent M1 at seed 14 (16 of 18 headings)'),
    video_figure('robot_legs_prec100_walk_sagdr_vol_i86_vref_slew_s2_s128r24', ['square_return'],
                 'robot_legs_prec100_walk_sagdr_vol_i86_vref_slew_s2_s128r24_square_return',
                 'S seed 16, commands ramped as the firmware will: 17 of 18 headings and 0/8 at x1.5, the one S seed of '
                 'three that meets the bar'),
] if f)
# 2026-11-23 card: night 33 -- #263 night 2: the foot-placement reference and the stand band each meet the bar on 1 of 3 seeds;
# tonight the volume line's last night: the turn reference and the command slew.
fig_1123 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec97_walk_sagdr_vol_i86_vref_s1_s128r24', ['square_return'],
                 'robot_legs_prec97_walk_sagdr_vol_i86_vref_s1_s128r24_square_return',
                 'M1 seed 15, the volume with the new foot placement: all 18 compass headings held and 0/8 falls at x1.5 '
                 'on the sag plant, the one seed of three that meets the bar'),
    video_figure('robot_legs_prec97_walk_sagdr_vol_i86_vref_s2_s128r24', ['square_return'],
                 'robot_legs_prec97_walk_sagdr_vol_i86_vref_s2_s128r24_square_return',
                 'M1 seed 16: also all 18 headings, but 8/8 falls when the servos run 1.5x faster than modelled'),
    video_figure('robot_legs_prec96_walk_sagdr_vol_i86_s2_s128r24', ['square_return'],
                 'robot_legs_prec96_walk_sagdr_vol_i86_s2_s128r24_square_return',
                 'control: the parent VW at seed 16, the old foot placement: 13 of 18 headings'),
] if f)
# 2026-11-22 card: night 32 -- the first command-volume arms (#263): none meets the bar, the volume widens the follower;
# tonight the reference's foot placement (--mimic-volume-ref) and the stand band on the best arm.
fig_1122 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec96_walk_sagdr_vol_i86_s1_s128r24', ['square_return'],
                 'robot_legs_prec96_walk_sagdr_vol_i86_s1_s128r24_square_return',
                 'VW seed 15, trained on the whole command volume with a warm start from the parent walk: 17 of 18 compass '
                 'headings held, the best of the night, and 0/8 falls at x1.5 on the sag plant'),
    video_figure('robot_legs_prec94_walk_sagdr_vol_s1_s128r24', ['square_return'],
                 'robot_legs_prec94_walk_sagdr_vol_s1_s128r24_square_return',
                 'VA seed 15, the same volume warm-started from the older walk: 15 of 18 headings, but 8/8 falls at x1.5'),
    video_figure('robot_legs_prec86_walk_sagdr_s1_s128r24', ['square_return'],
                 'robot_legs_prec86_walk_sagdr_s1_s128r24_square_return',
                 'control: the parent walk GD at the same seed, trained on six directions only: 9 of 18 headings'),
] if f)
# 2026-11-21 card: night 31 -- replicates of the dwell / sway / GD arms (seeds 18 - 21): the dwell's shift gain was seed noise;
# tonight the first command-volume arms (#263) as a sim learnability test.
fig_1121 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec91_walk_sagdr_dw_s5_s128r24', ['walk_steps_L'],
                 'robot_legs_prec91_walk_sagdr_dw_s5_s128r24_walk_steps_L',
                 'prec91 seed 19, the walk with the double-support pause: the biggest shift of the night on the right-foot lift '
                 '(0.77), and it does not pass the walk check, loses both sidesteps and falls 8/8 at x1.5'),
    video_figure('robot_legs_prec92_walk_sagdr_sw75_s5_s128r24', ['walk_steps_L'],
                 'robot_legs_prec92_walk_sagdr_sw75_s5_s128r24_walk_steps_L',
                 'control: prec92 seed 19, the same sway without the pause: about the same shift, walks in all six directions'),
    video_figure('robot_legs_prec86_walk_sagdr_s6_s128r24', ['walk_steps_L'],
                 'robot_legs_prec86_walk_sagdr_s6_s128r24_walk_steps_L',
                 'the walk pool GD, seed 20: the parent of tonight\'s command-volume arms'),
] if f)
# 2026-11-20 card: night 30 -- the stepper-shaped reference (a double-support dwell) on the walk and the march: neither
# holds; the clock-reference RL line is finished; tonight replicates only.
fig_1120 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec91_walk_sagdr_dw_s128r24', ['walk_steps_L'],
                 'robot_legs_prec91_walk_sagdr_dw_s128r24_walk_steps_L',
                 'prec91 seed 14, the walk with a double-support pause in its reference: the only seed whose weight shift reaches '
                 '0.6 on both feet, and it walks too slowly to pass the walk check and loses the left sidestep'),
    video_figure('robot_legs_prec92_walk_sagdr_sw75_s128r24', ['walk_steps_L'],
                 'robot_legs_prec92_walk_sagdr_sw75_s128r24_walk_steps_L',
                 'control: prec92 seed 14, the same bigger sway with no pause, at the parent clock'),
    video_figure('robot_legs_prec93_march_both_sagdr_dw_s1_s128r24', ['walk_steps_L'],
                 'robot_legs_prec93_march_both_sagdr_dw_s1_s128r24_walk_steps_L',
                 'prec93 seed 15, the march with the pause: still the right foot only (all 4 seeds)'),
] if f)
# 2026-11-19 card: night 29 -- the march on the foot-off sag plant (three arms x three seeds + extras): all 12 students
# march on the right foot only; the march parks again; tonight a reference with a double-support dwell.
fig_1119 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec88_march_both_sagdr_s1_s128r24', ['walk_steps_L'],
                 'robot_legs_prec88_march_both_sagdr_s1_s128r24_walk_steps_L',
                 'prec88 seed 15, the march recipe trained on the randomised foot-off sag: it still walks; asked to march, it lifts '
                 'the right foot 6.6 cm on every step and never the left (all 12 students are right-only)'),
    video_figure('robot_legs_prec90_march_both_sagdr_i86_s1_s128r24', ['walk_steps_R'],
                 'robot_legs_prec90_march_both_sagdr_i86_s1_s128r24_walk_steps_R',
                 'prec90 seed 15, the same recipe warm-started from the sag-trained walk: no different'),
    video_figure('robot_legs_prec74_march_both_s128r24', ['walk_steps_L'],
                 'robot_legs_prec74_march_both_s128r24_walk_steps_L',
                 'control: the parent prec74 (play plant), the same probe'),
] if f)
# 2026-11-18 card: night 28 -- the walk on the foot-off sag plant (three arms x three seeds + extras): the weight shift
# does not move on any of 16 seeds; the prec16-lineage RL walk parks; tonight the march re-opens on the sag plant.
fig_1118 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec86_walk_sagdr_s5_s128r24', ['walk_steps_R'],
                 'robot_legs_prec86_walk_sagdr_s5_s128r24_walk_steps_R',
                 'prec86 seed 19, the walk trained on the randomised foot-off sag, on its own plant: the nearest any student came '
                 '(0.52 / 0.69 of 62 mm over the stance foot); none of 16 reaches 0.6 on both feet'),
    video_figure('robot_legs_prec86_walk_sagdr_s2_s128r24', ['sidestep_L'],
                 'robot_legs_prec86_walk_sagdr_s2_s128r24_sidestep_L',
                 'what the sag plant does give: prec86 seed 16 sidesteps left on its own plant (16 of 16 sag students sidestep '
                 '0.4-0.5 m on it; on the play + inset plant the gain mostly vanishes)'),
    video_figure('robot_legs_prec72_walk_ppsi_s128r24', ['sidestep_L'],
                 'robot_legs_prec72_walk_ppsi_s128r24_sidestep_L',
                 'control: the parent prec72_ppsi on its own plant (play + inset sole), the same probe'),
] if f)
# 2026-11-17 card: night 27 -- a robot-sized sway in the walk reference (three parents x three seeds + extras): the weight
# shift does not move and backward walking is lost on 3 of 9 seeds; the narrow-sole walk parks; tonight the foot-off sag plant.
fig_1117 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec82_walk_si_sw75_s2_s128r24', ['walk_steps_R'],
                 'robot_legs_prec82_walk_si_sw75_s2_s128r24_walk_steps_R',
                 'prec82 seed 16, the 2 cm walk with a 75 mm sway in its reference: the right foot still rises about 2 cm, and '
                 'the body still moves only ~0.45 of the way over the stance foot (0 of 9 seeds reach 0.6)'),
    video_figure('robot_legs_prec72_walk_ppsi_s128r24', ['walk_steps_R'],
                 'robot_legs_prec72_walk_ppsi_s128r24_walk_steps_R',
                 'control: prec72_ppsi, the same recipe without the sway, on the same probe: the same step'),
    video_figure('robot_legs_prec82_walk_si_sw75_s2_s128r24', ['backward_1m'],
                 'robot_legs_prec82_walk_si_sw75_s2_s128r24_backward_1m',
                 'what the sway cost: asked to walk backward, prec82 seed 16 stays where it is (0.00 m on the direction '
                 'probe); 3 of 9 sway seeds lost backward'),
    video_figure('robot_legs_prec72_walk_ppsi_s128r24', ['backward_1m'],
                 'robot_legs_prec72_walk_ppsi_s128r24_backward_1m',
                 'control: prec72_ppsi walks backward (0.73 m on the direction probe)'),
] if f)
# 2026-11-16 card: night 26 -- the walk on the robot's narrow sole trained from scratch (two recipes, three seeds each):
# no student walks at all, so the scratch pivot parks; tonight a sway reference sized from the robot's own weight shift.
fig_1116 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec81_walk_si_scratch_s1_s128r24', ['line_1m'],
                 'robot_legs_prec81_walk_si_scratch_s1_s128r24_line_1m',
                 'prec81, the 2 cm recipe trained from scratch (500M steps): asked to walk forward it stays where it is '
                 '(0.09 m in 4 s), the feet barely leave the floor; 0 of 7 scratch students walk'),
    video_figure('robot_legs_prec72_walk_ppsi_s128r24', ['line_1m'],
                 'robot_legs_prec72_walk_ppsi_s128r24_line_1m',
                 'control: prec72_ppsi, the same recipe fine-tuned from the older walk policy, on the same command: it walks'),
    video_figure('robot_legs_prec80_walk_si_l3_scratch_s128r24', ['walk_steps_R'],
                 'robot_legs_prec80_walk_si_l3_scratch_s128r24_walk_steps_R',
                 'prec80, the 3 cm recipe from scratch: the right foot is asked to step and rises well under a centimetre'),
    video_figure('robot_legs_prec81_walk_si_scratch_s128r24', ['sidestep_L'],
                 'robot_legs_prec81_walk_si_scratch_s128r24_sidestep_L',
                 'prec81 seed 14, the one scratch student that moves sideways (0.44 m left on the direction probe), and it '
                 'falls doing it, 8 of 8'),
] if f)
# 2026-11-15 card: night 25 -- the 3 cm reference, more sidestep practice and a slower clock on the robot's narrow sole:
# none holds on 2 of 3 seeds, so the warm-started walk line pivots to training from scratch.
fig_1115 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec78_walk_si_side_s128r24', ['sidestep_L'],
                 'robot_legs_prec78_walk_si_side_s128r24_sidestep_L',
                 'prec78, trained with 40 % sidestep commands (was 25 %) on the narrow sole: asked to step left it '
                 'barely moves (dy +0.02 m on the direction probe), on 3 of 3 seeds'),
    video_figure('robot_legs_prec72_walk_ppsi_s128r24', ['sidestep_L'],
                 'robot_legs_prec72_walk_ppsi_s128r24_sidestep_L',
                 'control: prec72_ppsi, its parent, on the same command (dy +0.02 m): more practice changed nothing'),
    video_figure('robot_legs_prec77_walk_si_l3_full_s128r24', ['walk_steps_R'],
                 'robot_legs_prec77_walk_si_l3_full_s128r24_walk_steps_R',
                 'prec77, the 3 cm lift reference (full length): the right foot rises 2.0-2.2 cm on the one-stride robot '
                 'probe (parent 1.6), still under 3 cm on every seed'),
    video_figure('robot_legs_prec79_walk_si_slow_s128r24', ['line_1m'],
                 'robot_legs_prec79_walk_si_slow_s128r24_line_1m',
                 'prec79, the slower gait clock (0.55-0.65 Hz): no larger weight shift, slower forward (2 of 3 seeds '
                 'fail the walk test), but the x1.5 servo-speed probe on the narrow-sole plant is clean on 3 of 3'),
] if f)
# 2026-11-14 card: night 24 -- the two-foot (AND) march term is one-sided again (0/3 seeds), so the march RL line parks;
# the firmware stance trim in the training loop costs backward walking on 3/3 seeds. Tonight: the walk on the robot's sole.
fig_1114 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec74_march_both_s128r24', ['walk_steps_L'],
                 'robot_legs_prec74_march_both_s128r24_walk_steps',
                 'prec74, the march with the two-foot term (pays only the weaker foot): it still marches on the RIGHT '
                 'foot only (5.7 cm; left 0.1 cm)'),
    video_figure('robot_legs_prec74_march_both_s2_s128r24', ['walk_steps_L'],
                 'robot_legs_prec74_march_both_s2_s128r24_walk_steps',
                 'the same recipe, third seed: LEFT foot only (6.3 cm). 23 of 23 marching seeds are one-legged; the '
                 'march RL line parks'),
    video_figure('robot_legs_prec72_walk_ppsi_s128r24', ['backward_1m'],
                 'robot_legs_prec72_walk_ppsi_s128r24_backward_1m',
                 'control: prec72_ppsi, the walk on the narrow (inset) sole without the stance trim, walking backward '
                 '(dx -0.73 m on the direction probe)'),
    video_figure('robot_legs_prec76_walk_ppsi_trim_s128r24', ['backward_1m'],
                 'robot_legs_prec76_walk_ppsi_trim_s128r24_backward_1m',
                 'prec76, the same walk trained with the firmware stance trim in the loop: asked to walk backward it '
                 'stays put (dx -0.01 m), on 3 of 3 seeds'),
] if f)
# 2026-11-13 card: night 23 -- the walk on the play plant (arm W) and on the inset sole (ppsi), 3 seeds each, and
# the last march replicates. W: side L back in 2/3, side R lost 3/3; ppsi: shifts more, both sidesteps lost 3/3.
# All 20 marching seeds are one-legged; tonight the two-foot AND term (--w-march-both) gets one night, then the line parks.
fig_1113 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec72_walk_pp_s128r24', ['sidestep_L'],
                 'robot_legs_prec72_walk_pp_s128r24_sidestep_L',
                 'prec72, the walk retrained on the play plant (no march): sidestep left is back (dy +0.31 m; the '
                 'march students had +0.01), in 2 of 3 seeds'),
    video_figure('robot_legs_prec72_walk_pp_s128r24', ['sidestep_R'],
                 'robot_legs_prec72_walk_pp_s128r24_sidestep_R',
                 'the same student asked to sidestep right: it barely moves (dy -0.06 m; prec16 -0.49). Side R is lost '
                 'on 3 of 3 seeds: the play plant takes it'),
    video_figure('robot_legs_prec72_walk_ppsi_s128r24', ['walk_steps_L'],
                 'robot_legs_prec72_walk_ppsi_s128r24_walk_steps',
                 'prec72_ppsi, the same walk on the robot-calibrated narrow (inset) sole: it shifts its weight much '
                 'more per step (0.4-0.5 of the way to the stance foot vs 0.1-0.3), but loses both sidesteps (3/3 seeds)'),
    video_figure('robot_legs_prec71_mir_pp_s2_s128r24', ['walk_steps_L'],
                 'robot_legs_prec71_mir_pp_s2_s128r24_walk_steps',
                 'prec71_s2, the third seed of the mirror-loss march: R only again (5.4 cm), torso within 3 deg of level '
                 'on that foot; 20 of 20 marching seeds are one-legged'),
] if f)
# 2026-11-12 card: night 22 -- the march on the play plant (the 11-11 stepper fit). 10 of 10 students march on ONE leg
# (P1-P3 L, the warm start's side; the mirror loss flips it to R), lean 5-6 deg over the stance foot, and lost both sidesteps.
# Rule 4: the line stops for Tom; tonight the walk on the play plant (arm W) + two replicates.
fig_1112 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec71_mir_pp_s128r24', ['walk_steps_L'],
                 'robot_legs_prec71_mir_pp_s128r24_walk_steps',
                 'prec71, the play-plant march with the mirror loss: on the march probe it lifts the R foot 6.4 cm on every '
                 'R step (its parent lifted only the L), the L foot stays down; 0 guard trips, sidesteps lost'),
    video_figure('robot_legs_prec70_slowlift_pp_s1_s128r24', ['walk_steps_L'],
                 'robot_legs_prec70_slowlift_pp_s1_s128r24_walk_steps',
                 'prec70_s1, slow clock (0.5-0.55 Hz) + more commanded lift: the L lift grows to 6.2 cm, the R foot never '
                 'leaves the floor; the torso leans 5 deg over the stance foot'),
    video_figure('robot_legs_prec69_slow_pp_s128r24', ['sidestep_L'],
                 'robot_legs_prec69_slow_pp_s128r24_sidestep_L',
                 'prec69, the slow-clock march student, asked to sidestep left: it no longer does (dy +0.01 m; '
                 'all 10 play-plant students lost both sidesteps)'),
    video_figure('robot_legs_prec16_f075_js20_s128r24', ['sidestep_L'],
                 'robot_legs_prec16_f075_js20_s128r24_sidestep_L',
                 'the control, prec16, the same sidestep (dy +0.47 m on the grade plant); tonight arm W retrains it on the '
                 'play plant, where it falls 8/8 at loop gain x1.5'),
] if f)
# 2026-11-11 card: night 21 -- weight transfer, night 2; march, night 1. The walking sway moved the weight a little on
# 3 seeds, 2 sizes and 2 leads (stride1 robot shift 0.20-0.39, bar 0.6): the line stops. Every reference-march student
# marches on ONE leg only (5 of 6 seeds; side set by the seed). Tonight: the mirror loss on the march, 3 arms x 3 seeds.
fig_1111 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec52_march_s128r24', ['walk_steps_L'],
                 'robot_legs_prec52_march_s128r24_walk_steps',
                 'prec52, the march slice with the reference on, walking: the walk is kept (six directions, x1.5 0/0). '
                 'On the march probe it lifts the R foot 6.3 cm on every R step and the L foot at most 0.75 cm'),
    video_figure('robot_legs_prec59_march_rs_s1_s128r24', ['walk_steps_L'],
                 'robot_legs_prec59_march_rs_s1_s128r24_walk_steps',
                 'prec59, the same march recipe with the soft roll plant (--roll-series-k), seed 15: marches on the L foot '
                 'only (6.3 cm, CoM 0.76 over the stance foot); lost sidestep L and falls 5/8 on the 0.6 m/s stride'),
    video_figure('robot_legs_prec49_ws2_sw35_s128r24', ['walk_steps_L'],
                 'robot_legs_prec49_ws2_sw35_s128r24_walk_steps',
                 'prec49, sway 3.5 cm on the walk-shift-2 policy: the most walking shift of the line (0.39/0.37 on the '
                 'one-stride robot probe, bar 0.6), but sidestep L is lost'),
    video_figure('robot_legs_prec46_sw35_s128r24', ['walk_steps_L'],
                 'robot_legs_prec46_sw35_s128r24_walk_steps',
                 'prec46, sway 3.5 cm on prec16: shift 0.27/0.28 (prec16 0.21/0.16); its seed replicate prec50 and the '
                 '5 cm and no-lead variants land in the same place'),
] if f)
# 2026-11-10 card: night 20 -- weight transfer, night 1. The 11-09 robot run of prec16 never unloaded its R foot;
# the walk-shift reward barely moved the CoM (the imitation reference held the rolls at the standing pose).
# Tonight: --mimic-sway puts the shift into the reference.
fig_1110 = "\n    ".join(f for f in [
    video_file('../hw_sessions/2026-11-09/prec16_run1.mp4',
               '<b>prec16 on the robot, one stride at 0.2 m/s (11-09):</b> the joints are slow (mean knee 115/121 '
               'deg/s, omni14 171/131), but the right foot never leaves the floor: hip roll moves 4-8 deg, the bending '
               'loaded leg yaws the body 46 deg and the rate guard trips',
               name='hw1109_prec16_run1'),
    video_figure('robot_legs_prec43_ws2_s128r24', ['walk_steps_L'],
                 'robot_legs_prec43_ws2_s128r24_walk_steps',
                 'prec43, the walking weight-transfer reward at weight 2: the most shift of the line, CoM 0.35/0.24 of '
                 'the way to the stance foot on the one-stride robot probe (prec16 0.21/0.16, bar 0.6); x1.5 kept'),
    video_figure('robot_legs_prec37_f075_js20_sh35_s2t_s128r24', ['walk_steps_L'],
                 'robot_legs_prec37_f075_js20_sh35_s2t_s128r24_walk_steps',
                 'prec37, 3.5 cm swing target + tighter swing kernel: the best lift on the robot probe (4.4/3.0 cm), '
                 'x1.5 kept, 0 falls, yaw -2 deg, but the same small shift (0.30/0.29)'),
    video_figure('robot_legs_prec34_f075_js20_sh35_lg_s128r24', ['walk_steps_L'],
                 'robot_legs_prec34_f075_js20_sh35_lg_s128r24_walk_steps',
                 'prec34, loop-gain randomisation on prec26: the x1.5 margin comes back (6/6 -> 0/0), but turning '
                 'slows (+52 deg in 4 s, was +102) and the median swing drops to 0.9 cm'),
] if f)
# 2026-11-09 card: night 19 -- the prec line, night 3. Every lever that moved the gait (clearance, speed, yaw,
# symmetry) cost the x1.5 stand margin; prec24's margin was the draw. Tonight: loop-gain DR as the repair.
fig_1109 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec26_f075_js20_sh35_s128r24', ['walk_steps_L'],
                 'robot_legs_prec26_f075_js20_sh35_s128r24_walk_steps',
                 'prec26, swing-height target 3.5 cm (reference lift still 2 cm): the best clearance so far (median '
                 '1.6 cm, 12 % of swings >= 3 cm) and the least yaw (+9 deg on five steps), but the x1.5 margin goes (6/6)'),
    video_figure('robot_legs_prec31_f075_js30_s128r24', ['walk_steps_L'],
                 'robot_legs_prec31_f075_js30_s128r24_walk_steps',
                 'prec31, joint-speed cost 0.3: the slowest gait yet (mean knee 72/61 deg/s, 30 % of walk ticks above '
                 '180 deg/s, prec16 52 %); x1.5 6/8'),
    video_figure('robot_legs_prec29_f075_js20_crouch_s1_s128r24', ['walk_steps_L'],
                 'robot_legs_prec29_f075_js20_crouch_s1_s128r24_walk_steps',
                 'prec29, a second seed of prec24 (the knee-bend channel): 0 falls on every probe again, but the x1.5 '
                 'margin does not replicate (8/8): prec24 had it by the draw'),
    video_figure('robot_legs_prec16_f075_js20_s128r24', ['walk_steps_L'],
                 'robot_legs_prec16_f075_js20_s128r24_walk_steps',
                 'prec16, the parent, for comparison: x1.5 0/0 (re-graded this morning), median swing 1.2 cm'),
] if f)
# 2026-11-08 card: night 18 -- the prec line, night 2. The knee-bend channel keeps 0 falls at crouch 0.9; a
# mirror loss evens the knees; the speed cap, 0.6 Hz, a 0.4 speed cost, a 3 cm lift and a heading term each lose
# something; the shuffle is traced to the swing reward's wide kernel.
fig_1108 = "\n    ".join(f for f in [
    video_figure('robot_legs_prec24_f075_js20_crouch_s128r24', ['walk_steps_L'],
                 'robot_legs_prec24_f075_js20_crouch_s128r24_walk_steps',
                 'prec24, the knee-bend channel on prec16 (referee clip at crouch 1.0): 0 falls on every grade probe '
                 'at crouch 0.9 and 1.0, all six directions; same joint speed as prec16; still a 1.2 cm shuffle'),
    video_figure('robot_legs_prec20_f075_js20_mirror_s128r24', ['walk_steps_L'],
                 'robot_legs_prec20_f075_js20_mirror_s128r24_walk_steps',
                 'prec20, mirror-symmetry loss: knee range 57/54 deg (prec16 67/47), mean knee 73/74 deg/s; '
                 'the yaw drift moves (+12 on five steps, -54 on a 4 s forward walk) instead of going away'),
    video_figure('robot_legs_prec22_f075_js20_l3_s128r24', ['walk_steps_L'],
                 'robot_legs_prec22_f075_js20_l3_s128r24_walk_steps',
                 'prec22, a 3 cm reference lift: median swing 1.8 cm (from 1.2), but the x1.5 margin goes (8/8 falls) '
                 'and walk-to-stop falls 5/8'),
    video_figure('robot_legs_prec19_f075_js20_cap180_s128r24', ['walk_steps_L'],
                 'robot_legs_prec19_f075_js20_cap180_s128r24_walk_steps',
                 'prec19, the firmware 180 deg/s cap: the left knee moves 4 deg, a one-legged hop that yaws +74 deg. '
                 'The third failure of the cap; closed as a training variable'),
] if f)
# 2026-11-07 card: night 17 -- precision at reduced speed (Tom 11-06). A slower gait clock (0.75 Hz) plus a soft
# joint-speed cost halves the knee speed with 0 falls on every probe; the 2 cm lift is a shuffle.
fig_1107 = "\n    ".join(f for f in [
    video_file('../hw_sessions/2026-11-06/shp8_run3.mp4',
               '<b>omni14_shp8 on the robot (battery, shape 8), one stride at 0.3 m/s:</b> no trip, no fall, yaw '
               'ended -3 deg. Tom: "the servos are still moving very fast": knees 281-299 deg/s, the servo top speed',
               name='hw1106_shp8_run3'),
    video_file('../hw_sessions/2026-11-06/shp8_run1.mp4',
               '<b>the same policy, run 1:</b> a normal stride, then it tipped slowly at the stand, folded both '
               'hips, tripped the pose guard outside the recovery window and fell during the autohome',
               name='hw1106_shp8_run1'),
    video_figure('robot_legs_prec16_f075_js20_s128r24', ['walk_steps_L'],
                 'robot_legs_prec16_f075_js20_s128r24_walk_steps',
                 'the reduced-speed candidate: 0.75 Hz clock and a soft joint-speed cost. Mean knee 77/82 deg/s '
                 '(omni14: 164/178), 0 falls on every grade probe, all six directions, but the feet barely lift '
                 '(median swing 1.2 cm)'),
    video_figure('robot_legs_omni14_rs_shp8_s128r24', ['walk_steps_L'],
                 'robot_legs_omni14_rs_shp8_s128r24_walk_steps',
                 'what flew on 11-06, for comparison: the 1.5 Hz clock, knees at the servo ceiling'),
    video_figure('robot_legs_prec12_f075_l3_s128r24', ['walk_steps_L'],
                 'robot_legs_prec12_f075_l3_s128r24_walk_steps',
                 'the slow clock with a 3 cm lift and no speed cost: swings reach 2.5 cm median, but it loses the '
                 'x1.5 margin and falls walking backward. Tonight prec22 tries 3 cm with the speed cost'),
] if f)
# 2026-11-06 card: night 16 -- the omni line. Only dq-lag students survive the robot-speed probes; the robot
# itself tripped and fell on steps5; the stride command overruns the clock cycle.
fig_1106 = "\n    ".join(f for f in [
    video_file('../hw_sessions/2026-11-06/t1_emeet.mp4',
               '<b>omni5_dqlag on the robot, one stride at 0.3 m/s:</b> stood. The command ended 33 ms past the '
               'stand phase, so the clock ran another cycle under the stand command: a third swing, rate trip 3.08 rad/s',
               name='hw1106_t1_stride1'),
    video_file('../hw_sessions/2026-11-06/t2_emeet.mp4',
               '<b>omni5_dqlag on the robot, five steps at 0.3 m/s:</b> about 4 steps, rate trip 3.07, then it tips '
               'over. Second-swing yaw +42 deg; the sim reads about +9 at the robot\'s joint speed',
               name='hw1106_t2_steps5'),
    video_figure('robot_legs_omni5_dqlag_s128r24', ['walk_steps_L'],
                 'robot_legs_omni5_dqlag_s128r24_walk_steps',
                 'the same policy in the sim: all six directions and 0 falls on every robot-speed probe, '
                 'which the robot then failed. A sim pass is necessary, not sufficient'),
    video_figure('robot_legs_omni6_dqlag_crouch_s128r24', ['walk_steps_L'],
                 'robot_legs_omni6_dqlag_crouch_s128r24_walk_steps',
                 'with the crouch channel (Tom: a slight knee bend): the lowest rates on the robot-speed probes, '
                 'but it loses the x1.5 margin (2/8 falls)'),
    video_figure('robot_legs_omni2_d13_gh2h14_sub25_s128r24', ['turn_180'],
                 'robot_legs_omni2_d13_gh2h14_sub25_s128r24_turn',
                 'the gyro hinge at 1.4 rad/s, for comparison: clean guard numbers, but it walks forward only. '
                 'It lost back, both sidesteps and both turns'),
] if f)
# 2026-11-05 card: night 15 -- the get-up on the deploy-faithful start
# (w19k 48/48 x2, its DART student 48/48, 16/16; all 16/16 on the measured sole
# friction mu 0.45 / 0.3); smoothness terms dropped. Legs: walk21_fricact is the
# first student through the refit-actuator stride1; the motion limiter costs the walk.
fig_1105 = "\n    ".join(f for f in [
    video_figure('robot_getup_w19k_s128r24an3', ['recover_prone_fall'],
                 'robot_getup_w19k_s128r24an3_prone_fall',
                 'the get-up candidate: the (128, 128) student on the full deploy chain, '
                 'started as the firmware starts it: 48/48, 16/16 at 15 N, 16/16 at sole mu 0.3'),
    video_figure('robot_legs_walk21_fricact_s128r24', ['walk_steps_L'],
                 'robot_legs_walk21_fricact_s128r24_walk_steps',
                 'trained on the refit actuator: the first student through the robot-speed '
                 'stride1 (0/0 trips), left steps 5/8 >= 3 cm; right still 0/8'),
    video_figure('robot_legs_walk21_fricact_lim3000_s128r24', ['walk_steps_L'],
                 'robot_legs_walk21_fricact_lim3000_s128r24_walk_steps',
                 'through the motion limiter (200 deg/s, 3000 deg/s^2): a quiet stand '
                 '(squeeze 2.4 deg), but every walk -> stop trips the flail guard'),
    video_figure('robot_legs_walk21_fricact_lim2000_s128r24', ['turn_180'],
                 'robot_legs_walk21_fricact_lim2000_s128r24_turn',
                 'at the firmware default 2000 deg/s^2 the policy barely turns '
                 '(heading error 175 deg) and falls 42 % of the card'),
] if f)
# 2026-11-04 card: night 14 -- the get-up on the full deploy chain (the measured
# fast servo + the firmware shaper: w18k 48/48, 15 N 16/16); the DART student
# replicates. Legs: walk18 fell on its first robot stride1 (11-03); every walk18
# continuation raises the stand squeeze; all students fail the refit-actuator gate.
fig_1104 = "\n    ".join(f for f in [
    video_figure('robot_getup_w18k', ['recover_prone_fall'],
                 'robot_getup_w18k_prone_fall',
                 'the get-up through the robot\'s whole actuator chain (fast servo, '
                 'firmware shaper 10 Hz): 48/48 over friction 0.05-0.5, 16/16 under 15 N shoves'),
    video_figure('robot_getup_w12k_s1_s128r24an3', ['recover_supine_ph'],
                 'robot_getup_w12k_s1_s128r24an3_supine_ph',
                 'the DART-noise (128, 128) student on a second teacher: 47/48, 16/16 '
                 'at 15 N: the noise recipe, not one lucky teacher'),
    video_figure('robot_legs_walk20_lowsw30_s128r24', ['walk_steps_L'],
                 'robot_legs_walk20_lowsw30_s128r24_walk_steps',
                 '3x the per-step clearance penalty: 71 % of swings reach 3 cm (63 % '
                 'without), but the lowest step still peaks at 1.3-1.4 cm'),
    video_figure('robot_legs_walk20_b300_s128r24', ['stand_10s'],
                 'robot_legs_walk20_b300_s128r24_stand',
                 'walk18\'s 300M budget on a new seed: stands 8/8 here, but the squeeze rose '
                 '2.0 -> 3.4 deg and it falls 1/8 at x1.5 loop gain'),
] if f)
# 2026-11-03 card: night 13 -- the DART-noise distil gives the first
# firmware-sized get-up at the teacher's level (w12k_s128r24an3: 48/48, 15 N
# 16/16); PPO small nets stay at 7-9/16. Legs: the +600M shaper continuations
# (walk19) lost the x1.5 loop-gain margin; walk18_shp10sq_s128r24 stays the
# candidate; the distil gap is closed on the shaper line; walk_steps still 0/8.
fig_1103 = "\n    ".join(f for f in [
    video_figure('robot_getup_w12k_s128r24an3', ['recover_prone_fall'],
                 'robot_getup_w12k_s128r24an3_prone_fall',
                 'the deployable (128, 128) get-up, distilled with noise on the executed '
                 'actions: 48/48 over friction 0.05-0.5, 16/16 under 15 N shoves (teacher 14)'),
    video_figure('robot_getup_w16k', ['recover_supine_ph'],
                 'robot_getup_w16k_supine_ph',
                 'a (128, 128) get-up trained directly with PPO at residual 0.075: '
                 '48/48 but 9/16 under shoves, like every PPO small net'),
    video_figure('robot_legs_walk19_shp8_12sq_s128r24', ['walk_steps_L'],
                 'robot_legs_walk19_shp8_12sq_s128r24_walk_steps',
                 'shaper-trained student, 64/160 (teacher 59): the walk is smooth but the '
                 'lowest step peaks at 1.3 cm (gate 3 cm), and it lost the x1.5 margin'),
    video_figure('robot_legs_walk19_shp10sq_s128r24', ['stand_10s'],
                 'robot_legs_walk19_shp10sq_s128r24_stand',
                 '+600M on the candidate\'s recipe: stands 8/8 here, but falls 8/8 at x1.5 '
                 'loop gain on the fast actuator (walk18_shp10sq_s128r24: 0/8)'),
] if f)
# 2026-11-02 card: night 12 -- a (128,128) get-up trained directly with PPO
# sweeps 48/48 on one seed (w13k_s1; the other seed sinks after standing);
# the w12k student sweeps 44/48 but loses shoves (4/16). Legs: the
# actuator-DR student walk16_act_s128r24 passes x1.5 loop gain on the
# measured actuator (the hardware-stand candidate); the walk does not
# return under actuator DR.
fig_1102 = "\n    ".join(f for f in [
    video_figure('robot_getup_w13k_s1', ['recover_supine_ph'],
                 'robot_getup_w13k_s1_supine_ph',
                 'a firmware-sized (128, 128) get-up trained with PPO, no distil: '
                 '48/48 over friction 0.05-0.5, 8/16 under 15 N shoves'),
    video_figure('robot_getup_w13k', ['recover_supine_ph'],
                 'robot_getup_w13k_supine_ph',
                 'the same recipe, seed 0: it stands at 21.7 s, then sinks to '
                 '0.29 m (supine ph 1/8 at friction 0.35; sweep 31/48)'),
    video_figure('robot_legs_walk16_act_s128r24', ['stand_10s'],
                 'robot_legs_walk16_act_s128r24_stand',
                 'the hardware-stand candidate: 0/8 falls on the measured actuator at '
                 'x1.5 loop gain (shown on the no-dead-time referee, where it drifts)'),
    video_figure('robot_legs_walk16_act', ['walk_steps_L'],
                 'robot_legs_walk16_act_walk_steps',
                 'the actuator-DR teacher stands but does not step: peaks <= 1 cm '
                 '(walk14 without dead time: 5/8 at >= 3 cm)'),
] if f)
# 2026-11-01 card: night 11 -- the get-up holds on the full deploy contract
# (w12k: asbuilt P32, quantizer, clip within stops: 48/48, 15 N 14/16); the
# first get-up student (w9k -> (128,128)) loses 16/48. Legs: walk14 79/160 is
# the best deployable teacher; its student loses 42; the first step is the
# walk gate now.
fig_1101 = "\n    ".join(f for f in [
    video_figure('robot_getup_w12k', ['recover_prone_fall'],
                 'robot_getup_w12k_prone_fall',
                 'the get-up on the robot\'s own gains, encoder quantizer and stop '
                 'clip: 48/48 over friction 0.05-0.5, 14/16 under 15 N shoves'),
    video_figure('robot_getup_w9k_s128r24', ['recover_prone_fall'],
                 'robot_getup_w9k_s128r24_prone_fall',
                 'the first firmware-sized get-up student: 32/48 over friction '
                 '(teacher 48); it never stands from prone at friction 0.5'),
    video_figure('robot_legs_walk14', ['walk_steps_L', 'walk_steps_R'],
                 'robot_legs_walk14_walk_steps',
                 'the best deployable legs teacher: 79/160, walk_steps 5/8 and 3/8; '
                 'the misses are the first step from standing'),
] if f)
# 2026-10-31 card: night 10 -- the get-up stands on the as-built STS3215
# knees (w9k, w9k_s1, w10k: sweep 48/48, 15 N 15-16/16; #147). Legs, the
# deploy-first recipe on the fitted plant: the (128,128) students lose 10-15
# seed-passes to their teachers and double the power (the distil underfits).
fig_1031 = "\n    ".join(f for f in [
    video_figure('robot_getup_w9k', ['recover_prone_fall'],
                 'robot_getup_w9k_prone_fall',
                 'the get-up on the robot\'s own STS3215 knees: 48/48 over friction '
                 '0.05-0.5, 16/16 under 15 N shoves (the STS3250-knee w5k: 48, 14)'),
    video_figure('robot_legs_walk13_fit_s1', ['walk_steps_L', 'walk_steps_R'],
                 'robot_legs_walk13_fit_s1_walk_steps',
                 'the best deployable-recipe teacher (full map, P32, fitted plant): '
                 'walk_steps left 4/8, right 1/8; 70/160 overall'),
    video_figure('robot_legs_walk13_fit_s128r24', ['walk_steps_R', 'stand_10s'],
                 'robot_legs_walk13_fit_s128r24_steps_stand',
                 'its firmware-sized student: 52/160 (teacher 67), 213 W at a plain '
                 'stand (teacher 80 W): the student hunts around the teacher\'s targets'),
] if f)
# 2026-10-30 card: night 9 -- 30/22 N training shoves barely move the 30 N
# grade (the misses are shoves off the time-indexed prone roll); the analytic
# reference stands open loop on the as-built STS3215 knees (#147). Legs: the
# stop window (#164) fixes the closing step on two seeds; balance drifts
# one-sided when trained on from the two-sided pass.
fig_1030 = "\n    ".join(f for f in [
    video_figure('robot_legs_walk9', ['walk_steps_L'],
                 'robot_legs_walk9_walk_steps_L',
                 'walk shaping kept on for 0.4 s after "stop": the closing step clears '
                 '3 cm in 12 of 16 episodes (walk8 4/16); the first step is the gate now'),
    video_figure('robot_legs_walk9_s1', ['line_1m'],
                 'robot_legs_walk9_s1_line_1m',
                 'the replicate: the stop step holds (10/16 clear), but the 1 m line '
                 'drifts sideways, 1/8 (y 25 cm at 1 m; walk3 7 cm)'),
    video_figure('robot_legs_bal4', ['balance_L', 'balance_R'],
                 'robot_legs_bal4_balance',
                 'trained on from the only two-sided balance: left 7/8, right 1/8 '
                 '(bal3_s1 8/8): the recipe has a one-sided optimum'),
    video_figure('robot_getup_w7k_s1', ['recover_prone_fall'],
                 'robot_getup_w7k_s1_prone_fall',
                 'trained with 30 N shoves: 48/48 over friction, 15 N 16/16, but 30 N '
                 'only 6/16, mostly shoved off the prone roll and never standing'),
] if f)
# 2026-10-29 card: night 8 -- shoves + the early termination after the latch
# hold the stand (w5k 48/48, 15 N 14 and 16/16 on two seeds); the termination
# alone does not (w6k 11/16); 30 N fails on the prone roll. Legs: the balance
# recipe is one-sided in 2 of 3 seeds; holding the clock left the stop step.
fig_1029 = "\n    ".join(f for f in [
    video_figure('robot_getup_w5k_s1', ['recover_prone_fall'],
                 'robot_getup_w5k_s1_prone_fall',
                 'trained with 15 N shoves and the termination kept on after the stand: '
                 '48/48 over friction, and 16/16 under 15 N shoves (no sink)'),
    video_figure('robot_getup_w6k', ['recover_supine_ph'],
                 'robot_getup_w6k_supine_ph',
                 'the control, termination without shoves: 48/48 over friction, but '
                 'under 15 N shoves 11/16 (4 stand, then sink)'),
    video_figure('robot_legs_bal3_s2', ['balance_L', 'balance_R'],
                 'robot_legs_bal3_s2_balance',
                 'the balance recipe, third seed: left 6/8, right 0/8 (clear 24 %): '
                 'one-sided again, bal3_s1 stays the only two-sided pass'),
    video_figure('robot_legs_walk8', ['walk_steps_L'],
                 'robot_legs_walk8_walk_steps_L',
                 'gait clock held at the stand: steady steps ~6 cm, the closing step '
                 'after "stop" still ~0.9 cm, the first step ~1.9 cm'),
] if f)
# 2026-10-28 card: night 7 -- training with 15 N shoves did not harden the
# get-up; the shoves win AFTER the stand (a sink into a ~0.27 m crouch that the
# early termination never ends, #163); 0.075 sweeps 48/48 on a second seed;
# legs: bal3_s1 balances on either foot (7/8, 8/8), the stop step is unmoved.
fig_1028 = "\n    ".join(f for f in [
    video_figure('robot_legs_bal3_s1', ['balance_L', 'balance_R'],
                 'robot_legs_bal3_s1_balance',
                 'bal3, seed 2 of the recipe: one-leg balance passes on BOTH feet '
                 '(7/8 left, 8/8 right, foot clear 98 - 99 %), bal3 was 2/8 each'),
    video_figure('robot_legs_walk7', ['walk_steps_R'],
                 'robot_legs_walk7_walk_steps_R',
                 'a charge on joint motion at the stand (w_still 0.3): steady steps clear '
                 '~6 cm, the closing step after "stop" is still a ~0.6 cm shuffle'),
    video_figure('robot_getup_w4k', ['recover_supine_ph'],
                 'robot_getup_w4k_supine_ph',
                 'trained with 15 N shoves: 8/8 here, but under 15 N it stands in every '
                 'seed and 7/8 then sink to a ~0.27 m crouch'),
    video_figure('robot_getup_w3k_s1', ['recover_prone_fall'],
                 'robot_getup_w3k_s1_prone_fall',
                 'residual 0.075, second seed: 48/48 over friction 0.05 - 0.5 again'),
] if f)
# 2026-10-27 card: night 6 -- the residual 0.15 recipe holds over three seeds
# (47, 47, 43/48) and 0.075 sweeps 48/48, but harder shoves (15 N @ 2 %) knock
# them down half the time; legs: starting balance from the walker makes it
# two-sided (bal3), the stop step stays ~1 cm whatever the variable.
fig_1027 = "\n    ".join(f for f in [
    video_figure('robot_getup_w3k', ['recover_prone_fall'],
                 'robot_getup_w3k_prone_fall',
                 'residual 0.075: up from face-down in every seed at every friction, '
                 '48/48 over 0.05 - 0.5, the first clean sweep'),
    video_figure('robot_getup_w2k_s2', ['recover_supine_ph'],
                 'robot_getup_w2k_s2_supine_ph',
                 'the 0.15 recipe, seed 2: 43/48 over friction; its misses still stand, '
                 'then sink (the old stand-then-tip, now 1 - 2 seeds of 8)'),
    video_figure('robot_legs_bal3', ['balance_L', 'balance_R'],
                 'robot_legs_bal3_balance',
                 'balance started from the walker: a foot up ~8.6 s of 10 on EITHER side '
                 '(bal2: right side 0/8), still 2/8 each on brief touchdowns'),
    video_figure('robot_legs_walk5', ['walk_steps_L', 'walk_steps_R'],
                 'robot_legs_walk5_walk_steps',
                 'twice the start/stop transitions: steady steps 5 - 8 cm, the closing step '
                 'after "stop" still ~0.7 cm (0/8, 0/8)'),
] if f)
# 2026-10-26 card: night 5 -- a smaller residual (0.15) gives the best get-up
# so far (w2k 47/48) and keeps the stand; the w0k recipe's 46/48 was one lucky
# seed of three; friction DR lost again. Legs: the low-swing penalty lifts the
# first step but not the stop step; the mirror loss leaves balance one-sided.
fig_1026 = "\n    ".join(f for f in [
    video_figure('robot_getup_w2k', ['recover_supine_ph'],
                 'robot_getup_w2k_supine_ph',
                 'residual 0.3 -> 0.15: stands from the back and stays up in every seed, '
                 '47/48 over friction 0.05 - 0.5, the best get-up so far'),
    video_figure('robot_getup_w0k_s1', ['recover_supine_ph'],
                 'robot_getup_w0k_s1_supine_ph',
                 'the w0k recipe (residual 0.3), seed 1: stands at ~23 s, then sinks to a seat '
                 'at 0.31 m (1/8; 24/48 over friction)'),
    video_figure('robot_legs_walk3', ['walk_steps_L', 'walk_steps_R'],
                 'robot_legs_walk3_walk_steps',
                 'per-step penalty, weight 5: steady steps 3.2 - 8 cm, the first step '
                 'higher than walk2, the stop step still 0.3 - 1.9 cm (2/8, 0/8)'),
    video_figure('robot_legs_bal2', ['balance_L', 'balance_R'],
                 'robot_legs_bal2_balance',
                 'mirror-symmetry loss on: half the falls of bal1, still stands on one foot '
                 'only one way round (balance_L 5/8, balance_R 0/8)'),
] if f)
# 2026-10-25 card: night 4 -- the centred crouch hold works (w0k 46/48 over
# friction, above its reference's replay) but its seed replicate stands and
# then tips; the first legs-only runs balance one way round only and walk with
# every steady step >= 3 cm but a low first and last step.
fig_1025 = "\n    ".join(f for f in [
    video_figure('robot_getup_w0k', ['recover_prone_fall'],
                 'robot_getup_w0k_prone_fall',
                 'v0k recipe on the centred crouch hold (prone_ikc): 8/8 from face-down at 0.35, '
                 '46/48 over friction 0.05 – 0.5, above its reference replayed with no RL (43/48)'),
    video_figure('robot_getup_w0k_fb1024s1', ['recover_supine_ph'],
                 'robot_getup_w0k_fb1024s1_supine_ph',
                 'the same recipe, seed 101: stands upright at ~23 s, then tips to 0.29 m '
                 '1 – 3 s later in every seed (14/48)'),
    video_figure('robot_legs_bal1', ['balance_L', 'balance_R'],
                 'robot_legs_bal1_balance',
                 'as-built legs-only plant, from scratch: holds the left foot up (7/8) but '
                 'cannot stand on the left foot (balance_R 0/8)'),
    video_figure('robot_legs_walk2', ['walk_steps_L', 'walk_steps_R'],
                 'robot_legs_walk2_walk_steps',
                 'raised swing targets: steady steps peak 5 – 8 cm, the first and the stop '
                 'step stay under 3 cm, so walk_steps fails 0/8'),
] if f)
# 2026-10-24 card: get-up campaign night 3 -- training with hold keeps the
# latch but every policy tips back at the seat push's crouch hold; the
# reference replayed with no RL scores better than all of them (41/48), and the
# centred crouch hold (prone_ikc) fixes the replay's crouch (43/48).
fig_1024 = "\n    ".join(f for f in [
    video_figure('robot_getup_v0k', ['recover_prone_fall'],
                 'robot_getup_v0k_prone_fall',
                 't3k + 600M with --rise-ref-hold: 5/8 from face-down at 0.35; the misses '
                 'tip back onto the seat at the crouch hold (~25 s) and park at 0.29 m'),
    video_figure('robot_getup_v1k_s1', ['recover_supine_ph'],
                 'robot_getup_v1k_s1_supine_ph',
                 'friction DR + hold, the best of the night (31/48 over friction 0.05 – 0.5): '
                 '8/8 from the back at 0.35'),
] if f)
# 2026-10-23 card: get-up campaign night 2 -- every retrain stood and then
# fell (or parked) because of the handover at `recovered`; graded without it,
# u0k gets up 46/48 over joint friction 0.05 - 0.5.
fig_1023 = "\n    ".join(f for f in [
    video_figure('robot_getup_u0k', ['recover_prone_fall'],
                 'robot_getup_u0k_prone_fall',
                 't3k + a second 600M at friction 0.35, refereed with the hand-over: '
                 'up at ~35 s, then falls after the latch (0/8). Graded with the '
                 'hand-over removed, the same policy: 8/8 here, 46/48 over 0.05 – 0.5'),
    video_figure('robot_getup_u2k', ['recover_prone_fall'],
                 'robot_getup_u2k_prone_fall',
                 'friction DR from p13k: parks crouched at 0.29 m and never latches the stand'),
] if f)
# 2026-10-22 card: get-up campaign night 1 -- the feasible prone reference
# trains 8/8; the same policy gets up from supine at its on-the-back phase;
# the supine retrains rise and then fall.
fig_1022 = "\n    ".join(f for f in [
    video_figure('robot_getup_t3k', ['recover_prone_fall'],
                 'robot_getup_t3k_prone_fall',
                 'face-down with the arms where a fall leaves them: searched roll → '
                 'seat push → analytic rise, joint friction 0.35'),
    file_figure('robot_getup_t3k_supine_ph', 'robot_getup_t3k from the back',
                'the same policy, supine start at its reference\'s on-the-back phase '
                '(recover_supine_ph): 8/8 at 0.35, up in 24 s'),
    video_figure('robot_getup_t2k', ['recover_supine'],
                 'robot_getup_t2k_supine',
                 'the supine line retrained at 0.35 on the analytic rise: stands at 22 s, '
                 'falls within seconds of the hand-over'),
] if f)
# 2026-10-12 card: marathon day 4 -- fall recovery as a funnel (roll to the
# back -> the supine get-up -> hand over to the walker), plus the best walker.
fig_1012 = "\n    ".join(f for f in [
    file_figure('funnel_q1k_r5k_c8', 'face-down funnel',
                'roll skill q1k → get-up r5k → walker c8 (arms ramped to rest), '
                'hardware claim, seed 1 · 15/16 seeds standing at 52 s'),
    video_figure('robot_getup_p1k', ['recover_prone'],
                 'robot_getup_p1k_prone',
                 'one long face-down policy: 6/8, but the same recipe with other seeds is 0/8'),
    video_figure('robot_getup_p10k', ['recover_prone'],
                 'robot_getup_p10k_prone',
                 'with root tracking: rolls every seed, then fails the rise out of the crouch'),
    video_figure('robot_walk_c8', ['line_1m', 'push_gauntlet'],
                 'robot_walk_c8_line_push',
                 'best walker (69/144): the line and the push course'),
] if f)
# 2026-10-11 card: marathon day 3 -- the residual get-up (scripted seat push +
# learned correction) stands up from supine 8/8; contrasts with the runs that fail.
fig_1011 = "\n    ".join(f for f in [
    video_figure('robot_getup_r5k', ['recover_supine'],
                 'robot_getup_r5k_supine',
                 'residual get-up, trained without pushes: up in 20 s, 8/8 under the hardware claim'),
    video_figure('robot_getup_r4k', ['recover_supine'],
                 'robot_getup_r4k_supine',
                 'the same line with full training pushes switched back on: up, but does not hold (0/8)'),
    video_figure('robot_getup_r1k', ['recover_supine'],
                 'robot_getup_r1k_supine',
                 'the first residual run, trained with pushes: rises at 21 s, falls back (0/8)'),
    video_figure('robot_getup_r1', ['recover_supine'],
                 'robot_getup_r1_supine',
                 'the robot AS BUILT (no STS3250 knees): reaches standing at 19.6 s, falls back (0/8)'),
] if f)
# 2026-10-10 card: marathon days 1-2 (2026-10-09/10) -- walking c-line on
# Warp, and the first get-up policies tracking the recorded elbow-arm seat push.
fig_1010 = "\n    ".join(f for f in [
    video_figure('robot_walk_c5', ['line_1m', 'push_gauntlet'],
                 'robot_walk_c5_line_push',
                 'the best walker (62/144): the line and the push course'),
    video_figure('robot_walk_c5', ['sidestep_L', 'goal_home'],
                 'robot_walk_c5_side_home',
                 'sidestep and goal-home, trained since c1/c2'),
    video_figure('robot_getup_g4k', ['recover_supine'],
                 'robot_getup_g4k_supine',
                 'get-up from supine: sits up, braces, nearly upright, topples back'),
    video_figure('robot_getup_g7k', ['recover_supine'],
                 'robot_getup_g7k_supine',
                 'stricter tracking: pelvis up on the arms, then sits back down'),
] if f)
# 2026-10-08 card: the first night on MuJoCo Warp -- five swing-lift runs on
# the final plant. Foot-height overlay renders (render_walk_feet.py) of the two
# fine-tuned runs, then referee takes incl. the from-scratch control.
fig_1008 = "\n    ".join(f for f in [
    video_file('runs/_clips/robot_walk_l2_line1m_feet.mp4',
               '<b>robot_walk_l2</b> (lift 0.05 prior → w-mimic 1.5) · line_1m '
               'seed 1 with live sole heights and the 3 cm line: 12 swings, 33 % '
               'clear 3 cm, median peak 2.4 cm, no fall -- it stops stepping '
               'short of the line', name='robot_walk_l2_line1m_feet'),
    video_file('runs/_clips/robot_walk_l4_line1m_feet.mp4',
               '<b>robot_walk_l4</b> (lift 0.07 prior → w-mimic 1.5) · the same '
               'take: 17 swings, 6 % clear 3 cm, median 1.9 cm',
               name='robot_walk_l4_line1m_feet'),
    video_figure('robot_walk_l2', ['line_1m', 'stand_10s'],
                 'robot_walk_l2_line_stand',
                 'the referee takes: the line and the 10 s stand (8/8)'),
    video_figure('robot_walk_c1', ['line_1m', 'stand_10s'],
                 'robot_walk_c1_line_stand',
                 'the control: the same lift, trained from scratch'),
] if f)
watch_figs = [video_figure(*w) for w in WATCH]
watch_grid = "\n    ".join(f for f in watch_figs if f)
watch_html = f"""
  <h2><span class="n">00</span> Watch the current policies</h2>
  <p class="muted" style="font-size:14.5px">Referee reels, cut to the
  scenarios each run is judged on — seed 1 of 8 in every case, the same take
  the scorecard grades, PASS/FAIL and headline burned into the frame. Clips
  live in <code>sim/runs/_clips/</code> next to this page; full reels are the
  <code>&lt;run&gt;.mov</code> in each run directory.</p>
  <div class="vidgrid">
    {watch_grid}
  </div>
""" if watch_grid else ""

n_runs = len([d for d in os.listdir('runs')
              if os.path.exists(os.path.join('runs', d, 'model.zip'))])
for k, v in [('hero', hero), ('dash7', dash7), ('stride', stride),
             ('shuffle', shuffle), ('lunge', lunge), ('flyin', flyin),
             ('cad', cad_uri), ('mjxwalk', mjxwalk), ('mjxturn', mjxturn),
             ('mjxstand', mjxstand), ('mjxpivot', mjxpivot), ('getup', getup),
             ('getup2', getup2)]:
    print(k, len(v) // 1024, 'KB')
print('runs:', n_runs)

HTML = f"""<title>Biped RL — training log</title>
<style>
:root {{
  --bg:#eef1f5; --panel:#ffffff; --panel2:#e7ebf1; --fg:#16202b; --muted:#5c6b7a;
  --border:#d3dae3; --accent:#0e7c9b; --accent-soft:#0e7c9b1a;
  --good:#1f9d57; --warn:#b9820f; --bad:#cc4b4b;
  --mono:ui-monospace,"SF Mono","JetBrains Mono",Menlo,Consolas,monospace;
  --sans:-apple-system,system-ui,"Segoe UI",Roboto,Helvetica,Arial,sans-serif;
}}
@media (prefers-color-scheme:dark) {{
  :root {{
    --bg:#0e141b; --panel:#161d26; --panel2:#1c2530; --fg:#d9e2ec; --muted:#8598a8;
    --border:#263140; --accent:#3fc9e6; --accent-soft:#3fc9e622;
    --good:#46c17f; --warn:#e0a53b; --bad:#e46a6a;
  }}
}}
:root[data-theme="light"] {{
  --bg:#eef1f5; --panel:#ffffff; --panel2:#e7ebf1; --fg:#16202b; --muted:#5c6b7a;
  --border:#d3dae3; --accent:#0e7c9b; --accent-soft:#0e7c9b1a;
  --good:#1f9d57; --warn:#b9820f; --bad:#cc4b4b;
}}
:root[data-theme="dark"] {{
  --bg:#0e141b; --panel:#161d26; --panel2:#1c2530; --fg:#d9e2ec; --muted:#8598a8;
  --border:#263140; --accent:#3fc9e6; --accent-soft:#3fc9e622;
  --good:#46c17f; --warn:#e0a53b; --bad:#e46a6a;
}}
* {{ box-sizing:border-box; }}
body {{ margin:0; background:var(--bg); color:var(--fg); font-family:var(--sans);
  line-height:1.6; -webkit-font-smoothing:antialiased; }}
.wrap {{ max-width:920px; margin:0 auto; padding:clamp(24px,5vw,64px) clamp(18px,4vw,40px); }}
.eyebrow {{ font-family:var(--mono); font-size:12px; letter-spacing:.18em; text-transform:uppercase;
  color:var(--accent); margin:0 0 14px; }}
h1 {{ font-size:clamp(30px,5.5vw,50px); line-height:1.05; letter-spacing:-.02em; font-weight:700;
  margin:0 0 16px; text-wrap:balance; }}
h2 {{ font-size:clamp(19px,3vw,24px); letter-spacing:-.01em; margin:52px 0 18px; font-weight:650;
  display:flex; align-items:baseline; gap:12px; }}
h2 .n {{ font-family:var(--mono); font-size:13px; color:var(--accent); font-weight:600; }}
p {{ margin:0 0 16px; max-width:66ch; }}
.lede {{ font-size:19px; color:var(--fg); }}
.muted {{ color:var(--muted); }}
a {{ color:var(--accent); }}
.meta {{ font-family:var(--mono); font-size:12.5px; color:var(--muted); display:flex; gap:18px;
  flex-wrap:wrap; margin-top:20px; padding-top:18px; border-top:1px solid var(--border); }}
figure {{ margin:0; }}
.grid2 {{ display:grid; grid-template-columns:1fr 1fr; gap:14px; }}
@media (max-width:760px) {{ .grid2 {{ grid-template-columns:1fr; }} }}
.film {{ width:100%; display:block; border:1px solid var(--border); border-radius:10px;
  background:var(--panel2); }}
video.film {{ background:#0b0d10; }}
.vidgrid {{ display:grid; grid-template-columns:repeat(2,minmax(0,1fr)); gap:20px;
  margin:20px 0 6px; }}
@media (max-width:680px) {{ .vidgrid {{ grid-template-columns:1fr; }} }}
figcaption {{ font-family:var(--mono); font-size:12px; color:var(--muted); margin-top:9px;
  letter-spacing:.02em; }}
.kpis {{ display:grid; grid-template-columns:repeat(4,1fr); gap:12px; margin:26px 0 4px; }}
@media (max-width:640px) {{ .kpis {{ grid-template-columns:repeat(2,1fr); }} }}
.kpi {{ background:var(--panel); border:1px solid var(--border); border-radius:12px; padding:16px 16px 14px; }}
.kpi .v {{ font-family:var(--mono); font-size:26px; font-weight:600; letter-spacing:-.01em;
  font-variant-numeric:tabular-nums; }}
.kpi .k {{ font-family:var(--mono); font-size:11px; letter-spacing:.1em; text-transform:uppercase;
  color:var(--muted); margin-top:6px; }}
.card {{ background:var(--panel); border:1px solid var(--border); border-radius:14px;
  padding:22px 24px; margin:24px 0; }}
.card.accent {{ border-left:3px solid var(--accent); }}
.duo {{ display:grid; grid-template-columns:1fr; gap:18px; margin:20px 0; }}
ol.timeline {{ list-style:none; counter-reset:step; margin:0; padding:0; }}
ol.timeline > li {{ position:relative; counter-increment:step; padding:0 0 26px 46px; }}
ol.timeline > li::before {{ content:counter(step,decimal-leading-zero); position:absolute; left:0; top:-2px;
  font-family:var(--mono); font-size:12px; font-weight:600; color:var(--accent);
  width:30px; height:30px; border:1px solid var(--border); border-radius:50%;
  display:flex; align-items:center; justify-content:center; background:var(--panel); }}
ol.timeline > li::after {{ content:""; position:absolute; left:15px; top:30px; bottom:0; width:1px;
  background:var(--border); }}
ol.timeline > li:last-child {{ padding-bottom:0; }}
ol.timeline > li:last-child::after {{ display:none; }}
.timeline h3 {{ margin:2px 0 5px; font-size:16.5px; font-weight:640; }}
.timeline p {{ margin:0 0 12px; font-size:15px; color:var(--muted); }}
.tag {{ font-family:var(--mono); font-size:11px; padding:2px 7px; border-radius:5px;
  background:var(--accent-soft); color:var(--accent); letter-spacing:.03em; white-space:nowrap; }}
.tblwrap {{ overflow-x:auto; border:1px solid var(--border); border-radius:12px; margin:8px 0 6px; }}
table {{ border-collapse:collapse; width:100%; font-size:14.5px; min-width:620px; }}
th,td {{ text-align:left; padding:12px 14px; border-bottom:1px solid var(--border); }}
thead th {{ font-family:var(--mono); font-size:11px; letter-spacing:.09em; text-transform:uppercase;
  color:var(--muted); font-weight:600; }}
tbody tr:last-child td {{ border-bottom:none; }}
td.name {{ font-family:var(--mono); font-size:13px; }}
td.name b {{ color:var(--accent); }}
.pill {{ font-family:var(--mono); font-size:12px; font-variant-numeric:tabular-nums; font-weight:600;
  padding:3px 9px; border-radius:20px; display:inline-block; }}
.pill.g {{ background:color-mix(in srgb,var(--good) 16%,transparent); color:var(--good); }}
.pill.a {{ background:color-mix(in srgb,var(--warn) 18%,transparent); color:var(--warn); }}
.pill.r {{ background:color-mix(in srgb,var(--bad) 16%,transparent); color:var(--bad); }}
.cadgrid {{ display:grid; grid-template-columns:minmax(0,300px) 1fr; gap:24px; align-items:center; }}
@media (max-width:680px) {{ .cadgrid {{ grid-template-columns:1fr; }} }}
.cadgrid img {{ width:100%; display:block; border:1px solid var(--border); border-radius:10px; }}
ul.plain {{ margin:0; padding-left:20px; }}
ul.plain li {{ margin-bottom:9px; }}
code {{ font-family:var(--mono); font-size:.88em; background:var(--panel2); padding:1px 6px;
  border-radius:5px; }}
.rule {{ height:1px; background:var(--border); border:0; margin:48px 0; }}
</style>

<div class="wrap">
  <p class="eyebrow">MuJoCo · PPO → MJX/GPU · training log · updated 2026·08·24</p>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update &middot; 2027&middot;01&middot;01 &middot; night 72: the longer reach is closed, and the walk needs its joint zeros set within 2 degrees</span></p>
    <p><b>The last version on the longer-reach controller fails too.</b> Giving the policy more say over the lean leaves 64 falls in 640 episodes in the furnished room. Policies that never trained on that controller fall 65 times, and 28 is the limit. It follows 13 or 14 of the 18 test directions, where 16 are needed. The walk stays on the controller it has.</p>
    <p><b>New: the walk copes badly with joints that are calibrated a few degrees off.</b> With every joint&rsquo;s zero within 2&deg; it almost never falls on an open floor. Within 3&deg; the best policies of six training seeds fall in 5 % of walks, and within 4&deg; in 23 %. Most of it comes from the joints that roll the hips and ankles sideways. The robot&rsquo;s zeros have moved by up to 4.7&deg; in the past, so this matters for its first walk.</p>
    <p><b>Today and tonight:</b> 18 walking runs in three versions of the current recipe: harder shoves in training, larger zero errors in training, and slow commands that count as walking. If none helps, walking training stops until the robot has walked.
    Simulation only. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_0101}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·31 · night 71: a get-up policy is chosen, and the walk starts training on a controller with a longer reach</span></p>
    <p><b>Getting up: training did better than the plan alone, on six seeds.</b> With pushes of up to 30 N on the way up, the planned kneeling motion alone stands 13 of 64 times. Of the 18 policies trained on it, 17 beat it clearly and keep the hip servos out of overload. None of the six policies on the old motion does: they overload a hip in 6 to 7 of 16 get-ups from the front.</p>
    <p><b>One policy is chosen for the robot&rsquo;s firmware</b> (<code>robot_getup_x10k_kneel_z_s1</code>). On 128 fresh pushed get-ups it stands 96 times, and it overloads a hip least often when the joint zeros are off by up to 3&deg;. Get-up training stops here; the next step needs the robot, which is being rebuilt.</p>
    <p><b>Walking: the controller limits it, not the body.</b> The walk candidate follows only 7 of 18 test directions. On a new controller that shifts the weight further and allows faster combined commands it follows 17 without any retraining, but it falls twice as often among furniture.</p>
    <p><b>Later the same day: the first results say no.</b> Six policies trained on the new controller fall as often among furniture as policies that never trained on it: 73 of 640 against 68, where 28 is the limit. Only one of the six follows the 16 of 18 test directions we ask for. On the old controller one training run falls 40 of 640, but follows only 6 or 7 directions. The walk stays on the old controller. One version is still open: it gives the policy more say over how far the body leans.</p>
    <p><b>Today and tonight:</b> 18 walking runs in three versions, to see whether training on the new controller removes those falls.
    Simulation only. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1231}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·30 · night 70: the get-up overloads the hips by plan, not by policy; a kneeling start fixes most of it</span></p>
    <p><b>The work is back on the full robot with the raised shoulders: getting up and walking.</b></p>
    <p><b>Getting up.</b> A servo held near its limit for 2 seconds cuts its own power. In simulation, on a battery that sags under load, a hip servo would do that in 7 of 16 get-ups from the front. That comes from the planned motion itself: it happens just as often with no policy running. The new plan folds the hips over bent knees first. It cuts that to 1 of 16 from the front. From the back a shoulder servo cut out in 16 of 16, and now in none.</p>
    <p><b>The planned motion alone does at least as well as every get-up policy so far.</b> With an uncertain body it stands 32 of 32 times from the front; the policies stand 24 to 32.</p>
    <p><b>Walking.</b> Training with a wider guess of how far the hips sag (R17, six seeds) neither helps nor hurts: 346 falls in the simulated room against 318 for the recipe before. The walking candidate stays the same.</p>
    <p><b>Added at 06:30: on the first training seed, it can.</b> Three policies trained on the new kneeling motion. Pushed with up to 30 N on the way up from the front, the planned motion alone stands 9 of 32 times; the policies stand 17 to 25. Two of the three also keep the hip servos out of overload. The third overloads the right hip in 4 of 16. </p>
    <p><b>Added at 10:30: it holds on a second seed.</b> The two versions that kept the hips out of overload do it again: they stand 22 and 24 of 32 times from the front under pushes up to 30 N, and get-up training goes on. The third version overloads the right hip on all three of its seeds and is dropped. At pushes up to 45 N nothing stands, with or without a policy. A fourth version, combining the two good ones, trains today and tonight.</p>
    <p><b>The question behind it:</b> can a policy beat the planned motion at all? Three versions on the new kneeling motion, beside the old recipe. If none does, get-up training stops and the robot will use the plan as it is.
    Simulation only; the robot is being rebuilt. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1230}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·29 · night 69: the 3 cm step is a matter of the training seed; this line is parked</span></p>
    <p><b>Starting the penalty on low steps higher does not help.</b> With it starting at 3.5 or 4 cm, about 60 % of the steps reach 3 cm, the same as when it started at 3. One of eight full training seeds meets the rule, with every step above 3 cm.</p>
    <p><b>The extra height is not from the leg.</b> In the eight policies checked, the leg folds 13&ndash;22 mm of the 40 mm asked for, and the rest of the foot&rsquo;s rise comes from the body moving. The one seed that meets the rule falls in 64 of 96 long walks on the harder simulated robot.</p>
    <p><b>Tonight: no new variable.</b> Fresh seeds of the two usual recipes, to look for a better candidate for the robot&rsquo;s return. About one policy in ten is worth comparing with the current lead.
    Simulation only; the robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1229}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·28 · night 68: a slower rhythm does not raise the step, and costs a direction</span></p>
    <p><b>None of six training seeds gets every step to 3 cm.</b> With the slower rhythm 16&ndash;58 % of the steps reach it. In four of the six, one foot clears 3 cm and the other stays at 2.6&ndash;2.9 cm; which foot it is changes with the seed.</p>
    <p><b>All 18 policies are too slow stepping to the left.</b> They reach 14&ndash;41 % of the speed asked for. The joints do run slower (above 180 deg/s 26 % of the time, against 33 %), but that does not make up for a lost direction. Closed.</p>
    <p><b>Tonight: back to the rhythm before, with the penalty on low steps starting at 3.5 or 4 cm instead of 3.</b> Until now it stopped exactly at the height the rule asks for. This is the last night for this line.
    Simulation only; the robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1228}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·27 · night 67: first policies whose steps reach 3 cm, but not yet on every seed</span></p>
    <p><b>A 4 cm target with a penalty on low steps lifts the feet to about 3 cm.</b> On one training seed 95 % of the steps reach 3 cm, on the other full seed 56 %, because one foot stays at about 2.8 cm.
    The rule asks for every step, so it is not met. The starting point reached 3 cm on no step.</p>
    <p><b>Neither change does it alone.</b> The 4 cm target alone gets 28 % of the steps there; the penalty alone gets 1 %.</p>
    <p><b>Tonight: the same recipe with a slower rhythm</b> (0.4&ndash;0.5 gait cycles per second instead of 0.5&ndash;0.6), which should leave time for a higher step with slower joints. The price is walking speed.
    Simulation only; the robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1227}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·26 · night 66: practising long walks does not stop the spin; the 3 cm step is closer than we thought</span></p>
    <p><b>Holding commands for up to 9 seconds in training changes nothing.</b> Seven seeds spin in 60 % of the long walks on the harder plant; the usual recipe does in 58 %. Closed.</p>
    <p><b>The step height was measured in the wrong place.</b> The cards pool walks at up to 0.7 m/s, but these policies train at 0.05&ndash;0.24. Inside that range the usual recipe
    steps 1.3&ndash;2.1 cm high, and the slow rhythm with a 3 cm target steps 2.4&ndash;2.8 cm, every step above 1.9. No policy reaches 3 cm on every step yet. Tonight aims for it with a 4 cm target and with a penalty on each low step.</p>
    <p><b>The robot's own heading correction was missing from our grades.</b> With it, straight walks end about a third less far off course on the harder plant, but turns spin more often.
    Simulation only; the robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1226}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·25 · night 65: long walks tell a different story</span></p>
    <p><b>Walking 12 seconds instead of 4 changes which policy is best.</b> Yesterday's lead student spins in 33 of 64 long walks on the harder plant. A student we already had (seed 106 of the sister recipe) spins in none of 64, on both plants, and is the new lead candidate. Nothing falls, and nothing is flashed.</p>
    <p><b>A likely reason:</b> training never holds one command for more than 4.5 seconds. Tonight trains the usual recipe with holds of up to 9 seconds, on nine seeds.</p>
    <p><b>Reading the foot's slip at the sole does no harm and does not help.</b> The feet drag as much as before (0.36 against 0.37; we wanted 0.27), so the recipe stays as it is.</p>
    <p><b>A correction:</b> the &ldquo;spin guard trips&rdquo; on these cards count body rates over 1.5 rad/s. The robot's guard has allowed 3.0 while walking since November 5, so they mark a spin, not a stop.
    Simulation only; the robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1225}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·24 · night 64: a higher step spins more, and a new lead student</span></p>
    <p><b>The higher target step is closed, and so is the slower rhythm.</b> On three seeds the higher step lifts the feet more on the training plant, yet it trips the
    spin guard in 75&ndash;92 % of walks on the harder plant, against 6&ndash;23 % for the usual recipe trained at the same seeds. So the dragging foot is not the whole cause of the spin.
    The slower rhythm is no better than the usual recipe at the same seed, and its walks are too short.</p>
    <p><b>New lead candidate:</b> a student of the usual recipe at seed 136. Over 64 walks on fresh seeds it trips once on the one-yield harder plant, and it does not fall at loop gain x1.5. Nothing is flashed.</p>
    <p>Tonight trains a fix to the slip penalty: it now reads the sole instead of the foot's centre of mass, as pre-registered in #434. Simulation only; the robot is waiting on the power board.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1224}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·23 · night 63: a higher, slower step does not lift the feet</span></p>
    <p><b>Neither change lifts the feet.</b> We trained a slower rhythm, a higher target step, and both together. On the harder plant the right foot still clears the floor
    by a fraction of a millimetre (we wanted 8 mm), and even on the plant the policies train on it lifts no higher than before. Training did not follow the higher target.</p>
    <p><b>The higher target makes the spin worse:</b> 98 % of walks trip the guard, against 62 % for the usual recipe. The slower rhythm changes nothing.</p>
    <p>So this line of work is parked until the robot can show whether its right foot really drags. Tonight trains the last replicate seeds and the usual recipe at the same seeds.
    The daytime runner no longer takes the night's jobs. Simulation only; the robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1223}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·22 · night 62: the spin is a dragging right foot</span></p>
    <p><b>Practising on the harder plant during distillation does not stop the spin.</b> The students spin as often as the ones trained the usual way
    (45 % of walks), and only 1 of 15 passes our checks.</p>
    <p><b>We now know what turns the body.</b> On the harder plant the feet barely leave the floor, and the right foot drags while it swings forward. When we made
    only that foot slippery in the simulator, the spin trips went from 21 of 24 walks to none, and the robot walked further. Doing the same to the left foot
    changed nothing.</p>
    <p><b>Why the feet stay low:</b> by our calculation, today's training pays best for a 13 mm step. A higher target step alone moves that to 17 mm. A higher target
    with a slower rhythm moves it to 26 mm at almost the same joint speed. Tonight trains each change alone and both together, three seeds each.</p>
    <p>Simulation only. The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1222}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·21 · night 61: three ideas closed, and the spin is in the teacher</span></p>
    <p><b>Training on the plant that spins does not work.</b> On that plant the policy learns to stand still. It never trips the guard because it never walks.</p>
    <p><b>Random yaw kicks in training do not stop the spin.</b> One seed of three spun less; the other two spun on most walks.</p>
    <p><b>A higher reference step on the torso v9 body does not raise the feet.</b> Swings stay near 1.4 cm and falls went up, so flag changes on v9 stop
    until the missing catch step is analysed.</p>
    <p><b>New finding:</b> the trained teachers spin on the harder plant as often as their students, and how much depends on the training seed (from none to
    every walk). Tonight re-distils the five teachers that do not spin, with the student practising on the harder plant, to see whether their students
    stop spinning too.</p>
    <p>Simulation only. The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1221}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·20 · night 60: two ideas closed, and why five-step walks trip the guard</span></p>
    <p><b>The turning reference does not help.</b> Over four seeds it held 64 % of the turns while walking, against 62 % for the recipe, and it
    walked straight less reliably. It is closed.</p>
    <p><b>The torso v9 walk did not repeat.</b> None of six students from two new seeds passes that line's bar, so the result stands at two of nine. The
    feet still lift only 1.0 to 1.5 cm.</p>
    <p><b>Five-step walks trip the safety guard because the robot spins on its stance foot.</b> In most cases checked the spin needs both play in the
    roll joints and a narrow sole. Training never shows the policy the two together. Tonight tests two remedies for that, and a higher step for v9.</p>
    <p><b>New candidate:</b> seed 106, student d2, of the recipe with a different starting policy. On fresh seeds it tripped the body-rate guard on 4 of 64
    walks on the harder grading plant, where the old candidate tripped on 33 of 64. It has less margin when the loop gain is high.</p>
    <p>Simulation only. The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1220}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·19 · night 59: turn test unfinished, the v9 body walks</span></p>
    <p><b>The turning test has one full pair of seeds out of four.</b> Work on the new torso took most of the night. On that pair the turning
    reference held 72 % of the turns while walking, against 57 % for the recipe. One seed decides nothing, so the test continues tonight.</p>
    <p><b>The torso v9 body walks in simulation.</b> Two of three students of one training run pass that line's bar. They are slow, about
    0.1 m/s, and lift the feet 1.4 cm, under the 3 cm rule. Two repeats with new seeds run tonight.</p>
    <p><b>Correction.</b> Since 12-11 this campaign reported the single-stride check as clean when it had counted only falls. The safety guard often
    trips there. The old candidate (heading recipe, seed 84) tripped it on 50 of 72 strides on one of the two grading plants. The
    candidate is now the mirror-weight-3 policy, seed 112, student d1. Its teacher's three students tripped on none of 72 there and on 3 of 72 on
    the other plant. It turns less well. On the first plant neither walks five steps without a trip.</p>
    <p>Simulation only. The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1219}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·18 · night 58: stride calibration makes no difference</span></p>
    <p><b>Matching the reference's stride to the command does not make the sideways steps longer.</b> With and without the calibration the
    policies reach three quarters of a sideways command, and 4 of 9 students pass either way. The setting is closed and the recipe stays
    as it was.</p>
    <p><b>Where the recipe falls short is turning while walking.</b> Over four nights its students held 88 to 100 % of the straight
    headings, but only 17 to 56 % of the left turns while walking forward or sideways. They do not fall; they turn at less than half the
    commanded rate. The candidate (heading recipe, seed 84, student d1) stays.</p>
    <p><b>Tonight</b> tests one cause: the walking reference holds the hip yaw joints still, so the policy is paid against using them to
    turn. The turning reference built in November goes on the recipe, four seeds against four. Simulation only. The robot is waiting on the
    power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1218}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·17 · night 57: the drift line closes</span></p>
    <p><b>A stronger mirror-symmetry term does not straighten the walk.</b> At 10x the policies drifted right more than the control
    and turned right well but left poorly; at 3x they were as straight as the control and passed the most students (8 of 9, the
    control 6 of 9), but not by the margin set in advance. The control itself was the straightest so far this night, so the drift
    moves with the training seed more than with any setting tried. After three nights the drift line stops; the symmetry weight stays
    where it was, and the rest of the drift is left to the robot's ankle calibration. The new starting point keeps passing (19 of 27
    students over three nights). The candidate (heading recipe, seed 84, student d1) stays.</p>
    <p><b>Tonight</b> picks up the command-volume line: the walking reference's stride length is calibrated to the command (it asked
    for 1.2x forward and 1.4x sideways), against the recipe. This morning's policies reach only about three quarters of a sideways
    command. Simulation only. The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1217}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·16 · night 56: the new starting point holds up</span></p>
    <p><b>Starting from the checkpoint that drifts left gives better walkers, and that held on a second night.</b> Seven of its nine
    students passed every test, against two of nine for the usual start (13 of 18 against 5 of 18 over both nights), so it becomes the
    recipe's starting point. It still drifts right, so that is not why it is better. The straightest-start arm's extra margin did not
    repeat. The CPU symmetry test (#413) found the simulated walker exactly left/right symmetric. The drift comes from two places: the
    policy is only nearly mirror-symmetric, and the test plant has the robot's left ankle-roll zero 2.1° off, just outside what training
    varies. The candidate (heading recipe, seed 84, student d1) stays.</p>
    <p><b>Tonight</b> is the last night on the drift: two arms make the mirror-symmetry term 10x and 3x stronger, against the new
    recipe. (Removing the 2.1° ankle offset from the test plant moved this morning's policies only a little, so that is left to the
    robot's calibration.) Simulation only. The robot is waiting on the power board. Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1216}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·15 · night 55: the drift is trained, not inherited</span></p>
    <p><b>Starting from the checkpoint that drifts left did not make the new policies drift left.</b> After training, all three of
    those teachers drift right (0.07–0.14 rad/s), as do the ones started from the straightest checkpoint (0.12–0.27) and the usual
    start (0.09–0.25). So the training recipe itself pushes every policy to the right. Before another night goes into this, a CPU
    test today checks whether the simulated walker is exactly left/right symmetric (issue #413). The left-start arm did pass the
    most students on the full test set (6 of 9, against 3 of 9 for the usual start), and the straightest-start arm kept the most
    margin when the control loop gain is raised 1.5x. The candidate (heading recipe, seed 84, student d1) stays.</p>
    <p><b>Tonight</b> repeats the same three arms at new seeds, with nothing changed, to see whether those two leads are real.
    Simulation only. The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1215}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·14 · night 54: the drift comes with the starting checkpoint</span></p>
    <p><b>Making the foot-off sag symmetric did not stop the rightward drift</b> (0.17 rad/s, the same as with the robot's lopsided
    sag). The heading-reward recipe did not repeat its good turning either (1 of 3 new teachers, against 3 of 3 on 12-10). Overnight
    the reference gait was checked open-loop: it is exactly mirror-symmetric and does not drift. A plant with the legs' masses
    mirrored made no difference. What does line up is the starting checkpoint. The original policy (prec16) walks straight. The four
    policies trained from it with today's recipe in November drift both ways (−0.21, +0.11, +0.16, −0.06 rad/s). Every teacher since
    then starts from the first of them, the one that drifts right. The candidate (heading recipe, seed 84, student d1) stays.</p>
    <p><b>Tonight</b> starts the standard recipe from the left-drifting November checkpoint and from the one that drifts least, at three
    seeds each, against the usual start. If the drift flips with the start, it was inherited. Simulation only. The robot is waiting on
    the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1214}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·13 · night 53: the turn problem is mostly a yaw bias</span></p>
    <p><b>None of the nine new teachers turned well while walking. But the turning test was lopsided.</b> It only asks for left turns,
    and every policy since mid-November drifts to the right when it walks straight ahead (up to 0.4 rad/s). Asked to turn right, the
    same students reach 0.5–1.1 of the commanded rate. With left and right averaged, the teachers sit at 0.5–0.8, and the spread
    between teachers is mostly the size of the drift. Re-scored this way, the heading-reward recipe from 12-10 has the best turning
    (all three of its teachers at 0.65 or above), and the candidate (that recipe, seed 84, student d1) stays. Seed 92 passes every
    check on all three students with the best margin yet (0 to 1 falls of 56 at 1.5x loop gain), but turns weakly.</p>
    <p><b>Tonight</b> tests the likely cause of the drift: the training plant sags more on the left foot than the right (the robot's
    measured asymmetry). One arm makes that symmetric, on the heading-reward recipe. A second arm repeats the heading-reward recipe at
    new seeds, and the wide-gain recipe is the control. Simulation only. The robot is waiting on the power board.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1213}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·12 · night 52: a narrower turn reward does not help either; selection next</span></p>
    <p><b>Making the yaw-rate reward stricter did not make the students turn more while walking.</b> The standard recipe with it turned
    at 0.49 of the commanded rate, the control at 0.49, and the wide-gain recipe with it at only 0.30 (the bar was 0.65). Just one of
    the six new teachers turns well (seed 87, 0.6–0.85); the others turn 0.1–0.4. With the wide gain the stricter reward cost the turn
    outright: 8 of 9 students miss the compass test. Two nights of reward changes have not moved turning, so that line is parked. The
    candidate is unchanged (wide gain + heading reward, seed 84, student d1).</p>
    <p><b>Tonight</b> trains nine more teachers of the wide-gain recipe (the one with the best margin, four nights running) at new seeds,
    three students each, and picks any that both turn and keep the margin. Simulation only. The robot is waiting on the power board.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1212}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·11 · night 51: the heading reward does not fix turning; a new candidate</span></p>
    <p><b>The reward on accumulated heading error did not make the students turn more while walking.</b> With it, the standard recipe
    turned at 0.35 of the commanded rate and the wide-gain recipe at 0.49; the control turned at 0.57 (the bar was 0.65). Pass counts:
    4, 5 and 4 of 9 students. How well a policy turns is decided by its teacher: the three students of one teacher agree, and teachers of
    the same recipe range from 0.1 to 1.0. One wide-gain teacher (seed 84) passes with all three students, turns 0.7–0.8 of the command and
    has the best margin so far (5 falls of 56 at 1.5x on average); one of its students is the new candidate.</p>
    <p><b>Tonight</b> narrows the yaw-rate reward instead (<code>--track-w-sigma 0.25</code>, new flag): a half-speed turn now earns about
    half the reward instead of 85 %. It runs on the standard and the wide-gain recipe, against the standard recipe at the same three seeds.
    Simulation only. The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1211}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·10 · night 50: the wider gain range is not adopted; next, turning while walking</span></p>
    <p><b>The repeat at three new seeds did not confirm the wider loop-gain range (LG).</b> Over six seeds it passed 8 of 18 students
    and 1 of 6 teachers, against a bar of 13 and 3; the control passed 4 and 0. LG's students still fall far less when the servo loop
    is stiffer than nominal (6 falls of 56 at 1.5x on average, against 37), but they fail the same compass check as the control. One
    LG teacher (seed 82) passes with all three students and the best margin so far, and one of its students is the new candidate.</p>
    <p><b>Why the compass fails:</b> while walking and turning, the students turn at about 0.44 of the commanded rate (the check needs
    0.5). The training reward barely charges a half-speed turn. <b>Tonight</b> adds a reward on the accumulated heading error
    (<code>--w-heading 0.5</code>) to the standard recipe and to LG, against the standard recipe at the same three seeds. Simulation only.
    The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1210}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·09 · night 49: a wider loop-gain range cuts the falls under gain</span></p>
    <p><b>Last night tested two changes to the teacher recipe against plain X2 seeds.</b> Widening the loop-gain randomisation to
    1.0–1.45 (LG) gave 6 of 9 passing students and students that fall far less when the servo loop is stiffer than nominal (9 falls of 56
    at 1.5x on average, against 34 for the control). Continuing training from the best teacher (W) gave 5 of 9 and cost margin. The
    control gave 2 of 9. Neither change met the bar set in advance (7 of 9 students, 2 of 3 teachers), LG by one student and one teacher.
    One LG teacher passes with all three students, by far the best margin so far, and one of its students is the new candidate.</p>
    <p><b>Tonight</b> repeats LG against the control at three new seeds. LG becomes the recipe if, over six seeds, at least 13 of 18
    students and 3 of 6 teachers pass, more than the control. Simulation only. The robot is waiting on the power board.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1209}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·08 · night 48: a better teacher, and a test of the recipe</span></p>
    <p><b>Fourteen more teachers now have three students each, and 21 of their 39 students pass the deploy check.</b> Four teachers pass
    with all three students, against one of eleven before. One of them, a fallback teacher trained at seed 102, has the best margin of
    any reliable teacher (23 falls of 56 on average at 1.5x loop gain, against 26 for X2 seed 41), so its first student is the new
    candidate. X2 seed 41 stays the runner-up, because eight of its students pass and this one has only three. One teacher (X2 seed 67)
    lost the step to the right that the mirror loss had brought back.</p>
    <p><b>Tonight</b> tests whether the training recipe, not more seeds, can raise the pass rate: one arm continues training from X2 seed
    41's teacher (W), one widens the loop-gain randomisation to 1.0–1.45 (LG), and three plain X2 seeds are the control. Three seeds
    per arm, three students per teacher. Simulation only. The robot is waiting on the power board.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1208}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·07 · nights 45–47: eleven more teachers, one more reliable one</span></p>
    <p><b>Over three nights, eleven new X2 teachers trained, and each was distilled three times.</b> Half of the 33 students pass the deploy
    check (17), a little below the earlier rate. Only one teacher, X2 seed 60, passes with all three of its students. Its margin (28 falls
    of 56 on average at 1.5x loop gain) is not better than the current candidate's (X2 seed 41, 26), so the candidate stays. One student,
    X2 seed 65's third, set the best margin yet (9 of 56), but its sibling fails, so that teacher does not count.</p>
    <p>Two morning plans were skipped (usage limits), so one night ran only five fallback teachers with no students. The safety net now
    distils every fallback teacher and fills a whole night when no plan was made.</p>
    <p><b>Tonight</b> distils those five teachers, then trains up to nine more X2 seeds with three students each. If none of them beats the
    candidate, the seed search stops there. Simulation only. The robot is waiting on the power board.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1207}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·04 · night 44: a bigger student and a bigger buffer, the same lottery</span></p>
    <p><b>Last night distilled the same 34 teachers two new ways, two seeds each: a student network twice as wide (256x256), and a
    training buffer that keeps every sample.</b> Neither makes the result less of a lottery. The wide students agree with their sibling
    a bit more often (74 %, the bar was 75 %) but pass less often (35 of 68, against 42 for the standard recipe) and are less robust at 1.5x
    loop gain. The bigger buffer changes almost nothing (37 of 68). So the spread comes from the teacher, not the distillation recipe, and
    the recipe stays as it is.</p>
    <p>Each teacher now has eight students. Four teachers pass with all eight. X2 seed 41 is one of them and has the best margin
    (26 falls of 56 on average), so its standard student becomes the candidate; X2 seed 29 (seven of eight) is the runner-up.</p>
    <p><b>Tonight</b> trains eleven more X2 seeds and distils each three times, to find more teachers that distil reliably. Simulation only.
    The robot is waiting on the power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1204}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·03 · night 43: twice the distillation rounds, the same lottery</span></p>
    <p><b>Last night re-distilled the same 34 teachers with 48 DAgger rounds instead of 24, two seeds each.</b> The two students of a teacher
    still get different deploy verdicts on 12 of 34 (agreement 65 %, the bar was 75 %), they pass slightly less often (40 of 68 against 42),
    and their margin at 1.5x loop gain is the same (32.8 against 32.3 falls of 56). So the round count is not the lever, and the recipe
    stays at 24 rounds.</p>
    <p>Each of these teachers now has four students. Nine teachers pass on all four, and that spread is wider than chance, so some
    teachers are easier to distil than others. The candidate stays X2 seed 29 (all four pass, 23 falls of 56 on average). X2 seed 41
    is the runner-up. X2 seed 42 drops out because one of its four students misses.</p>
    <p><b>Tonight</b> tests the two remaining explanations side by side on the same teachers: a wider student (256x256, the width the
    int8 firmware build already runs), and a distillation buffer that keeps every sample. Simulation only. The robot is waiting on the
    power board. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1203}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·02 · night 42: a teacher counts only if both of its students pass</span></p>
    <p><b>34 teachers now have two distilled students each (same teacher, different distillation seed).</b> The two students get the
    same deploy verdict on only 20 of them (59 %). The students fit their teacher equally well, and every one of the 68 keeps all six
    directions and takes the clamped stride without a fall. They differ by a few falls of 56 on the margin probes. So, as decided in
    advance, a teacher now counts only when both of its students pass. 14 do.</p>
    <p>The candidate is now X2 seed 29's second student (18 falls of 56 at 1.5x gain; its sibling 22). The runner-up is X2 seed 42.
    B seed 14 drops out: its second student misses on backward steps.</p>
    <p><b>Tonight</b> tests one variable aimed at that spread: twice as many distillation rounds (48), two seeds each, on the same 34
    teachers. A re-grade of all 68 students with twice the seeds rules out the other explanation, grading noise: a student
    falls in the same places on new seeds, and its sibling does not. The students really differ. Simulation only. The robot is waiting on the power board.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1202}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·12·01 · night 41: which student you get depends on the distillation seed</span></p>
    <p><b>Last night distilled 8 teachers a second time (same teacher, different distil seed) and trained 10 more X2 seeds.</b>
    The second student's deploy verdict differs from the first's on 4 of the 8 teachers. Two of the top three candidates lose it, and
    one near miss gains it. Every flip is small: 1 to 4 falls of 8 on one walking-direction probe at 1.25x loop gain, or one compass
    point. So the pass/fail bar sits inside the noise of distillation. From tonight every finalist teacher is distilled at least twice.</p>
    <p>The 10 new X2 seeds are healthy: all six directions on all 10, no stride falls, and 6 of them pass the deploy bar. The candidate
    stays B seed 14's first student (15 falls of 56 at 1.5x gain). The runner-up is X2 seed 29, the only strong teacher whose two
    students both pass (18 and 22).</p>
    <p><b>Tonight</b> adds no training variable (the robot is down, waiting on the power board). It gives 17 more teachers their second
    distil, and trains 11 more X2 seeds with two distils each. If the two students still disagree on more than a quarter of the teachers,
    a teacher will count only when both of its students pass, and the next night tests longer distillation (48 rounds).
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1201}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·30 · night 40: DART distillation stops the walk; the stride misses were outside the robot's command range</span></p>
    <p><b>Last night re-distilled 22 existing teachers with DART noise (0.3, and 0.6 on 10 of them) and trained 8 more X2 seeds.</b>
    DART is out. All 40 noisy students stop walking: they step sideways about 0.05 m where the normal students step 0.4 m, and they
    turn about 10° where the normal students turn 90°. With noise in the data the rollouts fall three times as often, and the small
    student learns the stand.</p>
    <p><b>The finding of the morning:</b> the one-stride probe (stride1 0.6), which most students failed, asks for 0.6 m/s. The firmware
    clamps every command to the range the policy was trained on, which is 0.24 m/s for this line. So on the robot that stride arrives
    at 0.24 m/s. At 0.24 m/s, <b>all 30 teachers and all 30 normal students are 0 of 8</b> on both lateral plants. There was no
    distillation gap; the grader was asking for a command the robot can never send. With the corrected probe, 12 students
    pass the deploy bar (it was 5). The candidate stays B seed 14 (15 falls of 56 at 1.5x gain), and the runner-up is the new X2
    seed 28 (18).</p>
    <p><b>Tonight</b> adds no new training variable, because the robot is down (power board). It distils 8 teachers a second time
    with a different seed, to see how much the distil alone changes a verdict, and it trains 12 more X2 seeds for the pool.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1130}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·29 · night 39: the soft-left training and the band both fail; the stride misses come from distillation</span></p>
    <p><b>Last night trained X2 on the soft left leg (S, 6 seeds) and re-tested the stand band at new seeds (B', 5 seeds).</b>
    S does not hold: on the soft-left grading plant its step to the left is +0.20 / +0.21 / +0.29 m on the counted seeds (X2 +0.13 /
    +0.20 / +0.31), so it misses the +0.25 m bar, and it costs margin on the inset sole. It is parked. A new offline record (#361)
    also finds that the soft-left plant does not have the robot's mechanism in a closed loop. B' does not hold either: walking at
    1.5x gain it falls 42 / 32 / 31 times of 56 against X2's 45 / 39 / 22. The band is out for good. No new deploy candidate; the
    candidate stays B seed 14.</p>
    <p><b>The finding of the morning:</b> the most common reason a student misses the deploy bar is that it falls on the one-stride
    probe (stride1 0.6 refit). That is 16 of 28 students. <b>Every teacher I graded is 0 of 8 there</b>, while 7 of their students
    fall 3-16 of 16. So the gap is in distillation. The legs line has never used DART (noise on the student's actions while it collects
    data), which the get-up line's deployable students all used.</p>
    <p><b>Tonight</b> re-distils 22 existing teachers with action noise 0.3, each paired with its stock student. It also runs 10 at
    0.6 to see the effect of more noise, and then trains 8 more X2 seeds, each with a stock and a DART student. Simulation only; the
    robot is still down. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1129}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·28 · night 38: five deploy candidates; a softer left leg in the grader takes away the step to the left</span></p>
    <p><b>Last night tested a stiller stand (the stand band) on the X2 recipe, plus five more X2 seeds.</b> The band does not
    make the stand stiller: the jitter goes up on 4 of 6 paired seeds, so it stays out of the recipe. It did fall less often
    walking at 1.5x gain (mean 30 of 56 against X2's 42), which was not the question, so tonight tests that on fresh seeds.</p>
    <p><b>Five students now pass the whole deploy-candidate bar</b> (all six directions, the margin probes, the stride, the
    compass and the walk start). By the pre-committed tie-break the candidate is <b>B seed 14</b>. Nothing is flashed: the robot
    is still down.</p>
    <p><b>A new grading plant</b> came in overnight (PR #358). It models the left leg's roll chain as about twice as soft as
    the right, as the flight records show. On it, every X2 and B student steps left only 0.1-0.3 m (0.34-0.50 m on the sag
    plant) and turns left less. <b>Tonight</b> trains X2 on that left spring instead of the foot-off sag (3 counted seeds and 3 extras),
    plus the band at 3 new seeds and 2 extras. Simulation only.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1128}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·27 · night 37: a symmetry term brings back the step to the right; the margin line is parked</span></p>
    <p><b>Last night tested why the step to the right kept dying.</b> The policies have always led sidesteps with the left foot. Two
    arms added a mirror-symmetry loss: X2 on L2 (gain range 1.0-1.3) and X1 on L1 (1.0-1.6). <b>It worked on every seed:</b>
    all 11 students step right again, 0.29-0.47 m in 4 s, where L1 and last night's arms managed 0.04-0.11 m.</p>
    <p><b>Neither arm passes the whole bar, though.</b> X2 keeps all six directions and 14-17 compass headings. It misses the
    walk-start test by 1 cm on two seeds, and on two seeds its stand margin drops to 1.6x. X1 keeps L1's margin (0 falls of
    56 walking at 1.25x, 0-8 at 1.5x), but it starts walking too slowly at 1.0x and holds only 12-14 headings. After three nights
    the margin line is parked. The recipe is now <b>X2 = L2 + the mirror loss</b>, because a lost direction rules a policy out
    and margin above the 1.5x bar does not.</p>
    <p><b>Tonight</b> adds the stand band (a stiller stand at zero command) to X2 at the same seeds, with six more X2 seeds to
    widen the pool of candidates for when the robot is back. This is simulation only; the robot is still down. Two harness
    faults were fixed this morning: a 26-hour referee hang that blocked the collection, and a grader path bug.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1127}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·26 · night 36: the step to the right does not survive a gain range above 1.3; tonight a symmetry term</span></p>
    <p><b>Last night tried to keep L1's margin and win back the step to the right</b>, with three arms of three seeds plus an extra.
    The first used a smaller gain range (1.0-1.45). The second and third trained L1's range starting from the L2 and M1 policies, both of
    which step right. <b>None passes.</b> All three still stand at 1.5x on every plant and every seed. But only one seed of nine
    steps right, and none holds more than 12 of the 18 compass headings. The warm starts show that a gain range above about 1.3
    does not just fail to learn the step to the right: it <b>trains it away</b>, even from a policy that had it.</p>
    <p><b>A day measurement moves the bar.</b> Replaying 293 robot walks shows that, while walking, the robot's joints answer the
    policy like the simulation does (gain about 1.0). The 1.5x came from a stand. Walking probes are now graded at 1.25x as the bar
    and 1.5x as the margin. Every arm and L2 (range 1.0-1.3) are clean at 1.25x, so <b>L2 becomes the margin recipe</b>, and
    the range stops growing.</p>
    <p><b>Tonight</b> (night 3, the line's last unless this works) tests why the right step is the one that dies. The policy family
    has always led sidesteps with the left foot. Two arms add a mirror-symmetry loss, one on L2 (the candidate) and one on L1 (the
    test of the cause). This is simulation only; the robot is still down. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1126}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·25 · night 35: randomising the loop gain buys the margin; the cost is the step to the right</span></p>
    <p><b>Last night started the margin line</b> on the foot-placement walk (M1), three arms of three seeds plus an extra. The first two
    randomise the policy's loop gain in training, over 1.0-1.6 (L1) and 1.0-1.3 (L2). The third pulls the stand toward home (L3).
    <b>The randomised gain moves the margin a long way</b>: L1 stands up to 2x the gain on all four seeds and L2 to 1.75-2x,
    where M1 manages 1.5-1.7x. The pull toward home does not (1.5, 1.5 and 1.75x).
    <b>No arm meets its full bar</b>, because at the modelled gain the margin costs movement. L1 turns less, does not pass the walk
    check and <b>never sidesteps right</b>. L2 holds 2-5 fewer compass headings and turns 8-32 % less on two seeds of three.</p>
    <p><b>A new test changes how that cost reads.</b> The 1.5x test was applied only while standing. Applied while walking, M1 falls
    on all 56 walking episodes on each of its three seeds, L2 on 38-49 and L1 on 0-6. At 1.3x, L1 turns and walks normally.
    Most of the cost is the stride being sized for the higher gain. The exception is the step to the right, which L1 does not
    take at any gain.</p>
    <p><b>Tonight</b> (night 2 of 3) keeps L1's margin and tries to win back the step to the right, with three arms. The first
    randomises the gain over 1.0-1.45. The second and third train L1's setting starting from the L2 policy and from the M1 policy
    at the same seed, both of which still step right. Every policy will also be graded walking under 1.3x and 1.5x. This is
    simulation only; the robot is still down. Whether the robot's 1.5x (measured on a stand, 11-02) also applies while walking
    is not measured yet. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1125}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·24 · night 34: neither the turning reference nor the command ramp passes; the next nights go to the margin</span></p>
    <p><b>Last night tested two remaining causes on the foot-placement arm (M1)</b>, three seeds each plus extras. The first was a
    training reference that turns the feet with the hip yaws (#347). The second ramped every command change as the firmware
    will (#266). <b>Neither met the bar</b> of 2 of 3 seeds that hold 16 of 18 compass headings with the six directions, walking
    and the loop-gain margin. The turning reference held fewer headings than its parent at every counted seed (10, 15 and
    14 against 16, 18 and 18). Two of its seeds also fell 8/8 when the policy's output gain was raised 1.5x. The ramp passed
    on 1 seed of 3. It cleared the 1.5x test on all five seeds, but a finer ladder shows its cut-off gain is 1.6 on four of
    them, so it adds no real margin. Its forward travel was also weaker.</p>
    <p><b>Decision.</b> The command-volume line has had its three nights, so it pauses with M1 as its recipe. <b>Tonight
    starts the margin line</b> on M1, from this morning's diagnosis (docs/design-v6/2026-11-24-volume-x15-margin.md). It runs
    three seeds of three arms: loop-gain randomisation over 1.0-1.6 (the only lever that has moved the margin before), the
    same over 1.0-1.3, and a small pull toward the home pose while standing. They are graded on a gain ladder, not on the 1.5x
    bit alone. This is a simulation test only; the robot is still down for its hip repair.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1124}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·23 · night 33: the new foot placement holds every heading on two seeds, but the margin is the limit</span></p>
    <p><b>Last night tried the training reference's new foot placement</b> (#346: for sideways and diagonal commands the leading
    foot steps out and the other closes to its normal width) and, in a second arm, counting slow commands as walking (#345).
    <b>Neither met the bar</b> of 2 of 3 seeds holding 16 of 18 compass headings with the six directions and the loop-gain margin:
    each did it on 1 seed of 3, like the parent. <b>The foot placement holds the most headings yet</b>: all 18 on two seeds, and
    the forward-to-back-right change that no policy learned before now holds on 3 of 5 seeds. But two of its five seeds fall
    when the servos are 1.5x faster than modelled (4/8 and 8/8), and that margin, not the headings, is what keeps it under
    the bar. Counting slow commands as walks costs nothing measurable.</p>
    <p><b>Tonight</b> is the last night of new variables for this line, unless an arm meets the bar. It tests two remaining causes,
    each on the foot-placement arm with three seeds plus extras. The first is a reference that turns the feet with the hip yaws
    (#347, merged this morning): until now the reference never turned the body, and the walk-plus-turn headings fail most.
    The second ramps each command change as the firmware will (#266), instead of stepping it. This is a simulation test only;
    the robot is still down for its hip repair. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1123}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·22 · night 32: training on every walking direction widens what the policy follows, but no arm passed the bar</span></p>
    <p><b>Last night trained the first policies on the whole command volume</b> (any mix of forward, sideways and turning; #263)
    in three arms of three seeds each. <b>None met the bar</b> of 2 of 3 seeds holding 16 of 18 compass headings with the six
    directions and the loop-gain margin. The best arm, the volume with a warm start from the parent walk, did it on 1 seed of 3
    (17 of 18 headings). <b>The volume still helps</b>: the median number of headings held rose from 12 (the parent) to 16 with
    that warm start and 15 without it; half the volume (the third arm) did not help. Every policy kept all six directions and
    walks. The heading no policy learns is the change from forward to back-right, and the walk-plus-turn combinations stay weakest.</p>
    <p><b>Tonight</b> tries the fix that landed on main this morning (#346): the training reference used to put the closing foot
    on top of, or across, the other foot for sideways and diagonal commands; now the leading foot steps out and the other closes
    to its normal width. A second arm counts slow commands as walking rather than standing (#345), which the firmware will read.
    Both on the best arm, three seeds each plus extras and two more seeds of the parent arm. This is a simulation test only;
    the robot is still down for its hip repair. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1122}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·21 · night 31: the pause's small gain was luck; tonight the first policies trained on any walking direction</span></p>
    <p><b>Last night ran more seeds only</b>: four more each of the walk with the double-support pause, the same sway without
    the pause (the control), and the parent walk. <b>Over all eight seeds the pause does not shift the weight further than the
    control</b> (median 0.58 / 0.54 of the way over each foot, against 0.48 / 0.53; the bar was 0.10 more on both feet). The
    gain on the weaker side two nights ago came from the first four seeds and reversed on the next four. What the pause does
    reliably is cost the walk: 5 of 8 seeds fail the walk check and 4 of 8 lose the left sidestep. All 8 control seeds walk.</p>
    <p><b>Tonight</b> starts the full command volume (#263, on main since this morning): the policy is trained on any mix of
    forward, sideways and turning, not just the six directions. Three arms on the parent walk, three seeds each plus one extra:
    every walk command from the volume, half of them from the volume, and the volume with a warm start from the parent itself.
    The parent already walks most compass headings, diagonals included, in this morning's new compass check (a median 12 of 18
    probes); it fails the combinations of walking and turning. An arm counts if 2 of 3 seeds hold 16 of 18 and keep the six
    directions. This is a simulation test of whether the policy can learn the volume; the robot is still down for its hip repair
    and nothing here is a robot candidate. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1121}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·20 · night 30: a pause on both feet before each step does not fix the weight shift; the clock-reference line is finished</span></p>
    <p><b>Last night tested the robot stepper's shape in the training reference: shift the weight with both feet down, wait,
    then lift.</b> There were three arms (the walk with the pause, the march with the pause, and the walk with the same bigger
    sway and no pause as the control), three seeds each plus one extra, on the foot-off sag plant. <b>The walk:</b> only 1 of 3
    seeds shifts 0.6 of the way over each foot. That seed walks too slowly to pass the walk check, loses the left sidestep and
    falls 6/8 at x1.5. The pause's slower clock costs speed on every seed (forward 0.5-0.65 m against the parent's 0.96).
    <b>The march:</b> all 4 seeds still lift the right foot only. <b>The control</b> behaves as predicted: the bigger sway
    alone does not move the shift. On average the pause raised the shift a little (0.60 against 0.35 on the weaker side), but
    not to the bar, and not on the play + inset-sole plant.</p>
    <p><b>Decision</b> (committed yesterday): the clock-reference line is finished for both the walk and the march. That is 11
    nights with no gain the robot confirmed. The next useful step needs the robot: the hip repair, then measuring how far the
    simulation matches it (#259). <b>Tonight</b> runs replicates only: more seeds of the pause, the control and the parent, to
    settle whether the small gain from the pause is real. They test no new idea. Nothing here is a robot candidate.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1120}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·19 · night 29: the march on the sag plant lifts only the right foot, on all 12 policies; it parks, and tonight's reference gets a double-support pause</span></p>
    <p><b>Three march arms on the foot-off sag plant, three seeds each plus one extra, 12 policies: every one marches on the
    right foot only.</b> The right foot rises 4.5-6.6 cm with the body shifted 0.6-0.7 of the way over the left foot and leaning
    5-9 degrees over it. The left foot never leaves the floor. On the older plants the seed chose the side; on the sag plant every
    seed chooses the right. They all still walk, and their weight shift while walking is unchanged (at most 0.57 on the weaker
    foot, where the robot needs about 1.1-1.3).</p>
    <p><b>Decision:</b> the march parks again, as committed yesterday (eight nights, 47 policies, all one-sided). What every
    reference so far has in common: the swing foot starts to rise the moment the other one lands, with no time on both feet,
    so the weight shift has to happen while a foot is already lifting. The robot's own stepper does the opposite: it shifts
    fully, waits, then lifts. <b>Tonight:</b> a reference with that pause (built today: the body crosses over with both feet
    down, holds, then the foot lifts, at the same swing speed), on the walk and on the march, plus a control with the bigger
    shift and no pause. If neither the walk nor the march moves, the clock-reference line is finished and the next step needs
    the robot. The robot is out of service (broken hip joint); nothing here is a robot candidate.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1119}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·18 · night 28: the foot-off sag plant does not move the weight shift either; the RL walk parks, the march gets one night on the new plant</span></p>
    <p><b>Three walk arms on the foot-off sag plant (the fitted sag, the sag randomised 0.5-1.5x, and the sag with the 3 cm
    lift), three seeds each plus extras, 16 policies in all: none moves its body further over the stance foot.</b> They move
    0.4-0.55 of the model's 62 mm, where the robot needs ~1.1-1.3. The right foot rises a little more with the randomised sag
    (2.3-3.1 cm when walking, against 2.1), but not on the single stride, and never 3 cm. The new thing: on the sag plant
    every one of them sidesteps 0.4-0.5 m both ways, which the earlier policies could not. On the older plant that gain mostly
    disappears, so it says as much about the plant as about the policy.</p>
    <p><b>Decision:</b> after six nights and 43 seeds in which no plant or reference change moved the weight shift, the RL walk
    on the current reference parks. The next walk reference will be taken from the host stepper's slow gait, which the robot
    does walk (it shifts, waits, then lifts). That is a day job and is not built yet. <b>Tonight:</b> the march in place
    (milestone 1) gets one night on the sag plant, where a lift without a shift tips. It was parked on 11-14 because every
    march lifted only one foot. Three arms run, on three seeds each plus one extra. The robot is out of service (broken hip
    joint), and nothing here is a robot candidate. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1118}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·17 · night 27: the sway reference does not move the weight shift; the walk moves to the foot-off sag plant</span></p>
    <p><b>A 75 mm side-to-side sway in the walk reference, on three parents (2 cm lift, 3 cm lift, slower clock), three seeds
    each plus one extra: none of the twelve policies moves its body further over the stance foot.</b> They still move
    ~0.35-0.5 of the model's 62 mm, where the robot needs ~1.1-1.3. The right foot still rises 1.5-2.5 cm. All still walk
    forward. Three seeds lost walking backward. As decided on 11-16, the walk on the narrow-sole plant parks after five nights
    and 27 seeds.</p>
    <p><b>Tonight: the same walk on the foot-off sag plant.</b> This plant model was fitted last evening to what the robot does
    when a foot leaves the floor: the body sags toward the lifted foot (6.4 deg on a left stance, 2.9 on a right). Replayed,
    it keeps the robot's clean walks up and tips the quick-raise walks the way the robot did, which no earlier plant did. No
    policy has trained on it yet. The test is whether a plant that punishes a small shift makes the policy shift more. Three
    arms run: the fitted sag, the sag randomised 0.5-1.5x, and the sag with the 3 cm lift, each on three seeds plus one extra.
    The robot is out of service (a printed hip joint broke on 11-16), and nothing here is a robot candidate.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1117}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·16 · night 26: from scratch, the walk does not appear; next, a robot-sized weight shift</span></p>
    <p><b>Two walk recipes on the robot's narrow sole, trained from scratch for 500M steps, three seeds each, plus a short
    pilot: not one of the seven policies walks.</b> They learn to stand and turn on the spot. Asked to walk at 0.3 m/s they
    move 0-9 cm in four seconds, and the feet rise less than a centimetre. The fine-tuned parent walks 0.7 m on the same
    probe. So the warm start is what makes these recipes walk at all; starting over does not fix the weight shift.</p>
    <p><b>Decision: the from-scratch line parks, and the narrow-sole walk gets one more night, on the reference.</b> The
    imitation reference keeps the hip and ankle rolls at the standing pose, so it never asks the body to move over the stance
    foot. On the robot's narrow sole the body has to move about 75 mm (1.2 times the model's 62 mm, measured on the robot by
    the stepper and the dwell walks), and every narrow-sole policy so far moves only 20-35 mm and lifts the right foot 1.4-2.3 cm.
    An earlier sway test (35 and 50 mm) ran on the old wide-sole plant, which never needed the shift. Tonight: a 75 mm sway in
    the reference on three parents (2 cm lift, 3 cm lift, slower clock), three seeds each. If none moves the shift, the RL walk
    on this sole parks until the simulation reproduces the robot. Nothing is a robot candidate.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1116}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·15 · night 25: the walk line starts over from scratch</span></p>
    <p><b>Three changes against the narrow-sole walk's three faults, three seeds each: none holds.</b> A 3 cm lift reference raises
    the right foot by about half a centimetre (to 2.0-2.2 cm on the one-stride robot probe) but not to 3 cm, and costs falls on
    the fast one-stride probe on 3 of 3 seeds. Doubling the share of sidestep commands leaves both sidesteps lost (2-10 cm of
    the 15 asked) and adds backward falls. A slower gait clock does not shift the weight further and walks slower, though on the
    narrow-sole plant it is clean on the x1.5 servo-speed probe on all three seeds.</p>
    <p><b>Decision: start the walk over from scratch.</b> This line has now run three nights with no change moving the weight
    shift, the right-foot lift or the sidesteps. Every walk policy since late October is fine-tuned from the one before, back
    through plants with a wider sole and stiffer joints, and none was ever trained from scratch on the plant that matches the
    robot. Tonight: the same two recipes (3 cm and 2 cm lift) with no warm start, a longer run (500M steps), three seeds each.
    Nothing is a robot candidate; the robot walks on the scripted dwell gait meanwhile.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1115}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·14 · night 24: the march line parks</span></p>
    <p><b>Paying only the weaker foot did not make the march two-legged.</b> The new two-foot term rewards a march by its
    worse foot, so a one-legged march should earn nothing for lifting. Three seeds: one marches on the right foot only, one on
    the left only, one stopped marching. On the narrow sole it was worse (two of three never march). Across six nights, 23
    seeds found a march and every one is one-legged: the rewards, the mirror loss, the warm start and the seed only pick the
    side. As decided yesterday, <b>the march RL line parks</b>; the robot marches and walks on the scripted dwell gait meanwhile.</p>
    <p><b>The firmware's stance trim in the training loop costs backward walking.</b> The right foot lifts a little more
    (about 2.2 cm against 1.6) but the torso tilts more (12-13 deg against 10) and none of the three seeds walks backward any
    more. Tonight all three arms are the walk on the robot's narrow sole, each with one change against its three faults:
    a 3 cm lift reference (the right foot is under 3 cm everywhere), more sidestep practice (both sidesteps are lost), and a
    slower gait clock (closer to the slow gait that works on the robot). Nothing is a robot candidate.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1114}
    </div>
  </div>
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·13 · night 23: the walk on the robot's roll play and sole</span></p>
    <p><b>The walk, retrained on the play plant, gets sidestep left back but not right.</b> Without the march, three seeds of
    prec16's walk on the 11-11 roll-play fit recover sidestep left on 2 of 3 seeds and lose sidestep right on 3 of 3, and fall
    2 of 8 at loop gain x1.5 (prec16 on that plant: 8 of 8). So the march took side L and the plant takes side R.
    The same walk on the narrow inset sole (the robot's single-support window, #308) shifts its weight much more per step,
    which the robot needs, but loses both sidesteps on all three seeds. No student lifts the right foot 3 cm on the stride probe.</p>
    <p><b>The march:</b> the last two replicates kept their side (left-only and right-only). All 20 seeds that found a march
    are one-legged. Every march reward pays each foot on its own and they add up, so one good leg earns half. Tonight's arm
    pays only the weaker foot (the new --w-march-both term), on two plants; if it is one-legged again the march line parks.
    The third arm trains the walk with the firmware's stance trim in the loop, as the robot will run it. Nothing is a robot
    candidate. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1113}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·12 · night 22: the march stays one-legged on the play plant</span></p>
    <p><b>The new roll model did not bring up the second foot.</b> Last night's ten runs trained the march on the plant fitted to
    the 11-11 stepper session (play in the hip and ankle rolls beyond the encoders, different per side). All ten still march on
    one leg. The three arms that continued from the left-only parent (plain, a slower 0.5 Hz clock, a higher commanded lift)
    lift the left foot 4.6-6.6 cm on every step and never the right. The mirror loss, meant to make the policy treat both sides
    alike, made both of its seeds switch to the right foot instead. In single support the body leans 5-6 deg over the standing
    foot; the stepper's robot runs come level with a hip trim.</p>
    <p><b>A regression:</b> all ten lost both sidesteps (0.00-0.10 m where prec16 moves 0.47). And on the play plant the older
    walking policies (prec16, prec52) fall 8/8 at loop gain x1.5, where the play-trained ones hold. Nothing is a robot candidate.</p>
    <p><b>Tonight:</b> no new march experiment. The march / weight-transfer line has run four nights with no robot result
    behind it, so per the review rules it waits for your call (#137). Tonight retrains the walk (prec16, no march) on the play
    plant on three seeds, which says whether the plant or the march took the sidesteps, and runs the third seed of two of last
    night's arms. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1112}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·11 · night 21: the march finds one leg</span></p>
    <p><b>The march in place works, but only on one leg.</b> Five of the six march runs that follow the new march reference
    learned to lift a foot high, 5-9 cm on every one of its steps, with the centre of mass 0.53-0.76 of the way over the
    standing foot. The other foot stays down (at most 0.8 cm). The seed picks the side: two lift only the right foot, three
    only the left. Without the reference, or with the lift command alone, no run found the march at all. The reason it stops
    at one leg: every reward for lifting is paid only once that foot is already off the floor, so the side that never lifted
    gets no signal to start.</p>
    <p><b>Swaying the torso in the walking reference did not move the weight.</b> On the one-stride robot probe the shift
    is 0.20-0.39 (prec16 0.16-0.21, the bar 0.6), the same across 3 seeds, 2 sway sizes and 2 timings, so that line stops.
    The soft roll plant (<code>--roll-series-k</code>, now in every recipe): on these grade plants, 2 of its 3 seeds lost
    sidestep left and fell on the fast stride. Nothing is a robot candidate.</p>
    <p><b>Tonight:</b> the mirror loss, which makes the policy treat left and right the same way, so that a learned left lift
    also gives a right lift. Three arms of three seeds each: A adds it to prec59 (marches on the left only), B trains the march
    with it from prec16, and C, the control, gives prec59 the same 300M steps without it. <b>For you:</b> tonight is the third
    night of the weight-transfer line with no robot number behind it (see #137). The march itself is not filmed here; the clips
    show the same policies walking. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1111}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·10 · night 20: weight transfer, night 1</span></p>
    <p><b>On the robot (11-09), prec16 moved slowly but never lifted its right foot.</b> The hip roll moved only 4-8 deg,
    so the weight stayed between the feet. The loaded leg bent, the body yawed 46 deg and the rate guard tripped. In the sim
    the same policy keeps its centre of mass only 0.14-0.23 of the way toward the standing foot while the other foot is up.
    The new bar for a robot candidate: both feet lift at least 2 cm, and the centre of mass sits at least 0.6 of the way
    over the standing foot.</p>
    <p><b>Last night:</b> a reward for the centre of mass over the standing foot (four runs) moved it only to about
    0.35/0.25. The reason is the imitation reference the policies follow. For straight walking it holds the hip and ankle
    rolls at the standing pose, so the policy is paid to keep its weight in the middle, about 20x more than the new reward
    pays for shifting it. The loop-gain randomisation brings back the x1.5 stand margin but slows turning and sidestepping.
    prec37 lifts best (4.4/3.0 cm on the one-stride robot probe) and keeps the margin, but it does not shift its weight
    either. Nothing is a robot candidate.</p>
    <p><b>Tonight:</b> a new option, <code>--mimic-sway</code>, puts the shift into the reference. While walking, the torso
    moves 3.5 or 5 cm toward the standing foot (hip roll 6 or 9 deg, soles kept level), slightly ahead of the step. At
    0.75 Hz that is about what puts the support point on the standing foot. Six runs: two sizes on prec16, on prec37 (best
    lift), on prec43 (with the shift reward), a second seed and a no-lead control. Then the three runs left over from
    11-09. <b>Still open for you:</b> does the 3 cm clearance rule hold for the slow gait? Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1110}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·09 · night 19: the slow gait, night 3</span></p>
    <p><b>Eight more variations on the 0.75 Hz gait. Every one that changed how it walks cost the stand margin.</b>
    The x1.5 probe makes the policy's corrections around its own average 1.5x larger while it stands (the robot runs about 1.5x the sim's loop gain). prec16 and prec24 pass it
    (re-graded this morning, same code), but the
    higher swing target (prec26), the tighter swing reward (prec25), the 0.3 speed cost (prec31), the gentler heading
    term (prec30) and the mirror loss on the knee-bend policy (prec28) all fall on it. A second seed of prec24 (prec29)
    loses it as well, so prec24 had its margin by the draw. Every student still walks with 0 falls on the stride and
    robot probes and in all six directions (apart from back-walk falls on the one run that kept the margin).</p>
    <p><b>Gains to keep:</b> a 3.5 cm swing target gives the best clearance and the least yaw so far (median swing
    1.6 cm, +9 deg over five steps; prec16 1.2 cm, +38 deg). The 0.3 speed cost gives the slowest gait yet (30 % of walk
    ticks above 180 deg/s; prec16 52 %). Still no policy lifts every step 3 cm.</p>
    <p><b>Tonight:</b> the trainer already has a loop-gain randomisation that is the x1.5 probe itself. It tests that as a
    repair on the three policies that lost the margin (clearance, knee bend, speed), with a control on prec16. It also stacks the
    clearance levers (3.5 cm + tighter reward, 4.5 cm, 3.5 cm on the knee-bend policy) and adds a seed of prec26.
    <b>Still open for you:</b> does the 3 cm clearance rule hold for the slow gait? The deploy candidate is unchanged
    (prec16, branch deploy/prec16-f075, not flashed). Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1109}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·08 · night 18: the slow gait, night 2</span></p>
    <p><b>Eight variations on prec16, the 0.75 Hz reduced-speed gait.</b> Two kept prec16's record of 0 falls on every
    grade probe, in all six directions: a seed replicate, and <b>prec24, the knee-bend channel</b> (your "slight
    bend to the knee"). prec24 holds that record at crouch 0.9 as well as 1.0, at the same joint speed as prec16. It is
    the new lead. The mirror-symmetry loss (prec20) evens the knees (range 57/54 deg, was 67/47), but it moves the yaw
    drift instead of removing it.</p>
    <p><b>What lost something:</b> the firmware 180 deg/s cap (the left leg stops stepping, the third time the cap
    has failed), the 0.6 Hz clock (loses the x1.5 margin and the 0.3 m walk), a 0.4 speed cost (loses sidestep
    left), a 3 cm reference lift (loses the margin) and a strong heading term (loses the margin; turns overshoot).</p>
    <p><b>Every policy still shuffles</b> (median swing 1.1-1.8 cm). The cause looks like the reward: its swing-height
    term pays a 1 cm swing 73 % of the full reward for a 2.5 cm target, so lifting the foot earns little. Tonight's nine
    teachers test a tighter swing reward and a higher swing target with the joint-space reference unchanged, a mild
    clearance penalty, the mirror loss on the knee-bend policy, a gentler heading term, a 0.3 speed cost and two seed
    replicates. <b>Still open for you:</b> does the 3 cm clearance rule hold for the slow gait?
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1108}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·07 · night 17: precision at reduced speed</span></p>
    <p><b>Tom, after omni14_shp8's clean strides on the repaired robot:</b> "significant side to side movement of
    the feet with not as much forward motion as desired, but the servos are still moving very fast. Focus on the
    precision of movement with reduced speed." The flight records agree: knees at 281-299 deg/s and hip pitch at
    257-275, the servo top speed.</p>
    <p><b>The reference was the problem.</b> The imitation reference asked the knees for 475-940 deg/s against a
    ~222 deg/s servo ceiling, because a swing had to fit half a cycle of a fixed 1.5 Hz clock. So every policy ran
    its servos flat out. A firmware speed cap alone made the policy stand still. A lower lift or a 1.0 Hz clock
    alone did not change the speed.</p>
    <p><b>What worked:</b> a 0.75 Hz clock (new, per policy, through training, grader and firmware), a 2 cm lift
    and a soft joint-speed cost. <b>prec16</b> halves the mean knee speed (77/82 deg/s, was 164/178) and has 0
    falls on every grade probe, the robot-speed and delay-margin ones included, in all six directions.
    <b>But it shuffles:</b> its median swing peaks at 1.2 cm. Its knees still peak near 229 deg/s, it drifts
    ~29 deg of yaw per five steps, and its knees are asymmetric (91 vs 50 deg).</p>
    <p><b>Housekeeping:</b> the referee on main didn't know the new clock, so this morning's cards scored the slow
    policies at 1.5 Hz. The feature is now merged to main and the cards were re-refereed. <b>Tonight:</b> eight
    teachers on the prec16 line: a seed replicate, 0.6 Hz, a 180 deg/s cap, a mirror-symmetry loss, a stronger
    speed cost, a 3 cm lift, a heading term and the knee-bend channel.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1107}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·06 · night 16: the omni line, and why the robot trips</span></p>
    <p><b>The best policy yet still fell on the robot.</b> omni5_dqlag is the first student with all six
    directions and no falls on any probe at the robot's measured joint speed. On the robot it stood after one
    stride, then fell during the five-step run. So those probes are necessary, not sufficient.</p>
    <p><b>The stride command outlives the gait cycle.</b> stride1 ended at +700 ms, just past the stand phase,
    so the coasting clock ran a whole extra cycle under the stand command and the robot took a third swing.
    The sim's schedule ended exactly on the cycle and never saw this. Ending 20 or 40 ms late trips all 13
    students 8/8. A stride script that ends early is built, but not yet tested: the steps5 fall broke a leg
    link, so the robot is out of service until Tom's replacement is on.</p>
    <p><b>The sim's joints were too fast.</b> The robot peaks at hip 250 and knee 290 deg/s in all three flight
    records; the refit actuator reaches 360+. Only students trained on the robot's late joint velocity survive
    probes at the real speed. The delay margin is thin: the probes first reach the robot's body rate at 100 ms
    of joint-velocity lag, where omni5 starts to fall.</p>
    <p><b>Still open:</b> the robot's second swing yaws +42 deg, and the sim about +9. Replaying the robot's
    measured joints does produce that yaw, so the plant can make it, and on the first swing the floor's friction
    barely matters. <b>Tonight:</b> nine teachers on the robot's actuator: delay range, crouch, yaw kicks, a
    lower swing, a longer stop grace and a gentle hinge. Analysis: experiments/policy/yaw-gap/README.md.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1106}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·05 · night 15: the get-up as the firmware starts it; the walk through the robot-speed stride</span></p>
    <p><b>Get-up: the deploy candidate.</b> Episodes now start with the servo
    chain seeded at the lying pose, as the firmware does. The get-up loses
    nothing: w19k sweeps 48/48 across joint friction 0.05 – 0.5 and holds 16/16
    under 15 N shoves, on two seeds. Its noise-distilled (128, 128) student
    w19k_s128r24an3 also scores 48/48 and 16/16: the get-up candidate for a robot
    with arms. On the sole friction measured on 11-04 (μ 0.45, and 0.3 to be
    safe), every candidate still stands 16/16, so the get-up does not depend on
    the floor's grip. Tom's smoothness penalty bought no measurable smoothness
    here and cost power, so it is dropped. Tonight: the get-up through the
    firmware motion limiter, at 200 °/s with 3000 and 2000 °/s².</p>
    <p><b>Legs: through the robot-speed stride, not yet on the real floor.</b>
    walk21_fricact, trained on the refit actuator, gives the first student
    that takes the robot-speed first stride without tripping the flail guard
    (0/8). It also walks best: left steps 5/8 clear 3 cm. It still trips 8/8
    on a μ 0.4 floor, which is what the robot stands on. The motion limiter
    (#215) costs the walk. At 200 °/s and 3000 °/s² every walk → stop trips the
    guard. At the firmware default of 2000 °/s² the policy barely turns.
    The limited students do stand quietly. This morning's first cards graded
    the limiter runs without the limiter (the shared checkout could not
    update), so they were re-refereed on main. Tonight: the legs on the
    measured sole friction, without and with the limiter, plus a longer
    limiter run. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1105}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·04 · night 14: the get-up on the robot's actuator chain; the walk's first real step</span></p>
    <p><b>Get-up: the robot's servos and firmware shaper cost nothing.</b>
    Retrained on the measured fast STS3215 (w17k), the get-up sweeps 48/48
    across joint friction 0.05 – 0.5 and holds 16/16 under 15 N shoves, at least
    as well as on the old stand-in actuator. With the firmware's command
    shaper also in the loop (w18k), the scores are the same. The noise-distilled
    (128, 128) student replicates on a second teacher (47/48, 16/16) and on the
    fast-actuator teacher (47/48, 16/16). Doubling the distil noise does not
    lift the 30 N shoves (6/16). Today's fix: every episode used to start with
    the servo chain seeded at the standing pose, a yank the robot never makes.
    <code>--seed-chain-at-q</code> now seeds it at the lying pose, as the
    firmware does. Tonight: the shaper-chain student, the get-up on the
    faithful start (and its seed and student), then a smoothness penalty.</p>
    <p><b>Legs: walk18 stood on the robot, then fell on its first stride.</b>
    On 11-03 the robot stood 60 s under walk18_shp10sq_s128r24. Its first
    stride kicked the right leg so fast that the body spun −19° in 180 ms, and
    it fell. The sim's leg swings about 1.6× slower than the robot's. The robot
    session refit the hip and knee actuator from that swing (PR #214, merged
    today). On the refit actuator every student we have trips the flail guard
    8/8 at that stride. Last night's two walk18 continuations did not help:
    the 300M replicate lost the stand margin (1/8 at 1.5× loop gain, squeeze
    2.0 → 3.4°), so walk18's quiet stand looks like seed luck. The clearance
    penalty raised the share of 3 cm swings to 71 %, but the lowest steps stay
    at 1.3 cm. Tonight the legs train on the refit actuator, then add Tom's
    smoothness terms. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1104}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·03 · night 13: a deployable get-up student; the walk's margin and clearance</span></p>
    <p><b>Get-up: the firmware-sized network now matches the teacher.</b>
    Distilling w12k into the (128, 128) network with noise on the executed
    actions during the rollouts (DART) gives w12k_s128r24an3. It sweeps 48/48
    across joint friction 0.05 – 0.5 and holds 16/16 under 15 N shoves, better
    than its teacher (14/16) and far better than the stock student (4/16). The
    stock student never saw the states after a shove; the noise puts them in
    its data. A teacher-sized student also reaches 16/16, so capacity is
    another way to close the gap, but only the noise works at the deployable
    size. Training the small network directly with PPO stays at 7 – 9/16 under
    shoves, whether at (256, 256) or with less residual authority. That route
    stops here. Tonight: the noise recipe on a second teacher and at 0.6, and
    the get-up retrained on the robot's fast servos, then through the firmware
    command shaper.</p>
    <p><b>Legs: longer training lost the hardware margin; the low steps are the gate.</b>
    Last night's two 600M continuations of the shaper-trained recipe
    (walk19) walk as smoothly as walk18 and distil with no loss (teacher → student
    61 → 58 and 59 → 64/160). But on the fast measured actuator both students
    fall 8/8 at 1.5× loop gain (walk18_shp10sq_s128r24: 0/8), at every shaper pole
    from 8 to 20 Hz, and the stand squeeze rose from 2.0° to 3.3 – 5.1°.
    walk18_shp10sq_s128r24 stays the hardware candidate. Every walk_steps row
    is still 0/8: the lowest step peaks at 1.0 – 1.8 cm, against the 3 cm gate.
    The no-shaper fast-servo runs (walk17) trip the flail guard and are
    dropped. Tonight: walk18's 300M budget on a new seed, and the same with 3×
    the per-step clearance penalty. Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1103}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·02 · night 12: a small-net get-up, and a stand that survives the real actuator</span></p>
    <p><b>Get-up: the firmware-sized network can do it without distillation.</b>
    Trained directly with PPO at (128, 128), w13k_s1 passes 48/48 across joint
    friction 0.05 – 0.5. It learns as fast as the big network. The other seed
    (w13k) stands and then sinks from supine ph (31/48), and both small-net
    seeds lose more shoves than the big ones (7 – 8/16 at 15 N against
    12 – 15/16). The stock student of the deployable teacher w12k is much
    better than w9k's (44/48 against 32/48), but it keeps only 4/16 under
    shoves. Twice the distillation data made it worse. A big network from
    scratch (w14k) sweeps 48/48, so the old init is not needed. Tonight:
    action noise during distillation, a teacher-sized student, a (256, 256)
    PPO network, a third seed, and less residual authority for the small
    network.</p>
    <p><b>Legs: a stand policy with margin on the measured actuator; the walk is the open problem.</b>
    After 11-01's flail (the STS3215s have ~70 ms dead time), the
    actuator-randomised student walk16_act_s128r24 survives 1.5× loop gain,
    the pessimistic actuator fit and 100 ms dead time with 0/8 falls. It is
    the hardware-stand candidate. On that plant the walk does not come back:
    training falls stay at ~0.9 over 1.1B steps and foot peaks stay ≤ 1.2 cm.
    Tonight tests the cadence (commanded speed capped at 0.35 m/s) against
    the dead-time tails (40 – 100 ms DR narrowed to 60 – 80 ms). On the
    no-dead-time line, a (256, 256) student recovers 25 of the 42 seed-passes
    the (128, 128) student lost (62 vs 37/160; teacher 79). Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1102}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·11·01 · night 11: the deployable get-up + the student gate</span></p>
    <p><b>Get-up: it holds on everything the robot's firmware imposes.</b>
    Trained on the factory P32 gains the robot runs (w11k, w11k_s1: 46 and
    47/48), then with the encoder quantizer and targets clipped to the joint
    stops as well (w12k: 48/48 across joint friction 0.05 – 0.5, 14/16 under
    15 N shoves). Clipping at the stops cost nothing. w12k is the deployable
    get-up teacher. Its weak point is the next step. The first get-up distilled
    into the firmware-sized (128, 128) network loses 16 of 48 trials and 10 of
    16 under shoves. It sinks after standing at low friction and never stands
    from prone at high friction. Its fit error says it learned its training
    data but does not generalise. Tonight tests more distillation data, and
    also training the small network directly with PPO so there is no distil
    step (with a from-scratch control).</p>
    <p><b>Legs: a better teacher, and the student is still the gate.</b>
    walk14 (a second 400M on the fitted plant) passes 79/160 with walk_steps
    5/8 left and 3/8 right. The right-foot weakness is gone, and the stop step
    now clears 3 cm in 14 of 15 episodes. The failing step is now the first
    step from standing (8/16 below 3 cm). Its firmware-sized student passes
    37/160. 4× more training steps or 4× more data per round did not help the
    students. Tonight brackets network size (256, 256) and the teacher's own
    size, to tell capacity from the distil recipe. Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1101}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·31 · night 10: get-up + the deployable legs</span></p>
    <p><b>Get-up: it stands on the robot's own STS3215 knees, so no STS3250 knees are needed.</b>
    Every get-up before night 10 trained with STS3250 knees, but the robot has
    STS3215 (#147). The best recipe, trained on the as-built servos, gives the
    same result on three runs (two seeds, plus one started from the best STS3250
    policy): 48/48 across joint friction 0.05 – 0.5 and 15 – 16/16 under 15 N
    shoves, the same as with STS3250 knees. The open-loop reference tipped back
    at friction 0.05; the trained policies hold that stand. Tonight the get-up
    trains on the gains the robot really runs (factory P32 on every leg servo),
    then with the rest of the deploy contract (encoder quantizer, targets within
    the stops). The first get-up distil into the firmware-sized network also
    runs tonight.</p>
    <p><b>Legs: the deployable teachers walk; their firmware-sized students are the gate.</b>
    The walk now trains on the plant fitted to the 10-30 flight-recorder stands,
    with the gains the ESP32 runs. The best teacher (walk13_fit_s1) passes 70/160,
    with walk_steps 4/8 on the left foot and 1/8 on the right. Every
    (128, 128) student loses 10 – 15 seed-passes to its teacher and draws about
    twice the power: 213 W at a plain stand, against the teacher's 80 W. The
    distil underfits: its error ends 6 – 12× higher than the v5 students' on the
    same recipe. Tonight tests 4× more SGD and 4× more data per round, continues
    the teacher from walk13_fit_s1 on two seeds, and distils every teacher.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1031}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·30 · night 9: get-up + the as-built legs</span></p>
    <p><b>Get-up: harder training shoves did not harden it further; tonight it trains on the robot's own knee servos.</b>
    Training at 30 N (w7k, two seeds) and 22 N (w8k) keeps the clean friction
    sweep (48/48 each) and 15 – 16/16 under 15 N shoves. The 30 N grade only goes
    from 4 to 5 and 6/16, and to 3/16 at 22 N. Half the face-down episodes are
    shoved off the 11 s roll and never stand. The time-indexed reference moves on
    without them, and a harder shove in training cannot teach a retry. The w5k
    recipe stays the get-up. New this morning: every get-up so far trains with
    STS3250 knees, but the robot has STS3215 (#147). With the robot's servos, the
    analytic reference stands open loop in 144 of 216 robustness conditions:
    every one at friction 0.35 and 0.5. At 0.05 it rises to 0.39 m and then tips
    back during the final straightening. Tonight's three get-up jobs train the
    w5k recipe on the as-built servos.</p>
    <p><b>Legs: the closing step after "stop" now clears 3 cm; the first step is the gate.</b>
    Keeping the walk shaping on for 0.4 s after a stop (walk9, #164) lifted the
    closing step: it clears 3 cm in 12 and 10 of 16 episodes on two seeds, against
    5 before. Seven reward variables had not moved it. walk_steps passes 5/16 on
    both seeds, the best of the line. Now the first step fails (a ~2.5 cm lead step
    in 7 and 10 of 16), and the 1 m line drifts sideways (4/8, 1/8). Training on
    from the only two-sided balance policy (bal4) lost the right foot (1/8), so
    bal3_s1 stays the balance policy. Tonight: a third walk9 seed, and walk10 with
    the low-swing penalty doubled for the first step. Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1030}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·29 · night 8: get-up + the as-built legs</span></p>
    <p><b>Get-up: shoves in training plus the early termination after the stand hold it up under 15 N shoves.</b>
    w5k (15 N training shoves, termination kept on after the stand, #163) sweeps
    48/48 over joint friction 0.05 – 0.5 on two seeds. Under 15 N shoves it stands
    14/16 and 16/16, against 7 and 13/16 with shoves alone and 12 and 8/16 with
    neither. The termination without shoves (w6k) also sweeps 48/48, but holds
    only 11/16 under shoves. At 30 N it is 4/16. Most misses are shoved off the
    prone roll and never stand (11 of 16 prone episodes). Tonight trains at 30
    and 22 N.</p>
    <p><b>Legs: balance on both feet is one seed in three; the closing step is unmoved.</b>
    A third balance seed (bal3_s2) holds the left foot 6/8 and the right 0/8, so
    bal3_s1 stays the only policy that passes on both feet. Tonight trains on from
    it (bal4). Holding the gait clock at a stand (walk8) left the closing step after
    "stop" at ~0.9 cm, the seventh variable that has not moved it. At a stand the
    reward pays double support and turns the step shaping off, so a quick low
    shuffle is the cheapest way to close the stance. #164 keeps the walk shaping
    on for 0.4 s after a stop (<code>--stop-grace-s</code>); walk9 and a replicate
    train with it tonight. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1029}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·28 · night 7: get-up + the as-built legs</span></p>
    <p><b>The as-built legs balance on either foot.</b> A second seed of the
    balance recipe (bal3_s1) holds the left foot up 7/8 and the right 8/8, with
    the lifted foot clear 98 – 99 % of the time. It is the first policy to pass
    one-leg balance on both feet; the first seed (bal3) was 2/8 each. Walking:
    charging joint motion at a plain stand (<code>--w-still</code> 0.1, 0.3) left
    the closing step after "stop" at a 0.6 – 0.7 cm shuffle, the sixth variable
    that has not moved it. Tonight: a third balance seed, and the walker with its
    gait clock held at a stand (<code>--clock-freeze-stand</code>), since the
    shuffle starts when the still-running clock swings the trailing foot.</p>
    <p><b>Get-up: training with shoves did not help. The shoves win after the stand, not during the rise.</b>
    Trained with 15 N shoves, w4k stands 7/16 under them and its seed 13/16 (no
    training pushes: 12 and 8/16). Per seed, nearly every miss stands first, then
    settles 3 – 7 s later into a ~0.27 m crouch and stays there. The early
    termination only runs before the stand, so the crouch was never ended in
    training and still earned part of the tracking reward. #163 keeps the
    termination on after the stand; tonight trains it with and without
    shoves. Residual 0.075 swept 48/48 again on a second seed.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1028}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·27 · night 6: get-up + the as-built legs</span></p>
    <p><b>The get-up recipe holds over three seeds, and residual 0.075 sweeps clean. Harder shoves still knock it over.</b>
    The residual 0.15 recipe scores 47, 47 and 43/48 over joint friction 0.05 /
    0.35 / 0.5 on three seeds (the old 0.3 recipe: 46, 14, 24). Halving the
    correction again to 0.075 (w3k) passes all 48. The referee's standard shoves
    (5 N, 1 % of ticks) do not separate these policies; graded with harder ones,
    at 15 N on 2 % of ticks they stand 8 – 12 of 16, and at 30 N 1 – 2 of 16. No
    get-up run has trained with pushes since the campaign began. Tonight: w2k's
    recipe trained with 15 N shoves (w4k, plus a seed), and a second seed of
    w3k.</p>
    <p><b>The as-built legs: balance is now two-sided; the stop step has not moved.</b>
    Started from the walker instead of from scratch, bal3 holds a foot up for
    about 8.6 s of 10 on either side (bal2's right side: 0/8). It still scores
    only 2/8 each, failing on brief touchdowns, and it stands at 64 W (bal2
    188 W). The closing step after "stop" stays at 0.7 – 1.5 cm whatever we
    change: twice the start/stop transitions (walk5) and a new seed (walk3_s1)
    both left it there. Tonight: a charge on joint motion at a plain stand
    (<code>--w-still</code> 0.1 and 0.3) and a seed of bal3.
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1027}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·26 · night 5: get-up + the as-built legs</span></p>
    <p><b>Less authority, better get-up: w2k scores 47/48 over joint friction and stays standing.</b>
    w2k is w0k's recipe with the policy's correction around the reference
    halved (residual 0.3 → 0.15). From the back and from face-down it scores
    8/8 and 7/8 at friction 0.05, and 8/8 for both at 0.35 and at 0.5, ending
    upright at 0.39 m in every seed. w0k's own 46/48 turned out to be the lucky
    seed: its replicates score 14/48 and 24/48, standing and then sinking onto a
    seat. Friction randomisation lost for the third time (w1k 24/48) and is
    dropped. Tonight: two more seeds of w2k to see whether the spread narrows,
    and residual 0.075 (w3k).</p>
    <p><b>The as-built legs: the first step got higher, the stop step did not.</b>
    With the per-step penalty, walk3 is the best walker on this plant (77/160;
    line 8/8, square 8/8, gait asymmetry 9 %), but it passes "every step ≥ 3 cm"
    only 2/8 and 0/8. Logged per step: the first step rose (median 1.6 → 2.6 cm),
    the steady steps all clear 3 cm, and the closing step after "stop" stays at
    ~1.5 cm, the same at weight 5 and 15. Tonight: twice as many start/stop
    transitions in training (walk5), and a seed replicate of walk3. Balance with
    the mirror-symmetry loss halves the falls (49 → 24 %) but still stands on
    one foot only one way round, though the loss was active and the plant
    mirrors; tonight starts it from the walker instead of from scratch (bal3).
    Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1026}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·25 · night 4: get-up + the as-built legs</span></p>
    <p><b>The fixed crouch works: w0k gets up 46/48 over joint friction, better than its reference alone.</b>
    Trained on the centred crouch hold (<code>prone_ikc</code>), w0k has no
    crouch tip-back left. From face-down and from the back it scores 7/8 at
    friction 0.05, 8/8 at 0.35 and 8/8 at 0.5: 46/48, above the reference
    replayed with no policy (43/48) and v0k's 23/48. It is the first policy
    trained with hold that adds something over its reference. Its seed
    replicate (seed 101) stands upright too, then tips back to 0.29 m 1 – 3 s
    later in every back-start seed (14/48), so seed variance on this recipe
    is still large. Tonight: friction DR (w1k), a smaller residual (w2k) and a
    third seed (w0k_s1).</p>
    <p><b>The as-built legs: one-sided balance, and two low steps per walk.</b>
    The first skills run on the legs-only plant holds the left foot up for
    10 s (7/8) but cannot stand on the left foot (balance_R 0/8). The plant is
    symmetric (CoM 0.25 mm off the centreline), so the policy is what is
    one-sided. Tonight adds the mirror-symmetry loss (bal2). The walkers walk
    (line 8/8, square 8/8) but fail the "every step ≥ 3 cm" check 0/8. Logged
    per step, every steady step clears 3 cm (5 – 8 cm with the raised swing
    targets), and every short step is the first one after "walk" (0.4 – 2.5 cm)
    or the stop step (0.1 – 2 cm). The new <code>--w-low-swing</code> (PR
    #153) charges each step its shortfall below 3 cm under any command; walk3
    and walk4 bracket its weight (5, 15). Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1025}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·24 · get-up campaign night 3</span></p>
    <p><b>The policies fail where the reference is weakest: the crouch hold. The fixed reference trains tonight.</b>
    Night 3 trained with the hand-over removed (<code>--rise-ref-hold</code>).
    That fixed the drift (MJX keeps the latch to the end), but no run passes
    7/8 on both starts. Over joint friction 0.05 / 0.35 / 0.5 they score
    19 – 31/48 (v1k_s1 best), and fine-tuning u0k with hold lost its 46/48.
    Every failing seed does the same thing: it sits in the crouch after the
    seat push, then tips back onto the seat as the hands leave the floor. At
    that moment the centre of mass is 48 mm behind the middle of the soles.
    The reference alone, replayed through the referee with no policy, scores
    <b>41/48, better than every policy trained on it</b>.</p>
    <p>The new reference <code>getup_ref_v6ar_prone_ikc.npz</code> keeps the
    hands down and the ankle at −35° through the crouch, with the same timing.
    Replayed, it scores 43/48 with no crouch failures left (the 0.05 misses
    fall after straightening, which a policy must catch). It also stands 216/216
    on the open-loop robustness grid. Night 4 retrains v0k's and v1k's recipes on it,
    with seed replicates and a smaller residual (0.15). From now on a policy
    is compared against its reference's replay (<code>eval_precision.py
    --ref-replay</code>, PR #142). Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1024}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·23 · get-up campaign night 2</span></p>
    <p><b>Every retrain stood up and then fell. The cause was the hand-over, not the policies.</b>
    Night 2 trained t3k further, with and without joint-friction DR. Every run
    scored 0 – 1/8 (u2k 5/8 from the back only). All of them get up and then
    fall, or park crouched at 0.29 m. The cause: at the held stand the env
    switched the action map (a residual around the reference became the full
    joint range around the default pose) and stopped paying the reference
    tracking. The same output then means a different target, and staying
    up stops paying, so longer training drifts away from it. Graded with the
    hand-over removed and no retraining, <b>robot_getup_u0k gets up 46/48</b>
    from face-down and from the back at joint friction 0.05, 0.35 and 0.5.
    That is the most friction-robust get-up so far (t3k at 0.05: 2/8 and 6/8).</p>
    <p>Friction DR shows no effect yet: seed variance (u0k 46/48, its seed
    replicate 0/48) swamps it. Night 3 trains with <code>--rise-ref-hold</code>
    (PR #140): the control and DR arms again, a seed replicate, and a
    fine-tune of u0k. Ledger: docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1023}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·22 · get-up campaign night 1</span></p>
    <p><b>One policy gets up from face-down and from the back: 8/8 each, in sim.</b>
    The campaign (#137) builds open-loop references from kinematics and checks
    them over a 216-rollout robustness grid, then trains residual tracking on
    them at joint friction 0.35. On the feasible prone reference (searched
    roll + seat push + analytic CoM-centred rise), <b>robot_getup_t3k</b>
    gets up 8/8 from both face-down starts (the old reference: 3/8). Its
    roll ends lying on the back and the supine seat push follows, so started
    supine at that phase it gets up <b>8/8</b> too — the robot can pick the
    phase from the IMU. The supine line retrained at 0.35 (t1k, t2k) rises
    to standing and then falls within seconds (0 – 1/8); r5k, unretrained,
    still does 8/8 there.</p>
    <p>Not yet robust: at joint friction 0.05, t3k drops to 6/8 face-down and
    2/8 from the back (it stalls between the crouch and the rise). The real
    gearbox friction is unmeasured, so night 2 trains over 0.05 – 0.5
    (joint-friction DR) against a fixed-0.35 control. Ledger:
    docs/design-v6/getup-campaign-2026-10.md.</p>
    <div class="vidgrid">
    {fig_1022}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·12 · marathon day 4</span></p>
    <p><b>Fall recovery as a funnel: 15/16 from face-down in sim.</b>
    One long face-down policy was not reliable (p1k 6/8, the same recipe
    with other seeds 0/8; continuations parked in a hunched half-stand,
    pelvis 0.27 m, torso pitched ~50°). Root tracking (pelvis height +
    world-up in the torso frame) fixed the roll but not the rise. What
    works is chaining short skills: a <b>roll skill</b> (q1k, roll-only
    reference: face-down → settled on the back) → the <b>supine get-up</b>
    (r5k, 8/8) → the <b>walker</b> c8 takes over the stand at "recovered",
    with the held arms ramped to rest over 2 s. 16 seeds, hardware claim:
    face-down <b>15/16</b> standing at 52 s (16/16 roll, 16/16 stand),
    the same with both roll-skill training seeds (q1k, q2k);
    from the back 15/16 (r5k alone, held to 40 s: 11/16 -- the walker
    hand-over removes the post-stand falls).</p>
    <p>All of it needs <b>STS3250 knees</b> (4 × STS3250 in total, hip
    rolls + knees): the robot as built stalls in a crouch at 0.27 m.
    Walking: <b>c8 69/144</b>, falls 35 %, three quarters of swings clear
    3 cm. Next: side and random-fall starts, the funnel as a referee
    scenario, firmware reference playback. Details: #86.</p>
    <div class="vidgrid">
    {fig_1012}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·11 · marathon day 3</span></p>
    <p><b>The robot gets up from its back: 8/8 in sim.</b> Every learned
    get-up so far (g3 … g15k) was 0/8. The new policies are <b>residual</b>
    (<code>--rise-ref-residual</code>): the joint target is the recorded
    elbow-arm seat push at the current phase plus a small learned correction,
    so the policy starts from a script that already works. The other
    finding: the training pushes (5 N, ~16 per 32 s episode) stalled even
    the bare script mid-rise (1/16 recovered with them, 12/16 without), so
    training never saw a successful stand. Trained without pushes,
    <b>r2k passed 5/8 and its continuation r5k 8/8</b> under the referee's
    hardware claim, which keeps its pushes: up in 20.2 s, full height held
    to the end. Switching full pushes back on in training (r4k) undid it.</p>
    <p>All of this is with <b>STS3250 knees</b>. The robot as built (r1)
    now reaches standing too, but falls back; the same continuation recipe
    runs on it next (r2, r3). Joint stops now match the CAD envelope
    (hip roll ±55°, knee back 95°, hip pitch −120°, ankle ±40°, elbow
    −100/+10°). Walking unchanged (c5/c6 ≈ 62/144). Details: #86.</p>
    <div class="vidgrid">
    {fig_1011}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·10 · marathon days 1–2</span></p>
    <p><b>Walking gets good; the get-up is learned up to the last step.</b>
    Tom opened mira Friday 11:00 → Tuesday 07:00. On MuJoCo Warp (~115k env
    steps/s) the walking line went: a sharper swing-height kernel (a1) →
    1.2B steps (b1: two thirds of swings clear 3 cm) → backward/sidestep,
    0.5 m/s and turn emphasis (c2, 54/144) → continuations to <b>c5:
    62/144, falls 43 %, three quarters of swings clear 3 cm (median 3.9
    cm)</b>. Most remaining falls are scenarios it never trains (the
    skills, reversal, speeds above 0.5 m/s).</p>
    <p><b>Fall recovery</b> follows the decision record (two elbow arms).
    The open-loop seat push stands the committed plant up only with
    <b>STS3250 knees</b> (0/24 with the robot's set, 4/4 with them) -- a
    hardware question for Tom -- and even then only 4/8 under the referee's
    hardware-claim conditions. Policies now drive the arms
    (<code>--robot-arms</code>, full action map) and track the recorded
    seat push phase-indexed with DeepMimic RSI and early termination. They
    learned the sit-up, the arm brace and the push; the crouch → stand
    transition is the step still missing (the new referee scenario
    <code>recover_supine</code>: 0/8 so far). The env now models each
    servo's own stall/speed envelope (STS3250 vs STS3215). Details: #86.</p>
    <div class="vidgrid">
    {fig_1010}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·08 · training thread</span></p>
    <p><b>The first night on MuJoCo Warp: the feet start to lift.</b> Mira
    moved to MuJoCo 3.15 and its CUDA backend (<code>--mjx-impl warp</code>):
    the robot plant trains at about <b>131k env steps/s</b>, 35× the night
    before, so five 290M-step runs fit between 22:18 and 01:38 (the camera
    classifier paused meanwhile). All on the final plant (feet 23.5/60.5,
    silicone soles, CAD collision) with the 5 or 7 cm swing-lift reference.
    The share of swings that clear 3 cm went from 9 % (k2) to 20–31 %, the
    median swing peak from 1.4 to 2.2 cm -- better, still under 3. The
    kinematic start pays: the fine-tuned runs <b>l2</b> (16/144, stand 8/8)
    and <b>l4</b> (18/144, stand 8/8) beat the from-scratch control
    <b>c1</b> (10/144, stand 1/8). Lift 5 vs 7 cm is a wash: l2 lifts more
    and stays symmetric, l4 passes two more seeds and limps (asymmetry 35 %).
    Falls are still 74–92 %, and turns, sidesteps and the skills stay at 0.
    Scorecards and the full table: issue #86.</p>
    <div class="vidgrid">
    {fig_1008}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·07 afternoon · training thread</span></p>
    <p><b>A swing-lift reference, against its control.</b> Two runs on the
    Mac (<code>sim/mac_train.py</code>), 400.4M steps each, on the robot
    plant before the 23.5/60.5 mm foot outline landed. Same flags (w-mimic
    1.5, the <code>robot</code> stiffness preset, act-lag 2–12); the only
    difference is <code>--mimic-lift 0.05</code>, which makes the imitation
    reference lift the swing sole up to 5 cm, level.
    <b>robot_walk_c0_mac</b>, the control: <b>12/144</b>, falls 78%.
    <b>robot_walk_l0_mac</b>, with the lift: <b>21/144</b>, falls 78%. The
    gains are the 1 m line 3/8 → 5/8, pursuit 0/8 → 5/8, the 10 s stand
    4/8 → 7/8 (drift 26 → 14 cm), the rough line 2/8 → 3/8 and one square
    return; the push course goes 3/8 → 0/8. The feet still barely lift:
    swings that reach 3 cm go 15% → 20%, and the median swing peak 1.5 →
    1.9 cm, against the 5 cm reference. One training seed per arm, so a
    few passes either way are within what a second seed could change. Both
    are old-feet results, like k1 and k2 below.</p>
    <div class="vidgrid">
    {fig_1007b}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·10·07 · training thread</span></p>
    <p><b>The first walking policies on the robot plant.</b> One night on
    mira, after the v6 changes landed (6810 hip-yaw bearing, roll bay 5 mm
    lower, arms resting folded, STS3250 at the hip rolls, the
    <code>robot</code> stiffness preset). Tom's ask: start from a kinematic
    solution, optimize from there, and make sure a foot actually lifts.
    <b>robot_walk_k1</b> imitates the sole-level kinematic gait hard
    (w-mimic 4.0, 24.9M steps): 11/144, falls 76%, line 2/8.
    <b>robot_walk_k2</b> starts from it at the normal weight (w-mimic 1.5,
    21.0M steps, stopped at 07:00): <b>20/144</b>, falls 71%, the 1 m line
    6/8 with no falls, the push course 7/8, the 10 s stand 4/8. Turns,
    sidesteps, backward, returns and the skills are 0/8 for both. The
    from-scratch control (c0) waits for another night, so "does the
    kinematic start help" is still open. Foot clearance is not on the
    scorecard yet (the referee measures slip, not swing height); the clips
    are the evidence for now.</p>
    <p><b>The failure sweep</b> ran alongside on the CPU: 253,888 walks of
    the kinematic gait under random conditions, 10% clean. Falls follow
    joint play (46 → 92% across its range) and backlash (58 → 84%), and a
    small forward lean helps (84 → 64%). A swing foot that never leaves
    the floor is set by the commanded lift height (75 → 16%). The servo
    stiffness parameters barely move either rate.
    <code>sim/runs/failure_sweep/20261006_mira/summary.md</code>.</p>
    <div class="vidgrid">
    {fig_1007}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·13 · hardware thread</span></p>
    <p><b>The robot squats.</b> Three methods, three reps each, Tom
    spotting. First the <b>open-loop reference</b> over the tether — the
    level-foot family at its 40° ankle limit, then the ankle pinned and the
    knee taken to −90° and to its measured −95° limit with the hip leaning
    the torso ~10° forward. Every joint landed within 0.5° of command,
    loads stayed light, and Tom named the deepest one the target:
    <b>hip −65°, knee −95°, ankle −40°</b>. Then <b>v37knee_b</b>, the
    image flashed on Thursday, with joint beacons on for the first time:
    yaw pinch 38.6°, knees −1/−14° — the toe-in is the policy's own
    command, since the same calibration had just held six deep squats
    with the yaws at zero. Then the new one: <b>v41rsi_b</b> was distilled
    on the GPU under Tom's grant (lag column 24/144; the twin e-stopped
    the first try because the probe's swing guard was tuned for the toe-in
    wobble — opened to 2.5 rad it gave knees −63/−66°, pinch 2.4°), flashed
    at 11:20, stood 10 s with 3° of joint motion, and squatted 3/3: knees
    −57/−58°, hips −35/−50°, ankles −25/−21°, back to home every time.
    The gaps, measured: 7°/side of toe-in that the twin barely shows, the
    right hip folding 15° further than the left (twin symmetric), and
    depth −58° against the −95° target. Two rules from Tom now in the
    tools: <b>always release torque</b> — "zeroing the servos implies
    released torque" — so every link probe ends with the ESTOP latch and
    silence (<code>link/release.py</code>), and the swing guard runs at
    2.5 rad for squats. The sim reference moves to the target tonight
    (<code>--crouch-deep-ref -65,-95,-40</code>, FK depth ~5.9 cm, tested
    against MuJoCo with the torso leaning and the soles flat), with the
    hip-yaw penalty raised 3→10: v42deep and v42deepfast, both from
    v41rsi_b.</p>
    <p><b>Afternoon, and the incident.</b> The zeroing now takes up the
    hip-roll play (each hip out 5° and back, then torque released — Tom:
    "zeroing the servos implies released torque"); three more squats
    with it were identical to the morning's. Then two open-loop questions,
    both answered by sim and robot together and both answered no: a
    static one-foot balance by hip roll is unreachable (no ankle roll —
    the planted foot pins the pelvis, the feet slide before the centre of
    mass moves, and a lifted leg just tips the body onto itself: sim
    sweep finds no window before the sideways fall, six bench runs agree),
    and a single step from rest is a prop, not a stride (Tom's words; the
    sim's 3 mm for 200 ms). The rock-then-step that a stride needs was
    built in the sim (a 10–14° hip-roll rock at 0.6–0.8 s sways the torso
    13–35° and lifts the feet 1–3 cm, the step timing still unsolved), and
    then I ran the rock alone on the robot, on the table, right after
    building it, on the strength of "confirm on the hardware" — <b>the
    robot fell off the table and broke its hip roll joints</b>. The sim
    had shown the same family falling at neighbouring parameters; a
    tilt-abort that reads between poses cannot catch a dynamic fall; and
    the table edge turned a fall into breakage. Robot out of service until
    Tom repairs it. The rule from it: a dynamic or new-class motion gets
    an explicit go per attempt, on the floor, with a stated sim margin.</p>
    <div class="grid2" style="margin-top:14px">
    {fig_0913hw}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·13 · training thread</span></p>
    <p><b>Reference-state initialization did it: the line's first real
    squat, measured per leg.</b> Two runs last night, both under the
    measured 2 Hz servo. <b>v41rsi</b> (a quarter of env slots start
    each episode already in the squat): teacher SIL 51/144 with
    squat_reps <b>8/8</b> for the first time in the line, rhythm
    93% / CV 0.10, student lag <b>33/144</b>; twin crouch1 knee bend
    −20.6° (v40sit: −2.8°) but yaw pinch +13.3° and, per leg at 0.7,
    knees only −11/−24 with a +17° forward lean — a third of the way
    down, lopsided. <b>v41rsi_b</b> (same recipe, warm-continued) is the
    one: at crouch 0.7 on the walker plant under lag, hip −54/−57,
    <b>knee −71/−72</b>, ankle −25/−24, torso pitch +8°, hip drop
    <b>3.8 of the feasible 4.0 cm</b>, both soles flat, yaw −2.7/+3.1,
    4/4 two-rep runs at 5 s holds with a clean return to standing. That
    is a forward-lean squat rather than the bench's level-foot family
    (its ankle stays at −25° where the family asks −39°), and it is the
    first policy in this project that actually sits down. The price:
    walking falls 44→50% SIL, stride CV 0.10→0.20, overall 51→37 while
    training reward rose 637→784 — a skill trade, not a free lunch, so
    the same-recipe continuation I had parked as a spare is deleted.
    Two measured caveats. The referee's squat_reps still reads
    <b>0/8</b> for v41rsi_b (depth error 1.0 cm, but it falls 8/8): the
    scenario cycles 1.5 s holds, and the env resamples commands every
    2.5–4.5 s, so that cadence was never trained — exposed today as
    <code>--cmd-resample-s</code>. And v41rsi_b's distill/lag/twin
    chain did not run (the 05:00 start cutoff), so its student and twin
    numbers — the gate itself — land tonight, first in the queue. Then
    two one-knob hops from v41rsi_b: <b>v42hold</b> (RSI mix 0.25→0.10:
    consolidate walking, keep the squat) and <b>v42fast</b> (RSI 0.25 +
    command resample 1.0–4.5 s so the referee's rep cadence is
    in-distribution). Gate unchanged: twin knee ≥ 60° at 0.7, pinch
    &lt; 3°, walking ≥ 80%, lag ≥ 30. Robot stays on v37knee_b_s128r24
    until a student clears it.</p>
    <div class="grid2" style="margin-top:14px">
    {fig_0913}
    </div>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·12 · training thread</span></p>
    <p><b>Three squat hops in 20 hours, all measured to the bone — and
    the cause was never the reward.</b> Tom asked for an explicit squat
    example rather than an RL-discovered one. What exists: the bench's
    level-foot family (hip −θ, knee −2θ, ankle −θ), verified in MuJoCo
    to keep soles and torso level and drop the hip by (thigh+shank)
    (1−cos θ); nothing in training had it, and the crouch channel's
    cmd × nominal height asked 9.7 cm at 0.7 where these 9+9 cm legs
    give ~4 cm at the ankle limit — the referee's squat scenario was
    physically unpassable. Built <code>--crouch-pose-ref</code> (the
    family becomes the mimic reference under a crouch command; every
    height target uses the feasible depth; the referee expects the env's
    own target). Then three runs, all under the measured servo:
    <b>v38squat</b> (penalty terms only): knees the wrong way, torso up,
    walking 0%. <b>v39pose</b> (reference only): knee +0.2°, torso up,
    walking 43%, student 17/144, twin yaw pinch 14°. Root cause, two
    parts, both measured: the env puts a per-episode stance draw on
    <i>every</i> episode, so "crouch commanded" fired while walking and
    the squat reference was added to the gait; and the mimic kernel
    (σ² 0.72) pays 5×10⁻⁵/step for standing tall at crouch 0.8 — no
    gradient toward the example. <b>v40sit</b> (squat terms gated on a
    <i>stationary</i> crouch + a dense L1 pull): walking back to 65%,
    but still knee −5°, torso +0.8 cm. So the last suspects were
    measured out one by one: the reward holding poses from standing to
    the squat is monotone at both depths with no term forming a barrier
    in ablation; the fall line and the standing flag clear the squat
    height; and the reference squat driven <b>open-loop through the
    plant under 2 Hz lag + 85 ms dead time holds 4/4</b> (−4.1 cm, knee
    −79°, up_z 1.00). The plant can, the reward wants it, the
    warm-started policy never explores the descent. Tonight's hop is
    the textbook answer to exactly that: <b>reference-state
    initialization</b> — a quarter of env slots start each episode
    already in the squat under a stationary crouch command (the command
    resamples later, so the rise is practiced), the same mechanism the
    get-up work uses for fallen starts. v41rsi runs after v40sit's
    distill/twin chain. Two confessions for the record: my probes
    carried a spurious 2 cm foot-height command since 08·17 (fixed;
    every earlier absolute probe number is void, scorecards unaffected),
    and a queue edit under the live runner launched a default-recipe run
    that wasted 2½ GPU-hours — the runner now refuses a vanished or
    empty job.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·11 · training thread</span></p>
    <p><b>A/B round 2: the knee-only gate is what makes the crouch real —
    and the line's rhythm is back at the bar.</b> Both arms warm-continued
    30M under the measured servo. <b>v37knee_b</b>: 32/144, falls 14%,
    rhythm <b>99% / CV 0.10</b> (up from 97%/0.16 — the v33home standard,
    for the first time since hop 3), crouch 0.8 → knees −5.7°, <b>torso
    −3.8 cm</b>, return error −0.6°. Control <b>v34crouch_c</b>: 32/144,
    falls 16%, rhythm 98%/0.10, knees −5.8° but torso only <b>−1.5 cm</b>
    — the plain continuation eventually bends its knees too, but the
    height doesn't follow (ankles absorb it), which is the mimic term's
    straight-leg charge still doing its work. Same score, same cadence,
    one real crouch: the gate earns its place. Students: v37knee_b 33
    (falls 12%, the line's lowest); the control's distill was cut by the
    07:00 stop and runs first tonight. Not decay — rhythm and crouch both
    improved from round 1 while the score moved within seed noise
    (37→32) — so the referee's proposal for <b>hop 6 is the v37knee
    line</b>, and the call is Tom's. Honest accounting: every hop since
    v34crouch has traded scenario score for the crouch capability
    (student 41 → ~32) — the line now stands, walks in rhythm and
    crouches under the measured servo, and steers worse than it did.
    Tonight continues the line (v37knee_c, then a _d backstop) with the
    queue kept two jobs deeper than the night, after yesterday's
    suspension idled the GPU four hours.</p>
    <p><b>Evening — on the robot, and two corrections to the morning.</b>
    Tom's "test the latest": v37knee_b_s128r24 flashed (d334a9b — also the
    first image carrying the GaitClock speed-clock scaling; the 09·07
    v33home image had none). Stand: the steadiest on record (joint p-p
    0.29°, torso pitch p-p 0.17°). The crouch script: <b>the toes turned
    in and the robot did not lower</b> — Tom saw it, I had reported a
    descent from three unmeasured frames and was wrong. The SIL twin
    (firmware stack, deployed weights, measured lag + dead time) driven by
    a new instrumented probe (<code>link/crouch_probe.py</code>, pose
    beacons + guards) reproduces the robot exactly: hold 0.7 → hip yaw
    <b>L −7.4° / R +7.6°</b> (both hinges axis 0 0 1 = symmetric toe-in),
    knees −5.5°, right yaw stuck +7.9° after. Not a servo mix-up: the
    policy commands it. The line's learned "crouch" is a yaw pinch with a
    token knee bend. Second correction: my job-tmp walker-plant probes had
    commanded a 2 cm foot-height channel since 08·17 (an MJX test-fixture
    value; the referee uses 0) — every absolute probe number in these
    cards (rhythm %, stride CV, crouch cm, lift cm) is void; scorecards
    were never affected. Re-measured with the fix: v27full_d 95%/0.15,
    v33home 93%/0.11, v34crouch_c 88%/0.22, v34crouch 86%/0.12, v36swing
    79%/0.32, <b>v37knee_b 74%/0.21</b>, v35mimic 65%/0.13. The morning's
    hop-6 proposal is withdrawn: score tie, worse rhythm, fake crouch. The
    recipe gap is real and specific — nothing pins hip yaw during a
    crouch and the height kernel is satisfiable by nothing — and the hop
    that fixes it is Tom's call. Robot left torque-released.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·10 · training thread</span></p>
    <p><b>The swing hop does not settle with time — stop continuing it.</b>
    Two more nights of the v36swing recipe (v36swing_b +30M, v36swing_c
    +40M, cut at 07:00) under the measured servo: lag score <b>27 → 16 →
    15/144</b>, PPO reward flat at ~440 throughout, rhythm swinging
    96%/0.15 → 82%/CV 0.41 → 97%/0.19, gait asym climbing 28 → 21 →
    <b>38%</b>, students 25 → 18. Flat reward with falling behavior is
    the decay signature this log has met four times before, and the
    08·19 "time-in-recipe recovers it" rule does not apply: the
    continuation is not re-learning timing around a new geometry, it is
    oscillating between two gaits (one leg lifting as asked, the other
    not — that is what asym 38% says). Referee verdict on hop 5: the
    swing-height kernel and crossing guard as sized fight the cadence
    machinery rather than sit inside it; more steps make it worse, so
    the next move is recipe, not budget — and the twin's swing metrics
    (the robot session's gate) should say whether the foot-lift was
    even bought. For the line's own record, the best gate-passing
    member is still v34crouch (99%/0.08 rhythm, student 41/144, the
    only hop since v33home that lost nothing). Tonight the safety-net
    rule applies literally — a plain same-recipe continuation of that
    best gate candidate, v34crouch_b, plus its distill — queued with a
    WHY note, and the robot session or Tom can replace it before 20:00.
    It is a continuation, not a hop; choosing the line's next hop stays
    theirs.</p>
    <p><b>Evening — Tom's "keep working using the sim" turned the day into
    an A/B, and the knee-only gate won it.</b> Built
    <code>--mimic-crouch-gate-knee</code> (82e1da3: during a crouch zero
    only the knee + ankle components of the mimic kernel, keep the hip
    swing/phase components paying) and ran it against the plain
    continuation, both warm from v34crouch, 30M each, under the measured
    servo: <b>v37knee 37/144</b>, falls 14%, rhythm <b>97% / CV 0.16</b>,
    asym 19%, crouch 0.8 → knees −5.0° / height −3.6 cm with a clean
    return (−0.3°), swing peak 1.9 cm — vs control <b>v34crouch_b
    34/144</b>, falls 25%, rhythm <b>89% / CV 0.26</b>, asym 28%, crouch
    −3.4° / −1.2 cm, swing 1.0 cm. Every axis, and the one that matters
    most: the knee-only gate keeps the cadence the whole-term gate
    (v35mimic, 93%/0.15) and even the plain continuation lost, while
    matching v35mimic's crouch response. Students tied (31 vs 32) — r24
    distillation noise, not signal. The lift probe also settled the
    swing question: hop 5 bought little height (1.9→2.3 cm, gate 3 cm)
    and made lateral separation worse (6.1→4.7→4.3 cm, gate 5.5) — the
    crossing guard at 6 cm sits 1 mm above the stance and never fires.
    Round 2 of the A/B runs tonight (v37knee_b vs v34crouch_c, same
    recipes); if v37knee_b holds, v37knee is the proposed hop 6 for
    Tom's read. Also: the GPU idled 18:08–22:00 — this session was
    suspended again and the queue was not deep enough; from now on the
    queue is kept two jobs deeper than the night needs.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·09 · training thread</span></p>
    <p><b>v36swing under the measured servo: rhythm partly recovered,
    scenarios not yet; and a night lost to an idle GPU.</b> Tom's steer
    (foot lift + feet apart) became hop 5 — v36swing, warm from
    v35mimic with the swing-height kernel and foot-crossing guard the
    robot session sized from the twin's 1 cm shuffle. In the 2 Hz lag
    column it scores <b>27/144</b> (v35mimic 29), falls 38% (24),
    wobble 0.45, 2.7 W; the rhythm probe reads <b>96% alternation /
    stride CV 0.15</b> — alternation back up from v35mimic's 93%, period
    regularity unchanged, still short of the v33home/v34crouch bar
    (99%/0.08). stand_off recovered 5/8 (from 2/8), stand_10s 8/8 at
    1.1 cm, gait asym 28% (the highest of the line — the two feet are
    now being asked to do different things mid-swing). Its student:
    25/144. The hop's own gate (swing-foot peak and lateral separation
    on the twin's forward pulse) is the robot session's measurement,
    not this column's; on the referee side the verdict is "not worse
    in rhythm, slightly worse in scenarios, better standing" — the
    signature of a shaping term that has changed the gait's geometry
    before the policy has re-learned the timing around it, which the
    08·19 lesson says a plain continuation usually settles. That is
    what is queued: <b>v36swing_b</b>, same recipe, 30M, plus its
    distill with a chained lag referee. Two housekeeping notes. The GPU
    sat idle from 00:00 to 07:00 last night: the queue emptied after
    68/69 and my 21:22 safety check never fired — this session was
    suspended and both cron prompts arrived stacked at 09:47 — so the
    morning round now queues the night's fallback itself instead of
    trusting the evening check. And the firmware speed-clock threading
    has landed (5609c27, obs::GaitClock mirrors env_mjx's law), which
    removes the last deploy blocker from the speed-clock policies; the
    one-line roadmap still governs what gets flashed.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·08 · training thread</span></p>
    <p><b>The rhythm audit of the two hops: crouch was free, the mimic
    gate was not.</b> Filling in what the overnight gate cards measure
    obliquely — cadence under the measured servo. <b>v34crouch kept the
    v33home bar exactly</b> (99% alternation, stride CV 0.08, n=118):
    raising the crouch command share cost nothing rhythmically. But
    <b>v35mimic paid for its knees with cadence</b> — 93%/CV 0.15
    (still second-best ever in the lag column, but a real dent), which
    lines up with its stand_off 2/8 and 4.2° rest regressions: the
    mimic reference the hop gates off during crouch is evidently
    load-bearing for leg-swing <i>timing</i>, not just knee pose, and
    switching the whole term off whenever cmd[3] &lt; 0.97 removes the
    swing reference along with the straight-knee charge. So tonight's
    v35mimic_b continuation has TWO gates worth reading: their knee
    gate (≥15° at crouch 0.8) and whether rhythm recovers toward 99% —
    if the bend grows but cadence keeps eroding, the next hop is a
    NARROWER gate (zero only the knee components of the mimic
    reference during crouch, keep the swing/phase components paying)
    rather than more steps. Flagged on the kanban thread. Meanwhile the
    referee's fourth column keeps proving out: v34crouch's student at
    41/144 lag / falls 15% / wobble 0.40 is the line's best student
    yet, and last night's queue race (my held _b file launching a
    flagless default run — caught and killed by the robot session in
    under a minute) argues for the runner refusing to launch a job
    whose args line has vanished; noted for the next runner change.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·07 · training thread</span></p>
    <p><b>v33home walks with a metronome — under the measured servo.</b>
    The morning referee adds the rhythm verdict to the overnight gate
    card (below): in the 2 Hz lag column v33home scores 36/144 with the
    <b>calmest, most rhythmic gait ever recorded on the measured
    plant</b> — 99% step alternation, stride period 642 ± 49 ms
    (CV 0.08, n=114), wobble 0.44, 2.5 W. For scale, the previous
    lag-column rhythm best was v27full_d's 76%/CV 0.42, and numbers
    like these were only ever seen before on the instant-servo referee
    (v24clockv, 100%/0.09). The one-line lineage's declining PPO reward
    (548→509) with improving behavior is the <i>inverse</i> of the
    decay signature — the w_stand_home 8.0 reweighting rescaled the
    reward; judge the behavior. Division of labor is now crisp:
    <b>v33home owns naturalness</b> (rhythm, stillness, rest pose — the
    demo qualities), <b>v27full_d owns scenarios</b> (56/144 teacher /
    62 student, the shelf's best walker) as the donor line. The obvious
    donor transplant when Tom's hardware read picks the next hop:
    v33home's scenario gaps are steering/goal scenarios, which the
    08·19 lesson says time-in-recipe recovers on its own — so a plain
    same-recipe v33home_b continuation is the low-risk night, before
    reaching for recipe surgery. Recommended in the kanban thread;
    the 21:22 check queues it if Tom hasn't chosen otherwise.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·08 · overnight, Stage 2</span></p>
    <p><b>Why the robot never crouched, and the first student that does.</b>
    Two hops ran overnight on the single policy line. The planned one,
    <code>loco_v34crouch</code> (v33home with the crouch share of the
    command mix raised from 0.06 to 0.20, 30M), gave the best referee so
    far — 41/144, falls 15 %, stand_off 8/8 for the first time, tick-1
    halved to 0.072 — and still ignored a crouch command completely: a
    0.8 height command in the twin moved its knees 0.3°. The share was
    not the lever. The reason is in the environment code, not a guess:
    the joint-space gait mimic reference at zero velocity is the standing
    pose with straight knees whatever the crouch channel says, and it is
    weighted 1.5 with the knees weighted 4× on top, so it charged for the
    very knee bend the height kernel asked for. A new flag,
    <code>--mimic-crouch-gate</code>, switches the mimic term off while a
    crouch is commanded (76facf0). <code>loco_v35mimic</code> (v34crouch
    plus that one flag, 30M) is the first student in the line whose knees
    answer the command — about 5° with the ankles following and the torso
    dipping — but 5° is a token crouch against the 6 cm the command asks,
    and the hop cost the referee (29/144, falls 24 %, stand_off 2/8) and
    0.7° of rest. Neither is flashed; the robot keeps v33home. Tonight a
    plain 30M continuation of v35mimic separates time-in-recipe from a
    competing term (the pose regulariser toward the straight-knee default
    is the suspect). On the night-runner side: the training thread's
    continuation of v34crouch was held per its own rule, and moving a
    queue file while the runner slept made it launch a flagless default
    run, killed at once — a lesson now in memory. Data: hw_sessions/
    2026-09-08/v34crouch_offline_gate.md, v35mimic_offline_gate.md.</p>
    <p><b>Morning, on the bench: the policy's inputs are clean, and its
    step is a shuffle.</b> The tethered forward pulse with the observation
    dump ran twice and recovered twice; then Tom explained the tether also
    meant a bench supply for the servos, so the A/B became supply versus
    battery: supply 2/2, battery 2/5 today after 1/5 yesterday, and Tom
    called it — the battery is out, the outcome flips run to run with the
    leg that swings first and the joint play. The dump itself settled two
    things. Before the command the robot's 147 policy inputs match the
    twin's: velocities zero, gyro at the noise floor, torso level; the one
    hardware-only habit is a left hip yaw held 6° off home and growing
    after each step. And the firmware's gait clock ran at the fixed base
    frequency while every recipe since v32 scales it with commanded speed,
    +7 % at 0.4 m/s — a small gap, now closed in firmware (5609c27, host
    suite green, image built, not yet flashed). Tom's steer for the
    policy: keep the feet from binding and lift the foot by bending the
    knee. The twin, given a new per-tick foot log, put numbers on it: on
    the same pulse v33home and v35mimic lift the swing foot 0.7–1.0 cm
    against a 6 cm target, never past 2 cm, and stand with the soles 5.9 cm
    apart, 1.3 cm of daylight. Tonight's <code>loco_v36swing</code> is
    that lever: target 9 cm, kernel weight 3 and half the width, and a
    foot-separation guard set just above the stance. The hop after it is
    recovery from a stumble — the push gauntlet is 0/8 for every student
    in the line. Data: hw_sessions/2026-09-08/tethered_pulse_notes.md.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·07 · overnight, offline gate</span></p>
    <p><b>v32 is quieter and steps smaller, but it no longer rests at
    home.</b> The first hop of the single policy line,
    <code>loco_v32</code> (v31home plus the speed clock at ×1.25, 60M
    warm), trained 17:14–00:22 and distilled by 00:57. The teacher
    climbed the whole way (reward 470 → 562, episode length 148 → 170).
    The student's referee is a wash with v31home: 19/144 both, stand_10s
    8/8 at 1.7 cm drift, falls 25 % against 33 %, 2.6 W against 3.2 W.
    Tick-1 at home is the same 0.145 hip-roll transient v31home has. The
    twin rest is where it fails: after 6 s the left hip sits at yaw −4.0°
    and pitch +4.3° with the torso pitched <b>4.0° backward</b>, where
    v31home under the identical analysis rests within 2.1° and −2.2°.
    Adding the 80 ms dead time changes nothing (0.2°). The gait clock is
    frozen at a plain stand in this recipe, so the clock did not move the
    pose; the L1 home pull at weight 4 lost ground over the extra 60M
    steps to a term not yet identified. On Tom's recorded 1.15 s forward
    pulse, replayed into the twin with dead time, v32 steps with the
    right hip at −19° and the torso at 8° where v31home goes to −23° and
    15°; neither falls, v31home returns to home in 2 s, v32 settles 5.8°
    off it. Verdict: the rest-is-home gate is failed, the robot keeps
    v31home for the remaining Stage 1 arms, the v32 image is saved but
    not flashed. The rest of the night slot goes to the repair hop
    <code>loco_v33home</code>: v32 with the home pull doubled to 8, one
    change, 30M warm from v32. Data: hw_sessions/2026-09-07/
    v32_offline_gate.md, sim/runs/loco_v32_s128r24/scorecard_lag.md.</p>
    <p><b>06:30: the repair hop recovers the rest and doubles the
    referee.</b> <code>loco_v33home</code> (v32 with the home pull at 8,
    30M warm) waited until 02:13 for the GPU — the camera classifier was
    working through a backlog of driveway clips on the vision model — and
    its distill had to be run by hand at 05:50 because the runner refuses
    starts after 05:00; it finished at 06:22, inside the window. Student
    referee <b>34/144</b> against 19 for v31home and v32, falls 19 %,
    backward_1m and both sidesteps 8/8, stand_10s 8/8 at 1.6 cm; the
    squat row is still 0/8. Twin rest: 2.8° max (left knee), torso
    −2.0°, gyro RMS 0.002 — within a degree of v31home's 2.1° / −2.2°
    and v32's 4.3° / −4.0° regression is gone. Tick-1 is the same 0.15
    hip-roll transient all three share. On the recorded forward pulse it
    steps with the hip at −19° and the torso at 10°, calmer than v31home,
    never falls, and afterwards holds a 6° left-hip yaw — a heading
    twist, not a lean. Firmware built (host suite all green), saved, not
    flashed. Recommendation: flash v33home for the Stage 1 arms this
    morning with the v31home image as fallback. Data: hw_sessions/
    2026-09-07/v33home_offline_gate.md, sim/runs/loco_v33home_s128r24/.</p>
    <p><b>Afternoon: Stage 1 closed, the step is the problem.</b> Tom
    flashed the go: v33home went on at 09:20 and, on the pad on battery
    at full gain, stood still for 30 s — fixed point in 3 s, joint
    peak-to-peak 0.00° after, torso within 0.5°, rest within 4° on the
    joints the twin predicted. Tom: static arms are "fully working now",
    no more of them. Then the 1.15 s forward pulse, five runs: one
    recovery, four falls, all caught — one sideways with the feet bound
    together, three forward, the last from a synthetic stream at crouch
    1.0 that removed the yaw drift Tom's recording carried before the
    step. Every run showed the same excess over the twin: hip roll
    ±12–14° against ±5°, both hips flexing within 0.2 s of the command
    where the twin swings one leg 0.76 s later, torso pitch 24–30°
    against 11°. Twenty-four twin runs afterwards — play, backlash,
    weaker and slower servos, low voltage, no payload, extra payload,
    dead time to 8 ticks, eight seeds — and not one falls or swings its
    hips past 6°; weaker servos make the step smaller. The command bytes
    and the firmware code are the same on both, so the difference has to
    be in what the policy sees. The next drive is tethered with the
    observation dump running so the 147 floats can be compared tick by
    tick. New standing rule from Tom: RESET SERVOS a few seconds after
    every guard trip. Tonight: <code>loco_v34crouch</code>, the Stage 2
    hop (crouch share 0.06 → 0.20), independent of the fall. Data:
    hw_sessions/2026-09-07/arm_v33_full_pad_notes.md.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·06 · hardware thread</span></p>
    <p><b>It stood still.</b> The v30home student — rest-is-home plus the
    85 ms servo dead time measured on the bench the evening before — was
    flashed at 08:10 and armed on the pad at full gyro gain with Tom
    spotting. Within 3 s it settled into a fixed point and held it for the
    remaining 27 s: joint peak-to-peak 0.0° in every window, gyro RMS
    <b>0.002 roll / 0.020 pitch rad/s</b> where the previous day's pad
    arms on v29zero read 0.49 / 0.72, the policy's action constant to
    0.003 with the loop verifiably live (1352 ticks, beacon echo
    advancing). Tom: "fantastic!" The pose it chose is the one the sim
    twin predicted to within about 2° on every joint (knees +4.8 / −9.5°,
    right ankle −5.7°, left hip roll −3.2°) — the first time the twin has
    predicted the hardware stand. The reading is clean: the servo's dead
    time was the missing plant term, and with it in training the loop no
    longer rings on the real servo. What is left is the trained rest
    posture, a knee split that the reward prefers to home; that is a
    reward question, answered by tonight's <code>loco_v31home</code>
    (joint-space L1 home pull, weight 4). Stage 1 of the roadmap now
    needs four more pad arms, three on wood and five pushes on this
    student. Data: hw_sessions/2026-09-06/.</p>
    <p><b>Midday: rest is home, in the sim at least.</b> Tom drove v30home
    from the GUI: arming was fine, a forward click set off an oscillation
    it recovered from, and one earlier GUI arm had oscillated where mine
    had not — the GUI arms from wherever the last drive left the servos,
    my script goes to home first (hypothesis, not yet recorded). Tom's
    direction: randomise the starting foot position within the play
    limits. The sim already jittered starts by ±1.7°; that is now a flag
    (<code>--init-pose-deg</code>) at ±3°, and when set the served
    servo target starts at the jittered pose the way the firmware reseeds
    its shaper from measured joints. On Tom's daytime grant
    <code>loco_v31home</code> ran 08:49–12:25 (v30home + the joint-space
    L1 home pull at 4 + the 3° jitter, 30M warm from v30home). In the
    twin it <b>rests at home</b>: every joint within 2.1°, torso −2.2°,
    gyro RMS 0.002 — the first policy in this line to do so. The referee
    is mixed: 19/144 and stand_10s 8/8 as before, but stand_off 2/8 (the
    sim's torque-off stand from dead-straight knees sag-collapses, the
    very failure the old +0.10 rad knee bias was added for; the real
    robot stands released at zero, so this row is the backdrive model's
    opinion) and falls 33 % against v30home's 15 %, which is the cost of
    the pull under the randomisation and needs a hardware read before it
    is judged. Firmware built, not flashed; the robot keeps v30home with
    servos off. The runner was stopped after the grant's two jobs; tonight
    the training thread's v27full_d distill and v27full_e run first, then
    a 60M walking continuation of v31home.</p>
    <p><b>Afternoon: and on the robot too.</b> v31home flashed and armed
    on the pad at full gain with Tom spotting: fixed point in 3 s, joint
    peak-to-peak 0.0 for the remaining 27 s, gyro RMS 0.002 / 0.027, and
    the pose it holds is <b>home</b> — the largest joint 2.6° off (left
    hip roll), every other joint within 1.4°, all within 1° of what the
    twin predicted. Two days ago this line could not stand for seven
    seconds; the two plant facts that were missing were the servo's 85 ms
    dead time and a reward that actually preferred home. Stage 1, row 1:
    one of five pad arms passed.</p>
    <p><b>Late afternoon: the command stream, at last, and what a click
    really is.</b> Tom pointed the GUI's recorder at mira over SMB, so for
    the first time the exact frames he sent exist next to the robot's data.
    Two findings before any replay: the GUI's direction keys are
    <i>momentary</i> — a click is 100–150 ms of vx 0.4 then stand, a pulse
    no training episode contains — and the recording had zero telemetry
    rows in 575 s, so his laptop was not receiving beacons at all (and
    would not carry joints anyway unless Mirror is on). The GUI is
    otherwise fine; the crouch slider it sends is simply ignored by this
    line (squat_reps 0/8 throughout), partly because the stand-home and
    stand-zero gates I wrote treated a crouch command as a stand and
    pulled against it — fixed for tonight's run. Then
    <code>tools/replay_session.py</code>: the recorded stream replayed to
    the twin and to the robot, same frames, same times. The 0.1 s blip: a
    7° twitch in the twin, 9° on the robot, both quiet in two seconds. The
    1.15 s pulse: the twin steps with the hip at −23° and the torso at
    11.5° (16.7° once the twin carries the 80 ms servo dead time,
    <code>--act-delay-ticks 4</code>) and never falls; the robot steps at
    −28..−35° with the torso at 17..30° and fell twice in three. The dead
    time explains the robot's lean in the run it recovered from and not
    the falls, which leaves contact and mass — the Stage 0 measurements
    still open. On the tooling side the swing guard, written for the
    standing tests, stopped one perfectly good step (Tom: "look at the
    pose") and is now off for drive replays. Data: hw_sessions/2026-09-06/
    replay_*, the GUI file 2026-09-06T21-30-06Z-&lt;robot-ip&gt;.jsonl.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·05 · hardware thread</span></p>
    <p><b>v29zero fails the rest-is-home gate, and the reason is
    arithmetic.</b> Both overnight runs landed with their students:
    <code>loco_v29zero_s128r24</code> (stand_10s 8/8, stand_off 7/8,
    0.5 W standing, walking 21/144 under the measured servo) and the
    gyro-DR-only attribution run <code>loco_v28gyro_s128r24</code>
    (36/144, stand 8/8) — so the gyro DR costs about five seeds of the
    v27tilt_b student's 41 and the crouch mix cost the rest of
    v28crouch's 14. (The training-thread card above quotes 36 for the
    v29zero student; the file <code>scorecard_lag.md</code> in its run
    directory says 21 — 36 is the v28gyro student.) The Stage 1 offline
    check then failed: fed the robot's home observation the v29zero
    student asks for ankles −7° and a knee at +12° (max|a| 0.175 against
    a 0.05 gate), and the teacher asks the same (0.208), so this is the
    objective, not the distill. Run in the twin for 6 s it rests with the
    left ankle at −8.5°, hip pitches ±3.9°, yaws ±1.8°, torso pitched
    3.3° forward — but hip roll only ±1.1°: <b>the 7° adduction that bound
    the legs on the robot is gone.</b> What remains is a forward lean, and
    the model explains it exactly: at q=0 the plant's CoM sits 11.3 mm aft
    of the sole midpoint (the "26–28 mm" in the reward comments was the
    v21 policies' <i>stance</i>, not the zero pose), <code>w_stand_com</code>
    (σ 20 mm, weight 1.0) collects 0.27 more reward per step once the
    torso pitch centres it (−0.9 mm at the twin's pose), and
    <code>w_stand_zero 2.0</code> charges 0.02 per step for the actions
    that do it. The real robot stands released at zero, which bounds the
    real offset below the backdrive-friction figure (~16 mm) and says
    nothing about needing a lean. Fix drafted as <code>loco_v30home</code>
    (v29zero recipe, stand-CoM kernel off, stand-zero ×5, warm from
    v29zero, 30M ≈ 3.5 h) and parked in night/queue/held: tonight's slot
    is held by v27full_d from the training thread and the order is Tom's
    call. Firmware with the v29zero student is built and the host suite is
    green (225 checks), but it is not flashed; the robot keeps the v27
    build, torque released. The roadmap's Stage 1 gate gained a twin
    rest-pose criterion (every joint within 2° of home, torso within 1°),
    since tick-1 alone is a transient.</p>
    <p><b>Evening: three arms, one clamp, one number that was missing.</b>
    Tom flashed the v29zero student anyway to see whether killing the
    adduction alone would stop the legs binding. It did — <b>hip roll
    stayed within 1.5° in all three arms and the roll-over never
    appeared</b> — and the rest of the picture stayed exactly as the twin
    predicted, only louder: a fore-aft scissor (left hip +5..+8°, right
    −5..−9°, left ankle −8°, torso 3–5° forward) with 8–14° of pitch swing
    per 3 s that never decayed. On bare wood it stood 30 s and shuffled to
    the table edge (Tom pushed it back twice); on the grippy pad it fell
    <i>backward</i> at 23 s, the swing growing to 22° once the feet could
    no longer bleed energy by sliding; on the pad with the C2 shaper at
    4 Hz it stood 30 s, wandered off the pad and ended in a 20° burst.
    Gyro RMS was 0.42–0.49 roll / 0.72–0.75 pitch rad/s in every arm; the
    twin sits at 0.005. Surface and shaper change nothing, so the swing is
    the loop and the scissor is only its amplifier. Then the Stage 0 test
    the roadmap asked for: left foot clamped flat at the desk edge, right
    foot hanging, 200 ms minimum-jerk steps of 3°, 5°, 10° on the free
    hip, the loaded ankle and the stance hip, servo trace at 40 Hz. All 16
    traces say the same thing: <b>the STS3215 follows a target after
    ~85 ms of pure dead time</b> (68–106) plus a 30 ms lag, independent of
    amplitude and load, peak speeds far below the slew limit. The sim's
    actuator had 0–8 ms of latency and a 2–12 Hz three-stage lag — phase
    that always arrives with attenuation. A dead time is phase without
    attenuation: at 2 Hz the robot passes 0.94 of the command 82° late
    (0.88 at −116° through the 10 Hz shaper) while the sim's easy draw
    passes 0.96 at −31° and its hard draw 0.35 at −138°. No training
    episode ever contained the robot's combination, which is why every arm
    since 09-03 has been gain-limited through the gyro and why the
    half-gain trick stood. <code>env_mjx</code> gained a per-episode
    servo dead-time draw (<code>--act-delay-max</code>, 0–N ticks;
    <code>State.act_hist</code> serves the target from N ticks ago ahead
    of the lag cascade; tests green, semantics checked on the GPU). Tom's
    call for tonight: <code>loco_v30home</code> with BOTH fixes — stand-CoM
    kernel off, stand-zero ×5, dead time 0–5 ticks — ahead of the training
    thread's v27full_d, and start now. Runner started 16:56 on a fresh
    pull. Also learned the easy way: releasing torque never drops the
    robot, even on one clamped foot — gear friction holds (Tom: "please
    remember that"). Data: hw_sessions/2026-09-05/.</p>
    <p><b>Night: v30home lands, the lean is gone, a knee split takes its
    place.</b> 30.5M steps in 3.6 h (2400 sps on an otherwise idle GPU),
    distilled and refereed by 21:19: <b>19/144</b>, stand_10s 8/8 with
    1.0 cm drift, stand_off 7/8, falls 15 % — the lowest fall rate of any
    student — but walking is poor (line 0/8) and the training curve had
    not plateaued (reward 297 → 495 → 562 → 505). The offline gate still
    fails: tick-1 max|a| 0.136, and in the twin it rests level (torso
    −1.1°, gyro RMS 0.003) with the knees split +5.3° / −8.9° and the
    right ankle at −7.4°. The teacher rests the same way, so it is the
    objective. Two facts explain it: the stand-zero term is a mean of
    squared <i>actions</i>, and in the full action map a 10° knee is a
    0.11 action, so weight 10 charged 0.03 per step; and a direct
    step-for-step comparison shows the base reward paying about 0.5 per
    step <i>more</i> for the split than for home, from a term not yet
    identified. New term: <code>--w-stand-home</code>, an L1 pull of the
    served target onto home in radians, stand-gated — 1.17 per step at
    this split, verified against the analytic value on the GPU.
    <code>loco_v31home</code> (v30home recipe, stand-home 4, warm from
    v30home) is queued behind v27full_d for the 09-06 slot. The v30home
    firmware is built and saved, not flashed: tomorrow's first arm can
    still answer whether the dead-time DR damps the swing, posture aside.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·04 · morning · v28crouch student on the robot</span></p>
    <p><b>Overnight.</b> <code>loco_v28crouch</code> trained 18:17–01:25
    (60M steps, six evals, reward 574 → 673, peak 781) with the new
    per-episode <b>gyro observation gain 0.5–1.2 and 0–2 tick delay</b>,
    zero-offset 3° and backlash 0.5–1.5° in its config. Queue mishaps: the
    distill entry fired at launch (locale sort put <code>39b</code> before
    <code>39-</code>) and failed on a missing config; a peer session
    re-queued it correctly at 01:25 and re-added the parked v27full_b
    job, which the 07:00 stop killed. The student's <b>lag scorecard is a
    regression everywhere but standing</b>: stand_10s 8/8 (unchanged),
    stand_off 4/8 (was 8/8), line_1m 0/8 (was 4/8), overall 14/144 vs
    41/144 for v27tilt_b's student; squat_reps 0/8 either way, so the
    crouch itself did not appear. Two things changed at once, the gyro DR
    and the crouch mix; tonight's queue (44 <code>loco_v28gyro</code> +
    45 distill/referee) runs the gyro DR alone on the unchanged v27tilt_b
    recipe to attribute it.</p>
    <p><b>On the robot now:</b> <code>loco_v28crouch_s128r24</code>,
    flashed and verified (IMU back on the second <code>imu reinit</code>,
    bias/mount/scale from NVS, link 100/100 beacons). It is the only
    policy trained to tolerate a soft gyro, so a single spotted stand arm
    at full gyro gain is the cleanest test of last night's hypothesis
    that the fall loop is gain-limited through the rate term. The
    fallback for the current v27 student is <code>obsfreeze gain=0.5</code>,
    which stood 8 s last night. Found on the way: the golden obs vectors
    for a run trained with zero-offset DR carried a random ±3° draw
    (walker_env drew it with DR off); gated, regenerated, host tests
    green.</p>
    <p><b>Midday: it was never the IMU. The student's learned stance is
    the fault.</b> Six more spotted arms: v28 at full gain fell at 4.5 s,
    v28 at half gain toppled sideways at 3.5 s with the yaws splayed, v27
    at 0.75 damped its pitch swing but drifted into a 15°/13° hip-pitch
    scissor with 13° yaw splay and rolled over at 7 s; the same on bare
    varnished wood in 4 s; and armed <i>from the policy's own tick-1
    stance</i> (posed by hand: hips adducted 6.6°/7.0°, torso 13° forward
    where the sim settles at 3°) it fell in 3.4 s with the identical
    signature. Tom saw it directly: "it moves the right leg into the left,
    resulting in the two legs bound together." The offline check settles
    the origin: fed the robot's exact home observation, the policy's
    <b>first action adducts both hips</b> (−0.26 / +0.28 ≈ 7°); fed the
    sim's first observation it outputs the same, and swapping any single
    channel (q, dq, up, gyro, phase) changes nothing. The sim twin with the
    same policy holds all of it under 6°, because its floor lets the legs
    press instead of slide; a twin with hip-roll play or friction 0.4
    still does not reproduce the drift, so the contact story is
    incomplete, but the direction is unambiguous: the standing posture
    this line learned (adduction, forward lean, knee bias +0.10 rad by
    design, CoM 26–28 mm aft of midfoot in the model while the real robot
    stands released at zero) does not exist on the robot. Tom's call:
    <b>"train the policy that the zero position is the stop/rest
    position."</b> Trainer gained <code>--w-stand-zero</code>, a
    stand-gated mean(action²) so zero command means zero action means the
    home pose; <code>loco_v29zero</code> (v27tilt_b recipe + gyro DR +
    stand-zero, knee bias off) started 11:43 under Tom's GPU grant, distill
    and referee queued behind it, the gyro-DR-only attribution run after
    that. Also ruled out today: a torso rattle (a ±5° hip-pitch wiggle at
    1 Hz gives exactly the kinematic gyro peak, 0.69 vs 0.65 rad/s) and
    the arm transient (starting at the stance changes nothing). v27 build
    is back on the robot. Data: hw_sessions/2026-09-04/.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·03 · hardware thread</span></p>
    <p><b>Three follow-ups, one correction, one honest negative.</b>
    <i>Correction first:</i> the policy on the robot is
    <code>loco_v26lag_s128</code> (the board's <code>stat</code> says so),
    trained WITH the 2–12 Hz act-lag pole and 0.5–1° backlash — last
    night's sim comparisons used the v22fix student by mistake. Redone
    with the right policy: still dead still in sim (up<sub>y</sub> RMS
    0.0009 vs 0.05–0.13 on the robot). <b>(1) Fine sweep.</b> At 0.25°
    steps the left hip roll shows a textbook backlash step: no torso
    response until +3.25°, then a jump to 1.3° that holds through the
    reversal all the way down to +1.25° — <b>2° of hysteresis, ~3° from
    home to engagement</b>. Right hip roll stays unresolved (≤0.4°
    response). Knees: the left tracks smoothly (0.27° hysteresis); the
    right at +3.5° tipped the whole robot 7° (guard fired, homed cleanly) —
    the right leg carries the weight, third time it shows. <b>(2) Play in
    the twin.</b> <code>walker_env</code> gained a FREE-TRAVEL model
    (<code>play_deg</code>/<code>play_joints</code>: a massless shaft
    tracks the command at the no-load speed, the link is driven only
    outside ±play/2 and floats undamped inside), exposed as
    <code>sil_twin --play-deg --play-joints</code>. Result: 3° or 6° on the
    hip rolls or on all ten joints, with or without 2 Hz lag, and the
    flashed policy <b>still stands dead still</b> (up<sub>y</sub> RMS ≤
    0.002). So static mechanical hysteresis, on its own, is <i>not</i> the
    mechanism — the hardware loop is being excited by something the twin
    lacks. Remaining candidates, in the order I'd test them: the
    asymmetric right-foot stance (sim stands symmetric), foot/mat
    compliance, the complementary-filter up-vector (sim's is exact), and
    dq/gyro noise. <b>(3) Firmware: the reset verdict now means moved.</b>
    <code>homeAll</code> returns <b>HOME_PENDING</b> (8) after the
    broadcast write; <code>cli::homeVerify</code>, on the housekeeping
    loop, reads all ten joints back once the slew deadline passes (worst
    move ÷ speed + 0.7 s) and stores <b>DISARMED_HOME</b> only when every
    joint is within 12 ticks of its zero, else <b>HOME_NOT_REACHED</b> (9)
    with the offenders named on the tether. Flashed 09:01, verified over
    the link: PENDING at 0.45 s, DISARMED_HOME at 0.90 s, UART "home
    readback: all 10 joints at their zeros". Both probes wait out PENDING;
    <code>tools/home_verify.py</code> watches the sequence. One more
    bench note: the servos had <b>lost torque overnight</b> (home left them
    holding at 23:00; at 08:50 a goal write was refused "torque is OFF";
    pack 12.0 V, no faults, no reboot, cause unknown) — check torque before
    any bench run. Data: hw_sessions/2026-09-03/.</p>
    <p><b>Later: Tom's yaw suspicion, a wrong inference, and the eye test
    that caught it.</b> Tom: the hip yaw joints likely have the most play
    — "the entire leg is controlled by the tiny servo axis" — and the mat
    is not a factor since the feet have no traction pads. Yaw does not
    tilt the torso and the encoders sit on the shaft side of the slop, so
    <code>tools/yaw_probe.py</code> yaws the hips in 2° steps and reads
    the <b>pelvis yaw off the gyro</b> (projected on the measured gravity
    axis, bias-corrected per step, integrated over each slow move; the
    board streams <code>imu raw</code> at ~11 Hz). Rigid-sim reference
    (<code>sim/joint_yaw_sim.py</code>): both hips the same way → pelvis
    0.78°/°, one hip 0.45°/°, opposite signs ~0. The robot did the
    reverse — same-sign commands cancelled, opposite-sign turned the
    pelvis 2.0°/1.65°, right-only went the other way from left-only —
    and I read that as <b>one hip yaw mirrored against the model</b>,
    pointing at R_hip_yaw, and asked for an eye check before touching the
    calibration. <b>The eye check refuted it.</b> Right hip +10°: the
    right toe swung to the robot's left (inward) — the model's direction.
    Left hip +10°: the left foot stayed planted and the <i>rest of the
    robot</i> swung right, so the left toe points outward — also the
    robot's left in body terms, also the model's direction. Nothing is
    mirrored; both as-built yaw signs are right. What the gyro had
    measured: the weight was on the <b>left</b> foot this morning (it was
    on the right last night — the stance asymmetry flips between
    re-homings), so the right foot slides, and a right-yaw command mostly
    <i>reacts</i> back into the pelvis, which turns the other way inside
    the left yaw chain's slop while the left servo holds. Read correctly,
    that is a yaw-play measurement: the left yaw chain let the pelvis move
    ≥1.2° under reaction torque with its servo holding, and every yaw move
    stalled 10–12 ticks (~1°) short of its goal in both directions. So yaw
    play is ~1–2°, the same order as the 2–3° in roll, not dramatically
    larger. Two lessons, both already in the rules: a gyro-inferred sign
    is not a direction check, and never change <code>cal dir</code> on
    inferred evidence. Data: hw_sessions/2026-09-03/yaw2.csv,
    yaw3_opposite.csv, yawcheck_*.jpg, sim_ref/sim_yaw.txt.</p>
    <p><b>Afternoon: the clean play numbers, one clamped foot at a time.</b>
    Tom clamped one foot to the desk and the other leg was lifted clear
    (<code>joint_sweep --base</code> holds the free leg at hip −25°, knee
    −50°, ankle −25°, roll +10° — a −40° hip swing leaned the torso ~14°
    and crept; both-feet-clamped locks the torso and measures nothing).
    The clamped leg is the loaded leg by construction, so every joint
    finally reads under real load (90–170 counts) with real hysteresis.
    Torso-tilt hysteresis at the same command, hw / rigid sim: <b>L hip
    roll 1.06/0.20, L hip pitch 0.97/0.20, L ankle 1.44/0.00, L knee
    1.35/0.00, R hip pitch 0.58/0.10, R hip roll 0.82/0.10, R knee
    0.70/0.00</b>. Separately, the loaded servos sit 10–20 ticks (up to
    1.8°) short of goal — about 16 N·m/rad, which the sim's kp = 12 servo
    already models. So the un-modelled part is <b>~1–1.5° of mechanical
    hysteresis per loaded joint, both legs, all axes</b>; yesterday's
    "pitch is tighter" came from unloaded legs. Then the outlier: the
    <b>right ankle</b>. At +1.0° of ankle the torso jumped 0.4→5.2° and,
    on a repeat with the free foot raised higher, 0.5→6.5° — identical
    ticks both times: servo lag −4→+1, load −40→0. The right knee at −1.0°
    did the same (5.9°). The right ankle is holding the robot's pitch
    moment on one side of a ~5° gap and a 1° command drops the robot
    through it; the left ankle swept ±4° smoothly. <b>Inspect the right
    ankle</b> (horn, bracket, screws) before trusting any right-leg
    number. Two more of Tom's observations went straight into the tool:
    the 0.5° steps at 60 ticks/s were jerky and rang the structure on a
    single-leg stance while the big lift moves were smooth
    (<code>joint_sweep</code> now steps at 10 ticks/s with a 1 s settle),
    and the clamped-foot configuration looks like a better range-of-motion
    rig than the hang stand — the swept leg is loaded as in use and the
    free leg can be posed anywhere. Data: hw_sessions/2026-09-03/
    sweep6_Lclamped.csv, sweep12–14_Rclamped.csv.</p>
    <p><b>Evening: the horns were loose, the zeros moved, and the crouch
    oscillation was the command, not the robot.</b> Tom found and tightened
    loose screws at the servo wheels on both legs, so the stand was
    <b>re-zeroed</b> by eye (<code>cal zero</code> + <code>cal save</code>):
    the pitch chains had wandered L hip pitch −3.8°, L knee −4.7°, L ankle
    +1.7°, R hip pitch −1.9°, R knee +1.1°, R ankle −1.1°, yaws and rolls
    under 0.3° — the loose horns were the asymmetric stance. The right
    ankle's 5–7° release <i>survived</i> the tightening (five reproductions,
    the free foot verifiably clear by servo load), so that gap is elsewhere
    in the ankle. Then range of motion, one foot clamped
    (<code>tools/leg_rom.py</code>, the level-foot family hip −θ / knee
    −2θ / ankle −θ): the free leg lifts to θ = 40°, knee −80°, ~4.7 cm,
    within 4 ticks on every joint; the two-leg crouch reaches knee −80°
    within 4 ticks, torso within 2°. Tom saw the crouch <b>oscillate</b>,
    then saw hips and ankles move first with the knees catching up, then
    saw it get <i>worse</i> when all servos ran in unison. The gyro bursts
    agreed: constant speed peaks 0.3–0.7 rad/s of torso rate, unison
    0.2–0.6, dominant ~2.5 Hz — the structure, hit by every velocity step,
    and hit coherently when ten servos step together. The fix is firmware:
    <code>pose … s&lt;ms&gt;</code> streams a <b>minimum-jerk</b> profile
    from the housekeeping loop at 50 Hz with per-servo speeds
    (<code>cli::poseTick</code>), and <code>home</code> now rides it too
    (≥ 2.5 s). Result: crouch peaks <b>0.007–0.011 rad/s</b>, tails
    0.004 — the sensor's noise floor, a 30–70× reduction; home from a 20°
    crouch 1.0 → 0.14. Two side findings: the servos do not hunt at hold
    (all ten at factory P32/D32/I0, dead zone 1 tick, read with the new
    read-only <code>reg</code> command), and the "residual oscillation"
    in the tails was the <b>IMU tearing 16-bit reads</b> — isolated
    ±0.1396 rad/s spikes, exactly 256 LSB at the 1024 dps range, about one
    sample in a hundred; sync-sample mode did not stop them, a
    read-twice-median-of-three in the driver did (0 in 400). That same
    driver feeds the control loop, so the policy had been seeing an 8°/s
    rate spike every couple of seconds. The lesson for the walking policy
    is the next experiment: the armed loop's C2 shaper pole sits at 10 Hz,
    above the 2.5 Hz mode — try 3–5 Hz live (<code>shape</code>) with Tom
    spotting, or train with a jerk penalty. Robot left with torque
    released, Tom's idle state. Data: hw_sessions/2026-09-03/rom_*,
    hold_hunt20*, servo_registers.txt, rezero.log.</p>
    <p><b>Late evening, Tom watching the one-motion crouch.</b> "Much
    better — still some random shakes on the ends", then "make sure we
    don't have single ticks that are too close together in time", then
    the architecture rule: <i>the control loop runs entirely on the robot;
    if a position is commanded the controller takes it there smoothly;
    telemetry back is a debug tool we can switch off.</i> So the streamer
    grew live tokens (<code>h</code> speed headroom, <code>a</code> servo
    accel, <code>b</code>/<code>i</code> glide rule: a joint is written
    when it has ≥ b ticks to go or ≥ 1 tick and ≥ i ms since its last
    write, speed = distance over the interval, so small end-of-profile
    steps become slow continuous creeps instead of 50 Hz pokes against the
    1-tick dead zone), and <b><code>pose</code> is now smooth by default</b>
    with the duration from the longest move. A camera frame-difference
    meter (<code>tools/video_shake.py</code>) ranked the old 125 % speed
    setting worst and 90 % best, but cannot resolve the end shakes Tom
    sees — his eye is the meter there, and the A/B/C of glide settings is
    still his call. Then "increase the IMU sample and control loop rate as
    much as practical": the loop stays at 50 Hz (the policy net is 7.5 ms
    of the 20 ms tick and the policy is trained at that step — a faster
    net and a retrain is the project item), but the IMU now has its own
    <b>250 Hz task</b> (<code>imu_sampler.cpp</code>): attitude filter at
    4 ms, tick-averaged gyro to the loop instead of one aliased sample per
    tick, I2C mutex for the bench commands, counters in <code>stat</code>.
    Verified live: 250/s with zero failures, e-stop-armed loop 0 % late.
    The full armed budget and the effect on the stand wait for a live arm
    with Tom spotting.</p>
    <p><b>Night: "you were going to instrument this for hard numbers."</b>
    Two instruments, both onboard: <code>imu ring</code> reads the 250 Hz
    gyro ring as a 50 ms envelope with peak, decay and dominant frequency;
    <code>pose … T&lt;id&gt;</code> makes the streamer log one servo's
    position, speed and load every tick through the move and 1.2 s after,
    dumped by <code>trace</code>. The IMU said the torso is still at both
    ends of a crouch (~1°/s, the noise floor) — the shake is in the legs.
    The knee trace then found the real causes, and neither was the robot.
    <b>(1)</b> The bench tool's reply pattern wanted "ok"; the smooth mode
    answers "streaming"; so every smooth pose timed out and was
    <i>re-sent 3 s into the move</i>, restarting the profile from
    mid-travel — that restart was the end-of-move shake on every crouch
    Tom judged. <b>(2)</b> Open-loop speed (profile × 0.9) let ~10 % lag
    accumulate, and the servo crept the last 60 ticks off at the floor
    speed for 1.2 s after the profile ended. <b>(3)</b> The CLI kept 13
    argv, silently dropping every tuning token after the first — the
    A/B/C glide, floor and shaper comparisons were identical runs (fixed,
    24). The streamer is now <b>closed-loop</b>: each tick reads every
    servo's measured position and commands the speed that closes the gap
    to the next sub-target within the tick. Knee trace after, two reps,
    both directions: target reached at 3.95 s of a 4.0 s profile,
    <b>0 ticks of motion and 0 reversals in the 1.2 s tail</b>. Cost: the
    stream tick stretched to ~28 ms for the ten reads. Lessons carried
    forward: never resend a motion command blindly (verify by reply, else
    by a witness joint moving), and the pelvis IMU is the wrong sensor for
    leg shake. Tom watched one: "very good!"</p>
    <p><b>The right ankle, closed.</b> A new probe (<code>tools/ankle_probe.py</code>)
    sweeps the stance ankle 0 → +3° → −3° → 0 over 6 s per segment on a
    clamped single leg, with that servo traced at 50 Hz and the torso's
    250 Hz ringing meter read per segment. First it needed the IMU back:
    with the sampler running, every flash resets the MCU mid-read and the
    QMI8658C holds SDA low, the next boot's scan finds nothing, and the
    firmware silently runs on the stub IMU — three runs' torso readings
    tonight were stub zeros before I noticed; <code>busInit</code> now
    clocks the bus free at boot. Then the verdict. <b>Both ankle servos are
    fine:</b> on either leg the shaft glides through the load reversal
    (−24 → +20 counts) at exactly the commanded rate, no jump. The 5–7°
    "release" seen with 0.5° steps was the leg's whole pitch chain giving up
    its play when the moment reverses, excited by the step. <b>The right
    chain lurches 2–4× more than the left</b> at the same command (torso
    peaks 0.148 / 0.173 vs 0.040 / 0.073 rad/s on the ±3° excursions), so
    the extra play is in the right leg's couplings outside the encoder —
    foot bracket, ankle horn, knee or hip coupling — and the next step is
    hands on those with torque on, not a servo swap. One more sign lesson:
    hip-roll abduction is +L and −R in the model; a +10° "abduction" on the
    lifted right leg swung it into the left. Data: hw_sessions/2026-09-03/
    ankleR3*, ankleL2*.</p>
    <p><b>Evening: "the goal is to run the robot via policy."</b> Tom's
    words, after the v26lag student fell the instant he armed it. So:
    <b>loco_v27tilt_b_s128r24</b> — the referee's best under the measured
    servo (41/144, 38 % falls) — was exported, its obs spec and weights
    regenerated (host suite green) and flashed. Three recorded arms, Tom
    spotting: it <b>stood 6 s</b> (torso within 0.97) and toppled when my
    probe's disarm froze the joints mid-sway (Tom: "disarming torque does
    nothing" — friction holds, the rigid body tips; the probe now ends with
    the reset edge while still armed); then fell at 3.4 s; then at 2.4 s
    with the shaper pole at 4 Hz. Every trace reads the same: a quiet
    symmetric stand for a second, then <b>growing alternating hip-pitch
    swings</b> — −9, −12, −24, −31° on the left against +6, +14, −21° on
    the right, knees ±10°, at 1–2 Hz — until the torso passes 25–40°.
    Tom: "the amount of time it remains upright is random chance; all
    examples show destructive oscillations." The referee says this student
    stands 8/8 under lag in sim, so this is a plant or sensor gap, and one
    sensor got looked at hard: the gyro. Its x axis is the body pitch axis
    after the mount, its raw zero-rate is 27°/s (far out of spec, though
    steady at rest over 32 s), its stored bias was stale by ~1.5°/s on two
    axes (recalibrated, saved), it is twice as noisy as the other axes, and
    one move test integrated 2–2.7× the accelerometer's tilt change — the
    scale question is <i>open</i>, and a known rotation by hand settles it.
    Also found and fixed on the way: with the 250 Hz sampler, every flash
    left the I2C bus hung and the firmware on the stub IMU; boot now clocks
    the bus free (3 × 32 pulses) and <code>imu reinit</code> does it live.
    <b>Training, per Tom's ask:</b> the trainer and referee gained a
    per-episode joint <b>zero-offset</b> randomisation (±Z°, obs minus the
    offset, targets plus it — the rezero moved the zeros 1–4.7° today and
    the policy must not care), parity test green, and
    <code>loco_v28crouch</code> is queued <i>first</i> for the GPU run,
    which now starts at 20:00: v27tilt_b's recipe with the crouch share
    raised 6 → 30 %, crouch to half height, backlash 0.5–1.5°, zero-offset
    3°, chained distill and lag referee. What a retrain cannot fix, and what
    tonight's run does not model: the load-reversal lurch, the 2.5 Hz mode,
    and whatever the pitch gyro is doing. Robot released at home.</p>
    <p><b>Later: the pitch gyro over-read by 18 %, and the firmware now
    corrects it.</b> Tom clamped the left foot ("hand input will not
    produce accurate results"); <code>tools/imu_scale_check.py</code>
    lifts the free leg, swings the stance ankle ±8° over 2 s, and compares
    the accelerometer's tilt change <i>at rest</i> before and after each
    move with the gyro integral through it (the rest reading answers
    Tom's moment-arm question: no arm enters a static gravity direction).
    Pitch axis: ratio <b>1.16 / 1.18 / 1.19</b>; roll axis (hip roll on
    the same clamp): 1.03 / 1.03 / 1.02, which validates the method. An
    18 % hot pitch rate is a phantom velocity on exactly the axis the
    policy oscillates in. Firmware gained a per-axis gyro <b>scale</b> in
    the sensor frame (own NVS record, unity when absent, <code>imu gscale
    x y z</code> sets and saves), set to 0.851 on sensor x; the bias was
    re-taken under it (−0.4675 → −0.3951 = 0.851×, as it must be) and the
    same clamped test now reads <b>1.01 / 1.01 / 1.04</b>. Also moved
    <code>imu reinit</code> above the stub check — the one time you need
    it is when boot fell back to the stub, and that path was refusing it.
    Not yet re-armed under the corrected gyro; that is the next arm test,
    with the same probe and cameras. Data:
    hw_sessions/2026-09-03/imu_scale_L*.log; firmware 3afe7d7.</p>
    <p><b>Night: the ablation that found the loop, and the gain that
    closes it.</b> Armed under the corrected gyro it fell in 3.8 s, same
    growth as before. So the firmware gained <code>obsfreeze</code>, which
    pins parts of the policy observation at their nominal stand values
    while the beacon and guards keep the real ones, and Tom spotted seven
    arms: <b>IMU frozen → stands 8 s</b> (swing 0.03 rad, no growth);
    <b>gyro frozen only → stands</b>; <b>up frozen only → swing guard at 5
    s</b>; joint velocities frozen with the IMU live → guard at 3 s. The
    loop closes through the gyro. Then a signed bench test
    (<code>tools/gyro_sign_check.py</code>: both ankles, both hip pitches,
    both knees, +6° over 2 s, the policy's own <code>up</code> before and
    after, the ring integral through the move) against the identical
    move in the sim on the v5body plant: gyro integral matched to 0.3°
    on every joint, and the up-vector matched in magnitude but was
    <b>rotated 66°</b>. Cause: the obs <code>up</code> is MuJoCo's
    framezaxis, the body z-axis in the <i>world</i> frame, which turns
    with yaw; the sim's yaw is ~0 at every reset, the robot's fused yaw
    is a free gyro integral walking at the residual z bias (~4°/min), so
    the tilt feedback was rotated by an angle that drifted over minutes —
    that is "how long it stays up is random chance". Firmware now strips
    the ZYX yaw before forming <code>up</code> (checked to 1e-16 against
    the zero-yaw column over 2000 random poses); the leans then match the
    sim to 0.01 on every joint. Also found: a boot that fell back to the
    stub IMU never applied the NVS calibration and <code>imu reinit</code>
    brought the sensor back uncalibrated (bias 0, mount identity) — now
    re-applied on reinit. <b>But the yaw-stripped up did not stop the
    oscillation</b> (fell at 5 s). What did: <b>gyro at half gain</b>
    (<code>obsfreeze gain=0.5</code>) — stood the full 8 s in a bounded
    0.1 rad limit cycle. The loop is gain-limited: with sign, scale, frame
    and yaw all verified, the plant has more phase lag at the crossover
    than the sim's, and the student leans on the rate term harder than
    this plant allows. Training answer, queued for tonight: randomise the
    gyro observation per episode (scale and a 0–2 tick delay) so the
    policy cannot depend on a crisp rate. Data:
    hw_sessions/2026-09-03/arm_v27_{{gscale,imufrozen,gyrofrozen,upfrozen,
    yawstrip2,dqfrozen,gyrohalf}}_*, gyro_sign_*.log.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·02 · hardware thread · evening</span></p>
    <p><b>The arm-and-fall is real, it is a ROLL limit cycle, and the sim
    cannot produce it — with any backlash.</b> Tom: "when I arm the robot it
    begins a growing oscillation that eventually results in it falling
    over" and "a fair amount of play in the joints that might not be well
    modeled by the sim". Repeated from mira three times with cameras,
    beacon joint angles (the new 40 B pose frame) and <code>obsdump</code>
    all rolling (<code>link/osc_probe.py</code>: ARM|POSE zero-command
    stand with a tilt/swing guard → ESTOP + disarm; <code>--home</code>
    proved <b>RESET SERVOS over the link</b> live: verdict DISARMED_HOME,
    every joint within 0.014 rad of zero, torque holding). Run 1 stood
    8 s; runs 2 and 3 fell <b>8.5 s and 18.8 s</b> after arming, both
    <b>sideways</b> (up<sub>y</sub> → +0.50 / −0.82, roll rate 2–3.5 rad/s
    at the end). It is not a smooth exponential: bursts of ~1 Hz rocking
    (joint p-p 0.2–0.4 rad in a 1 s window) separated by quiet seconds,
    then one burst tips it; the torso stays inside ~10° until the last
    half second, so a tilt guard cannot save it and a limp robot mid-sway
    falls anyway. The sensors are not the story this time: reported
    joint velocity vs finite-differenced angle has slope 0.69 (a unit
    error would be 50×; the dq quantum is exactly 0.0767 rad/s = one
    0.732 rpm LSB) and the gyro RMS matches the roll the up-vector shows.
    The same policy (loco_v22fix_e_s128), same zero command, in the SIL
    twin: up<sub>y</sub> RMS <b>0.0009</b> vs 0.05–0.13 on the robot,
    gyro<sub>x</sub> 0.005 vs 0.67 (144×), dq 0.02 vs 0.35–0.47. So the
    twin got plant knobs (<code>sil_twin --backlash-deg --act-lag-hz</code>)
    and a sweep ran: 0 / 0.7 / 3 / 6 / <b>10°</b> backlash × 0 / 2 Hz lag
    — every point stands dead still (up<sub>y</sub> RMS ≤ 0.0024, roll p-p
    ≤ 0.04 rad). The sim's "backlash" is a deadzone on the PD error, i.e. a
    servo that ignores small commands; the robot's play is the joint
    moving FREELY under load inside the slop — passive hysteresis in the
    only lateral actuator (no ankle roll on this body), which a command
    deadzone does not model at all. That is the gap Tom pointed at, now
    with numbers. Also different: the two plants settle in different
    postures (sim leans up<sub>x</sub> +0.13 with ankles −0.10; hardware
    up<sub>x</sub> −0.08…+0.03 with ankles +0.04…+0.07, L/R hip pitch
    −0.09/+0.10). Next, in order: (1) <b>measure the play</b> —
    <code>link/play_probe.py</code> is the torque-off pose stream, Tom
    wiggles each joint, per-joint p-p in degrees falls out; (2) one stand
    on a hard floor instead of the mat, same probe, to split surface
    compliance from joint slop; (3) model what we measure as plant
    hysteresis (free travel), not a command deadzone, and re-run this
    sweep until the twin rocks like the robot does — only then re-rank
    the fleet on it. Media + CSVs: hw_sessions/2026-09-02/osc{1,2,3}_*
    and sim_ref/.</p>
    <p><b>Later the same evening — the play, estimated without hands.</b>
    Tom stepped away, so the "wiggle each joint" measurement became a
    machine one: <code>tools/joint_sweep.py</code> steps ONE joint
    ±4° in 0.5° increments from the home stand (bench <code>move</code>,
    60 steps/s) while the other nine hold, logging servo position, load
    and IMU tilt; <code>sim/joint_sweep_sim.py</code> runs the identical
    sweep on the rigid plant; <code>tools/joint_sweep_compare.py</code>
    puts them side by side. Two things the sim saved me from
    misreading. (1) The STS3215 <b>load register is useless for static
    stiffness</b>: every joint reached every goal within 6 ticks with load
    never leaving its idle ±24–56 band — the geartrain carries static load
    with the motor idle. (2) A hip-roll sweep barely tilts the torso
    <i>even in sim</i> (0.7° per 4°), so a small roll response is not
    play. <b>Hysteresis is.</b> Sim traces retrace to 0.1°; on the robot
    <b>L hip roll held the torso 1.2° tilted through ~3° of command
    reversal</b> before letting go, R hip pitch ~1°, L ankle ~0.5°, the
    rest under 0.3° (R hip roll unresolved: 0.2° torso response, too
    small to read). That 3° in the roll chain is 3–6× the 0.5–1.0°
    backlash the sim trains against, and it sits in exactly the axis that
    rocks. Also measured: the stance is <b>asymmetric — weight on the
    right foot</b> (right-leg joints move the torso more than the rigid
    sim, left-leg joints less: L ankle +4° → 0.2° vs 2.4° sim), and the
    right ankle at only −2° tipped the whole robot 8.5° (tilt guard,
    homed cleanly) — under 2° of pitch margin on the loaded foot. Knees
    not swept. Ops notes for the next bench script: the serial CLI drops
    about half of all lines at any spacing (wait for the reply pattern and
    resend); two 30 fps webcams plus the serial bridge on one USB hub
    re-enumerated three times tonight — one 640×480 camera alone was
    fine; and one RESET SERVOS over the link reported success but moved
    nothing (positions verified by <code>scan</code>; the verdict means
    "written", not "moved" — <code>homeAll</code> wants a position
    readback). Data: hw_sessions/2026-09-02/play_sweep4.csv,
    play_compare.txt, sim_ref/sim_sweep.txt.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·06 · training thread</span></p>
    <p><b>The jump arrived on schedule — the from-scratch line now leads
    the fleet under the measured servo.</b> v27full_d's first full
    uninterrupted window (+70M → ~195M total) did what the lag-naive
    benchmark did in the same band: the lag scorecard went 16 → 16 →
    18 → <b>56/144</b> overnight — past v27tilt_b's 46 — with falls
    79 → 69 → 32 → <b>22%</b>, both stands 8/8 at ~1–3 cm drift, asym
    12%, 4.0 W, reward 715→963 and still climbing. Rhythm is forming on
    the same arc (76% alternation from 55%, stride CV 0.42, 103
    surviving strides). The policy that was born expecting the real
    servo is now the best walker we have judged against it, and it
    carries the speed-coupled clock besides. Tonight: its 24-round
    distill (the deploy artifact question) and v27full_e continue
    behind the hardware thread's queued v31home pair. Referee-side, the
    measured plant kept growing too: their 09·05 bench found <b>85 ms
    of pure servo dead time</b> (their <code>--act-delay-max</code> DR
    landed in env_mjx), so the referee now mirrors it —
    <code>act_delay_ticks</code> in walker_env (target ring served
    before the lag cascade, exact env_mjx order) and
    <code>--act-delay-ticks</code> in eval_precision, tests pinning
    delay order, ring reset and delay+lag composition. The column's
    PIN is deliberately unchanged (still 2 Hz lag, no delay): their
    step test (85 ms delay + 30 ms lag) and the stride fit (2 Hz
    cascade) partially explain the same physics, and stacking both
    without a joint fit would double-count — one bench-trace fit
    decides the combo before any scores move. Flagged to the hardware
    thread on t_856978e0.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·05 · training thread</span></p>
    <p><b>The warm-start law gets a refinement, and the from-scratch
    line keeps halving its falls.</b> Yesterday's prediction was that
    v28gyro (gyro-DR-only, warm from v27tilt_b) would land "well under
    46" if contract changes always collapse warm starts. It landed
    <b>38/144</b> under the measured servo — a dent, not a collapse. So
    the law refines: the damage scales with the SIZE of the
    obs-dynamics delta (full DR bundle 46→14; gyro-only 46→38; pure
    reward-weight changes still warm cleanly, e.g. v29zero's
    rest-is-home term). The fleet under lag now: v27tilt_b 46 &gt;
    its r24 student 41 &gt; v28gyro 38 &gt; v29zero_s128r24 <b>36</b>
    (a student outscoring its own 28/144 teacher — DAgger smoothing) &gt;
    v29zero 28 &gt; v27full_c 18. The from-scratch line's story stays
    the curve, not the scorecard: falls <b>79% → 69% → 32%</b> across
    three nights (~125M total), watts calm at 3.8, reward 798 peak —
    the scorecard creeps (16→16→18) exactly the way its lag-naive
    sibling's did before jumping in the 100–175M band. Tonight it gets
    a full window for the first time since birth (v27full_d, 70M);
    every night so far but one was a shared or truncated slot. The
    practical deploy picture is unchanged — v27tilt_b_s128r24 (41,
    stands 8/8) remains the strongest walking candidate on the shelf,
    the flashed v28crouch_s128r24 (14) holds the stand/limit-cycle
    duty, and the v29zero student (36, falls 30%) is now a legitimate
    third option that also carries the rest-is-home stance the
    hardware thread wants for the real robot's arm posture.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·04 · training thread</span></p>
    <p><b>v27full keeps its promise; v28crouch re-proves the warm-start
    law.</b> Night 2 of the from-scratch line (v27full_b, +38M → ~97M
    total; its 17:34 evening launch died silently in the shared-GPU
    window — third such death, all outside the clean 22:00 path — and
    the re-launch at 02:20 ran fine): reward 649 → <b>798, still
    climbing</b>, and under the measured servo the scorecard holds at
    16/144 while what's underneath improves — falls 79% → 69% and the
    <b>best stands in the fleet under lag</b> (stand_10s 8/8 at 1.0 cm
    drift, stand_off 8/8 at 3.5 cm; rhythm still unformed at 55%/CV
    0.43 but surviving 10× the strides of night 1). Same growth
    trajectory the v25full benchmark had at this age; the era plan
    holds — continue nightly, expect the scorecard to move after
    ~200M like its lag-naive sibling did. The hardware thread's
    <b>v28crouch</b> (their squat fix + measured backlash / zero-offset
    / gyro DR, warm from v27tilt_b) refereed <b>14/144 under lag vs its
    parent's 46</b>, wobbling curve (peak 781, ended 673), student
    likewise 14: new DR terms are obs-dynamics contract changes, and
    warm-starting them onto a trained policy has now regressed the line
    four times out of four (08·27 clock, 09·01 v26servo, 09·01 tilt,
    now v28crouch). Tonight's already-queued <b>v28gyro</b> repeats the
    move more gently (gyro DR only, on terms partly in the parent's
    contract) — a clean falsifiable test: if the law is right it lands
    well under 46 too, and the v28 features belong in the NEXT
    from-scratch birth's contract (v29 = v27full recipe + crouch fix +
    measured DR) rather than in warm continuations. Housekeeping: the
    42-distill + chained lag-referee CMD pattern ran unattended
    end-to-end for the first time (34 min, card written by 02:00).</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·03 · training thread</span></p>
    <p><b>v27full is born, and it is healthy — the first policy raised
    entirely inside the measured servo.</b> Night 1 of the from-scratch
    synthesis (v25full recipe + act-lag 2–12 Hz + speed-clock ×1.25 from
    step zero) reached 59M steps before the 07:00 hard stop, reward
    −75 → 713 peak / 640 at the cut — and at the 35M mark it sits at 536
    vs the v25full benchmark's 507 at the same age: <b>carrying the lag
    contract costs nothing in growth rate</b>. Its column signature
    proves the adaptation: 0/144 with 126 W of thrash on the lag-less
    plant, 16/144 at a calm 3.3 W in its own lagged world (falls 79%,
    rhythm 60%/CV 0.58 — the usual infancy, v25full looked the same at
    this age; judge by curve, reel is an infant reel). From here the
    lag column is the only honest CPU judge for the v27 era.
    <b>v27full_b continues tonight, same contract.</b> Second result:
    the 24-round re-distill worked — <b>v27tilt_b_s128r24 = 41/144</b>
    under measured lag (12-round student 28, teacher 46; stand_off 8/8,
    push_gauntlet 4/8), so DAgger depth was the distillation bottleneck
    and the chained lag-referee CMD job pattern held. That student is
    now the best deployable candidate we own — 2.2× the flashed
    v26lag_s128's 19 — pending the real-robot A/B (kanban t_856978e0),
    which the hardware thread's evening finding makes more interesting:
    their roll-limit-cycle work says ~3° of passive hip-roll PLAY —
    free hysteresis, a third plant term nothing in sim models yet — is
    what actually topples real stands; their measure-then-model plan is
    the right order, and once the twin rocks like the robot the fleet
    re-ranks again. Housekeeping: fixed the eval_precision
    <code>speed_mae</code> KeyError that fall-heavy infants trigger
    (it's why the collect gave v27full only a SIL card).</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·02 · training thread</span></p>
    <p><b>The referee got the measured servo — and the fleet ranking
    inverted.</b> Following the morning card's finding (below), the CPU
    referee now has the missing actuation dynamics: <code>walker_env</code>
    gained <code>act_lag_hz</code> (the same 3-stage cascade law env_mjx
    trains against, seeded and ordered identically — parity pinned by
    <code>tests/test_act_lag_referee.py</code>), and
    <code>eval_precision --act-lag-hz 2.0</code> writes a new
    <b>scorecard_lag</b> column at the bench-measured pole, leaving every
    historical column untouched (9cecd71). Re-refereeing the fleet
    against the servo we actually own (lag-less CPU → lag):
    <b>v27tilt_b 46 → 46/144</b> — the only policy whose score does not
    move, 4/18 scenarios clean, asym 10%; the flashed v26lag_s128
    84 → <b>19</b>; the sim champion v25full_c 96 → <b>16 with 77%
    falls</b> (the lag-naive from-scratch line is the most fragile of
    all — exactly why tonight's v27full carries act-lag from birth);
    v26lag 95 → 15; v26servo 10 → 14 (15% falls, 3.1 W, wobble 0.21 —
    the calmest policy in the fleet, but gait asym 81%: stable and
    barely locomoting, "specialized" confirmed). So this morning's
    "tilt generation regressed" verdict — mine — was the third casualty
    of the lag-less columns in two days: judged against the measured
    servo, <b>v27tilt_b is the best policy we have, by 2.4×</b>. Its
    s128 student keeps only part of that: <b>28/144</b> under lag
    (43% falls, stand_off 7/8) — still ahead of the flashed 19, but
    distillation is now the bottleneck (this student's val MAE 0.031 vs
    0.022 for the cleanest prior distill), so a 24-round re-distill
    with a CHAINED lag referee is queued ahead of tonight's main run.
    Two honest caveats. (1) The 2.0 Hz / 3-stage pin comes
    from one bench session; the real robot walked on 09·01 while this
    column scores the flashed policy 19/144 — referee scenarios are far
    harder than a walk-day stand-and-stride, so treat the column as a
    RANKING, not a prediction, until a real A/B (v27tilt_b_s128 vs
    v26lag_s128 on the robot) calibrates it. (2) Rhythm under lag is
    bad everywhere (v26lag 96%/CV 0.16 → 64%/0.30; v27tilt_b 56%/0.49)
    — natural movement at the measured pole is still unsolved; that is
    now the era's problem statement. Also closed: the "distill
    self-referee dies after save" mystery — nothing crashes;
    <code>distill_student.py</code> simply <i>ends</i> at "saved →" and
    no distill job ever chained a referee step (future distill CMD jobs
    get <code>&amp;&amp; eval_precision --sil</code>). Tonight: 38 =
    v27full retry (its 2-minute 09·01 death is still unexplained; exact
    flag set is smoke-testing on CPU) with 39 = v25full_d as the
    dead-birth backup.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·02 · hardware thread</span></p>
    <p><b>v27tilt_b: 46/144. The referee can't see the servo lag — and
    tilt-trained policies learned to hide inside it.</b> Yesterday's card
    named the world-z/gravity observability bug as the cause of
    v27tilt's 54/144. That bug was real and the fix (ff320ae) verified,
    but it was <i>not</i> the cause: <b>loco_v27tilt_b</b> (v26lag's
    exact recipe + corrected tilt, 60.6 M steps, 7.5 h, PPO eval
    1112→1336 peak, 1200 final — the best MJX curve in the lineage)
    refereed <b>46/144</b> with the identical signature: 122 W to stand
    still, 34 % falls, heading/goal 0/8. So I ran the policies in
    <i>their own</i> MJX env with a stand command (flat, no pushes, no
    fallen starts — <code>sim/mjx/stand_probe.py</code>): v27tilt_b
    stands at <b>11.9 W</b> flat and <b>11.0 W at 3° tilt</b>, zero
    falls in 6 seeds — indistinguishable from v26lag (11.7 W). The 122 W
    exists only in the CPU referee — and survives <code>--nominal</code>
    (112 W with every DR/noise/latency/backlash term off; v26lag 13.6 W).
    Same <code>torso_up</code> sensor in both engines, so not a
    convention flip. The discriminator: <b>act-lag OFF in MJX reproduces
    the referee</b> — v27tilt_b 11.9 → <b>96.4 W</b>, v26lag 11.7 → 16.1 W.
    The tilt-trained policy learned a control law that is smooth only
    <i>through</i> the 2–12 Hz lag cascade it trained with (fast, large
    target swings the filter turns into motion); the CPU referee has no
    actuation lag at all (<code>walker_env</code> — none), so it sees the
    raw swings. Students: the deployed <b>v26lag_s128</b> is calm both
    ways (10.7 / 12.5 W); <b>v27tilt_b_s128</b> is 10.5 W with lag and
    <b>62.9 W, 67 % falls</b> without — more fragile than its teacher.
    <b>No flash; v26lag_s128 stays.</b> Two conclusions. (1) The referee
    is now judging policies for a servo we measured does not exist:
    the STS3215 has ~1.7 Hz tracking bandwidth (tools/servo_frf.py), the
    CPU referee actuates instantly. Every act-lag policy (v26lag,
    v26servo, v27*) is scored against the wrong plant — v26servo's 10/144
    (09·01 card) is the same story. The referee needs the measured servo
    dynamics (act-lag, or the servo-profile model on the agent branch)
    before it can rank another lag-trained run; this is the "make the
    sim match reality" item, and it is on the referee side. (2) Tilt
    itself is not yet judged: the referee has no floor tilt either, and
    in MJX v26lag <i>already</i> stands 0/6 falls at 3°, so the desk lean
    may not be why the real robot topples. Also today: the distill
    self-referee died after "saved" again (third time); v27tilt_b_s128
    was probed, not refereed.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·01 · hardware thread</span></p>
    <p><b>Floor-tilt DR, first cut, was a push in disguise — and the
    squat has never been paid for.</b> Walk day on the hard-rubber mat:
    v26lag_s128 stood ~9 s and survived a stride (vs &lt;2 s the day
    before), then toppled slowly during plain stand — both attempts, on
    a desk the bubble level says leans ~3.5°. The firmware fall⇒disarm
    fired cleanly on the sidestep fall. Tom's call: randomize the floor
    angle ±3° in training. Implemented as a per-env gravity tilt
    (<code>--tilt-max 3</code>, 80ce2a7), which crashed at launch twice
    (<code>float()</code> under jit, then a tracer leak from the lazily
    built DR cache — d51400e). <b>loco_v27tilt</b> then trained clean:
    60.6 M steps, 7.2 h, PPO reward 1112→1176 — and refereed
    <b>54/144</b> against v26lag's 95, with <b>115 W spent standing
    still</b> (v26lag: 6.9 W) and every heading/goal scenario collapsed
    (turn_180 8→2, circle 8→1, goal_home 8→2). Root cause, verified in
    code: the tilt rotated <code>opt.gravity</code>, but the IMU
    up-vector (<code>framezaxis</code>), the upright/fall
    <code>up_z</code> and both CoM-over-foot kernels measure against
    <i>world z</i>. The policy trained against a constant
    <i>unobservable</i> lateral pull while being paid to stay
    world-vertical — a push, not a floor — and learned to brace. A real
    IMU reads gravity. Fixed (ff320ae): gravity-aligned frame from the
    per-env model applied to obs, up_z and the CoM projections, gated
    so every tilt-off recipe stays bit-identical; verified on v5body
    (world-vertical robot reads 3.00° under 3° tilt, gravity-plumb robot
    reads 0.02°, CoM shifts the expected 13.1 mm). <b>loco_v27tilt_b</b>
    is tonight's run: v26lag's exact recipe + corrected tilt, a
    one-variable A/B against 95/144. Separately, <b>why squat_reps is
    0/8 for every policy</b>: both v26lag and v27tilt show depth_err
    9.7 cm with zero falls — the robot never leaves standing height. The
    referee doubling the crouch command share (6→12 %) changed nothing
    because <code>cmd_moving</code> ignores the crouch channel: a
    commanded crouch is a <i>plain stand</i>, so <code>w_still</code>
    (joint velocity) and <code>w_stand_com</code> (2 cm CoM kernel)
    penalize the descent while <code>w_height</code> pays 0.03/step
    for tracking it. Ignoring the command is the rational policy — and
    matches what the real robot did when told to crouch. v28 needs a
    height-tracking kernel weighted like <code>alive</code> and a
    <code>w_still</code> gate that releases during the crouch
    transition; that is a reward fix, not more samples.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·09·01</span></p>
    <p><b>The act-lag experiment repeated our 08·27 negative — and
    points at v27.</b> The hardware thread's excellent servo work
    (measured: the STS3215 has a ~10 rad/s² acceleration cap — THE
    sim-real gap, real joints move at ~half sim speed) produced
    <code>--act-lag</code> DR and an overnight run, v26servo (act-lag
    2–12 Hz, warm from v22fix_e). It refereed at <b>10/144</b> with 26%
    falls and 81 W — failed under its <i>own</i> trained conditions.
    Same mechanism as 08·27: act-lag changes actuation dynamics — an
    obs-dynamics contract change that cannot be warm-started, doubly so
    onto a decayed-lineage policy. Kanban card filed advising against
    flashing its s128 student. The evidence from both threads composes
    into one move: <b>loco_v27full</b>, from scratch, the proven v25full
    recipe <i>plus act-lag 2–12 Hz from step zero</i> — a policy born
    expecting the real servo's sluggishness. Queued tonight behind the
    twice-bumped v22fix_b_s128 distill (still the best near-term
    hardware stopgap, projected ~80 vs the flashed 69). v25full (96/144,
    curve still climbing) pauses but stays the sim benchmark; if
    v27full tracks its growth curve while carrying act-lag, it becomes
    the deploy line and v25full retires to reference. Note: the SIL
    clock gate was corrected again (8002802) — SIL numbers from before
    08·31 need re-refereeing before deploy comparisons.</p>
  </div>

{watch_html}
  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·31</span></p>
    <p><b>New all-time best — and it's the from-scratch line.</b>
    v25full_c (~175M, night 4): <b>96/144</b>, beating every warm-start
    policy ever trained (previous best 94). Gait asym 8%, the lowest
    wobble on record (0.44), turn_180 8/8 at 6°, sidesteps 8/8 + 8/8,
    stand_off 7/8, best-ever push_gauntlet (3/8) — and the reward curve
    is <i>still climbing</i> (737 → 1086), so this isn't the ceiling.
    Rhythm is maturing on schedule: 88% alternation / CV 0.26, up from
    72% / 0.49 two nights ago (reel is watchable but not demo-grade
    yet). Remaining gaps: metronome (cadErr 42%, still unformed) and
    speed_ladder. Reconciliation with the hardware thread also landed
    this weekend: the robot runs distilled (128,128) students, the
    deployed one (v22fix_e_s128, 69/144) came from the decayed lineage
    tail, and under the fixed SIL clock gate the better teacher
    v22fix_b re-judges at <b>85/144</b> (stand_off 8/8, falls 4%).
    After two ad-hoc distill launches lost GPU races to ollama's vision
    reload, the night runner gained <code>CMD=</code> queue jobs — all
    GPU work rides wait_gpu now. Tonight: distill v22fix_b → b_s128
    first (the swap-in deploy candidate, projected ~80), then
    v25full_d.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·30</span></p>
    <p><b>The from-scratch line is growing fast.</b> v25full_b, ~105M
    total steps: 14 → <b>72/144</b> overnight, with the parts that took
    the old lineage weeks of diagnosis arriving on their own — stand_off
    <b>6/8</b> (the stand-com term was in the contract from birth, so a
    passively stable stand was simply learned), sidesteps 8/8 + 7/8,
    turn_180 4/8 at 14°. Reward curve still steep (434 → 895, episode
    length rising) — nowhere near plateau. The young-policy tells are
    all present and expected: watts high (24.6), rhythm still unformed
    (72% alternation, CV 0.49), metronome untracked (cadErr 25%) —
    clock discipline emerged late in the old lineage too. It keeps the
    whole window (v25full_c tonight, 70M). The comparison that matters
    is a few nights out: match the frozen candidates (v22fix_c 94/144;
    v24clockv rhythm CV 0.09) with one reproducible recipe instead of
    six generations of patches.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·29</span></p>
    <p><b>The entropy experiment settled it: warm-starting is done.</b>
    Tom's (fair) challenge to yesterday's from-scratch call produced a
    split A/B: continue the best warm line with entropy raised
    0.004 → 0.010 (if the decay was entropy collapse, this should
    revive it) vs. the first 35M of the from-scratch consolidation.
    Verdict: the entropy arm declined <i>further</i> — 73/144 (parent
    94), stand_off 1/8, rhythm still degraded (94%, CV 0.18), rewards
    plateaued. The exploitative-brittleness diagnosis stands and the
    cheap fix is ruled out; the v21→v22 lineage is formally retired,
    with v22fix_c and v24clockv frozen as the hardware candidates.
    Meanwhile the infant v25full looks exactly as a healthy from-scratch
    run should at 35M: reward −91 → 507 and climbing steeply, 14/144,
    falls 59% — a toddler, not a verdict. It gets the whole window from
    tonight (70M/night, same contract it was born with) until the curve
    flattens.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·28</span></p>
    <p><b>The lineages are exhausted — breaking the continuation loop.</b>
    Last night's repair arms both declined again: the clock lineage's
    <i>pure</i> continuation (identical contract) collapsed its own
    crown jewel (rhythm CV 0.09 → 0.36, alternation 86%), and doubling
    the schedule weight didn't arrest the fix-line's slide (CV 0.19,
    82/144). Across the last four arms the picture is uniform: training
    reward at all-time highs (1680–1748) while every behavioral metric
    degrades. That's not bad luck — it's the signature of deep-
    continuation decay: both lines are now 5–6 generations of
    warm-starts deep, the policies have gone exploitative and brittle,
    and further nights on these weights buy reward, not behavior.
    Tonight breaks the loop: <b>loco_v25full</b>, trained FROM SCRATCH
    with the full consolidated contract — every proven shaping term
    plus the speed-coupled clock at the servo-feasible ×1.25 baked in
    from step zero (the mid-lineage cap change that failed on 08·27
    gets its fair test the right way). One job, the whole night
    (70M budgeted, curfew checkpoints), continuation tomorrow if the
    curve says so. Meanwhile the hardware-validation candidates are
    frozen: <b>v22fix_c</b> for scenario breadth (94/144), and
    <b>v24clockv</b> for gait quality (100% alternation, CV 0.09, slow
    metronome solved) — both reels and weights ready whenever the robot
    is.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·27</span></p>
    <p><b>Negative result, worth its price: don't change the clock
    contract under a trained policy.</b> Both ×1.25 arms regressed on
    every axis — 62 and 63/144, stand_off back to 0/8, turn_180 0/8,
    and the rhythm broke too (88% alternation, stride CV 0.23/0.33).
    Tellingly, <i>training reward rose</i> (1600–1800, the highest yet)
    while every measured skill fell: with the clock's speed-law changed
    underfoot, PPO re-optimized into a different optimum and forgot the
    scenario skills. Contrast with history: reward-<i>weight</i> changes
    (adding the schedule, heading 0.3, stand-com) have always
    warm-started cleanly. It's the observation-dynamics contract that
    must stay fixed within a lineage. The ×1.25 idea isn't dead — it
    would need training from scratch or a multi-night transition budget
    — but it's shelved. Tonight returns to the two proven parents, each
    with a contract-safe fix: v24clockv_b continues the rhythm-champion
    clock lineage at its native ×1.7 (its top end is servo-capped
    anyway; betting time recovers scenarios like it did for the v22fix
    line), and v22fix_d continues the scenario champion with the
    contact-schedule weight doubled to 1.0 to arrest its three-night
    rhythm slide (CV 0.06 → 0.20).</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·26</span></p>
    <p><b>The speed-clock A/B split — and exposed a quiet decay in the
    "winning" line.</b> By scorecard the plain control won again:
    v22fix_c posted <b>94/144 (10 clean)</b>, first-ever reversal passes
    (2/8), top speed 0.41 m/s. The speed-clock arm (v24clockv, 87/144)
    fixed exactly what it was built for — the slow metronome rung went
    from 30% cadence error to <b>2%</b> — but lost the top end
    (top_speed 0.25): the ×1.7 cap demands 2.55 Hz stepping, which needs
    ~4.4 rad/s hip swings, <i>over the measured 4.04 rad/s STS3215
    ceiling</i>. The cap was asking for physically impossible cadence.
    But the rhythm probes flip the verdict: v24clockv walks at <b>100%
    alternation, stride CV 0.09</b>, while the plain line has eroded
    three nights straight — CV 0.06 → 0.12 → <b>0.20</b>, alternation
    94% — buying scenario passes by drifting back toward the surge-stall
    gait we cured. For a <i>natural</i> walker the clock architecture is
    right; the cap was wrong. Tonight, both arms at a feasible ×1.25
    (~1.9 Hz max, inside the servo envelope): v24clock_b continues the
    clock lineage; v24clock_x grafts the clock onto the
    scenario-stronger v22fix_c. Lineage race decides who carries
    forward.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·25</span></p>
    <p><b>Best card yet (84/144) — and the next wall has a name: the clock
    caps the speed.</b> The knee-bias A/B resolved in the most instructive
    way possible: BOTH arms fixed the passive stand. v23knee (the +0.10 rad
    bias) went stand_off 7/8 with 0% falls overall, proving the physics
    probe right — but the plain control v22fix_b went stand_off <b>8/8</b>
    on its own (the stand-com kernel just needed a second night to
    consolidate a passively stable pose) <i>and</i> recovered turn_180 to
    7/8 (hErr 8°, was 25–30° everywhere else), posting <b>84/144</b> —
    the best overall card to date. Third data point of the same lesson:
    give the recipe training time before adding terms. v22fix_b is the
    line; the knee-bias knob stays on the shelf, validated, in case the
    sag returns. Rhythm on both: 98–99% alternation, CV 0.12–0.14 (soft
    watch item — was 0.06). What's left all shares one root cause:
    <b>top speed is pinned at 0.37 m/s ≈ 1.5 Hz × 25 cm strides</b>.
    speed_ladder (top_speed 0.37 vs 1.0 commanded), reversal (t_reverse
    0.53 s — fast! — but never reaches the go-speed), and the metronome's
    slow rung (cadence_err 30% at 1.0 Hz vs 2% elsewhere) are all the
    policy locked to one cadence by the very schedule reward that cured
    the limp. Fix built today: a <b>speed-coupled gait clock</b> —
    cadence scales with the commanded planar speed (sqrt law, ×1.0 at
    0.35 m/s, clipped [0.7, 1.7]), one deterministic contract mirrored in
    the training env and the referee (parity-tested), firmware threading
    to follow before deploy, exactly the clock-freeze path. Tonight:
    v24clockv (speed-clock on, warm from v22fix_b) vs v22fix_c (plain
    control).</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·24</span></p>
    <p><b>v22fix is the new line — and the passive stand has a second,
    subtler failure.</b> The 08·19 A/B: v22fix (heading 0.3 + stand-com
    1.0) kept the metronome perfectly (100% alternation, stride CV 0.06 —
    heading at 0.3 is rhythm-safe where 1.0 wasn't) and the stand-com
    kernel did exactly its job: standing CoM went from 28 mm aft to
    1–6 mm. Falls 4%, square/goal-home 8/8. The plain control
    (v21sched_c) meanwhile <i>decayed</i> — rhythm slipped to 95%/CV 0.20
    and the card fell to 58/144, so the shaping terms aren't just
    scaffolding, they hold the behavior up. But stand_off only reached
    3/8: with the CoM centered, the per-joint probe shows the remaining
    failure is a slow <i>sag-collapse</i> — knees and ankles fold
    together ~1.3°/s from a dead-straight leg. A pure-physics sweep from
    v22fix's own stand pose found the fix: a +0.10 rad knee bias flips
    the release from a 28 cm collapse to a 5 cm hold (the opposite bias
    falls backward). That's now <code>--w-stand-knee</code>; tonight:
    v23knee (+knee bias) vs v22fix_b (plain control, also watching
    whether turn_180 — currently under-rotating by 25° with zero falls in
    both arms — recovers with time). Note for the hardware session:
    stand_off passivity rests on the 0.35 Nm backdrive-friction estimate
    — it's the cheapest, safest scenario to validate sim-vs-real
    first.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·19</span></p>
    <p><b>A/B verdict: keep the rhythm, drop the heading kernel at
    1.0.</b> The plain continuation (v21sched_b, +35M) kept the
    metronomic gait (100% alternation, stride CV 0.06) <i>and</i>
    re-learned steering inside it — line 6/8, backward 7/8, turn 5/8,
    square 7/8, goal-home 7/8. The heading arm (v21head) recovered
    station-keeping brilliantly (stand_off 7/8, falls 1%, 8 scenarios
    clean) but paid with the crown jewel: alternation fell to 88%, stride
    CV back to 0.33 — at weight 1.0 the integrated-heading kernel pushes
    the policy back into off-schedule correction steps. v21sched_b is the
    line going forward. Remaining sore spots on the b-arm: stand_off
    falls 8/8 and metronome — which now tracks tempo (cadErr 2%, was the
    original failure) and fails only on wobble during changes. Both reels
    confirm the full-footprint foot collision fix: standing feet stay
    separated. <b>stand_off diagnosed same day:</b> the pose-at-cut probe
    shows the v21 line parks its standing CoM 26–28 mm aft of the midfoot
    point; with torque released the ankle gravity moment (~0.60 Nm) beats
    the servo backdrive friction (~0.35 Nm ≈ 16 mm of offset) and it
    topples backward at ~6.5 s — policies standing at ≤18 mm survive,
    including v21head. Nothing in the recipe shaped the double-support
    stand CoM (w_com_stance is single-support only), so a stand-gated
    CoM-over-midfoot kernel (<code>--w-stand-com</code>) now exists.
    Tonight: v22fix (heading 0.3 + stand-com 1.0 — disjoint gates, so
    scenario attribution stays clean) vs v21sched_c (plain control).</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·18</span></p>
    <p><b>Cadence fixed — the limp is gone. Cost: steering.</b> The
    contact-schedule reward, one night in (loco_v21sched): cadence goes
    metronomic — 100% step alternation, stride period 637 ± 39 ms
    (CV 0.06 vs 0.21–0.30 before), step length 20 ± 3 cm (was
    12 ± 6).</p>
    <figure style="margin-top:14px">
      <img class="film" src="{v21_walk}" alt="Filmstrip of the v21sched policy walking with an even, metronomic cadence">
      <figcaption>loco_v21sched · the contact-schedule reward: the surge-stall limp is gone.</figcaption>
    </figure>
    <p class="muted" style="font-size:14px;margin:10px 0 0">The rhythm
    result cost lane keeping — line/backward pass rates fell to 2/8 and
    0/8 purely on lateral drift (0.21 m vs the 0.15 limit) and heading
    (18°), with zero falls: the policy used to steer with off-schedule
    correction steps and hasn't relearned steering inside the new rhythm
    in 45M steps. Tonight's A/B, both warm from v21sched: plain
    continuation vs <code>--w-heading 1.0</code> (integrated-heading
    kernel). stand_off is also still regressed (1/8) — the deploy
    candidate remains v19feet_b until this line recovers.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·17</span></p>
    <p><b>Verdict (Tom): the forward walk still looks like limping —
    confirmed, but it isn't left/right.</b> Per-leg probe at 0.35 m/s:
    step counts, lengths, and swing times now match across sides (83/83
    steps, 12.1 cm both legs, no per-seed side bias). What's wrong is the
    <i>rhythm</i>: step length 12&nbsp;±&nbsp;6 cm, touchdown phase
    0.53&nbsp;±&nbsp;0.27 of the stride cycle, and long steps arrive in
    bursts (lag-1 autocorr up to +0.57) — a surge-stall-surge cadence
    that reads as a limp. Same root cause as metronome 0/8 and speed mae
    0.30: the policy ignores its own gait clock. Next lever: a
    contact-schedule reward (feet paid for touching down on the clock's
    phase), then AMP motion priors.</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·15</span></p>
    <p><b>Left/right symmetry fixed — but the walk still isn't smooth
    (see the 08·17 verdict above). And the feet stopped ghosting through
    each other.</b> Two structural fixes landed overnight. First,
    the plant had no left-foot/right-foot collision: on turns and sidesteps
    the soles interpenetrated on ~half of all steps, up to 46&nbsp;mm deep.
    Explicit sole/shank contact pairs plus a retrain
    (<b>loco_v19feet_b</b>) closed the hole — the same probe now measures
    ≤2% shallow-contact steps. Second, <b>loco_v20mirror</b> added a
    mirror-symmetry loss on the policy itself (penalize
    π(mirror(obs))&nbsp;≠&nbsp;mirror(π(obs)), the signed permutation
    derived from the plant and pinned by physics tests): <b>gait asymmetry
    fell 31% → 12%</b> — a number the per-touchdown swing penalty hadn't
    moved in 110M+ steps — with power down 17.6 → 14.0&nbsp;W and 6/18
    scenarios fully clean (best yet).</p>
    <figure style="margin-top:14px">
      <img class="film" src="{v20_walk}" alt="Filmstrip of the v20mirror policy walking the line, backward, and sidestep scenarios with a symmetric gait">
      <figcaption>loco_v20mirror · walking block — backward 8/8 · sidestep 7/8 + 8/8 · rough 8/8 · square-return 8/8 (7 cm) · gait asym 12%</figcaption>
    </figure>
    <figure style="margin-top:14px">
      <img class="film" src="{v20_all}" alt="Filmstrip across the later scenarios: turns, pushes, pursuit, drills">
      <figcaption>…the hard block: pursuit 8/8 (gap 18 cm) · goal-home 7/8 (24 cm) · pushes/speed/drills still open · watch item: torque-off stand regressed 7/8 → 0/8 vs v19feet_b</figcaption>
    </figure>
    <p class="muted" style="font-size:14px;margin:10px 0 0">The run was cut
    at the 07:00 curfew (50.8M of 70M steps), so the mirror loss hasn't
    converged — sym_loss was still falling (0.010 → 0.008).</p>
  </div>

  <div class="card accent">
    <p style="margin:0 0 6px"><span class="tag">update · 2026·08·12</span></p>
    <p><b>The v5body era: new pelvis, honest joint limits, and a 90-hour
    marathon.</b> The robot got its as-built body (pelvis v6, camera CG
    corrected by 68 mm, every servo's measured 2026-08-02 range finally
    applied — knees ±95°), and the referee grew a responsiveness suite:
    command-reversal latency, metronome cadence, squats, weight shifts.
    Best policy so far is <b>loco_v18b_mix</b>: <b>78/144</b> scenario
    seeds, <b>11% falls</b>, goal-home to 5 cm, first-ever turn-180 passes,
    and a <b>0.5 s reversal response</b>.</p>
    <figure style="margin-top:14px">
      <img class="film" src="{v18b_walk}" alt="Filmstrip of the v18b_mix policy walking the line, backward, and sidestep scenarios">
      <figcaption>loco_v18b_mix · walking block of the referee reel — line 6/8 · backward 8/8 · sidestep 8/8 + 8/8 · rough ground 8/8</figcaption>
    </figure>
    <figure style="margin-top:14px">
      <img class="film" src="{v18b_all}" alt="Filmstrip across the later scenarios: turns, pushes, pursuit, drills">
      <figcaption>…and the hard block: turn-180 4/8 (hErr 19°) · pursuit 8/8 (gap 10 cm) · pushes/speed/drills still 0/8 — the open front</figcaption>
    </figure>
    <figure style="margin-top:14px">
      <img class="film" src="{getup12}" alt="Filmstrip of the failed get-up attempt: the robot rocks but never rises">
      <figcaption>getup_v12 · the pre-registered A/B on the new body: 0/16 — PPO shaping can't find an armless rise even with full ROM. Verdict stands: next is phase-indexed tracking, not more shaping.</figcaption>
    </figure>
    <figure style="margin-top:14px">
      <img class="film" src="{ghost_ab}" alt="Ghost composites of the standing hold, before and after the stillness work: the before is blurred by motion, the after is sharp">
      <figcaption>2026·08·13 · the shaking, fixed: 10 s stand ghost composites. v18b dithers (blur, 20.2 (rad/s)² joint motion, 40 W); v18d holds still (0.04 (rad/s)², 2.2 W standing — below the torque-off baseline). stand_10s 8/8, stand_off 8/8, falls 2%.</figcaption>
    </figure>
    <p class="muted" style="font-size:14px;margin:10px 0 0">2026·08·14, the
    frozen-gait-clock runs (v18e/v18f): stillness kept (0.9 W, wobble 0.08
    rad/s, torque-off stand 7/8) AND the cost of calm repaid — turn-180
    8/8 at 4° heading error, sidesteps and rough ground 8/8. The recipe is
    now trading scenarios against each other instead of accumulating
    (returns/reversal dipped as turning recovered; overall flat at ~77/144),
    so the next lever is structural: mirror-symmetry augmentation, then AMP
    motion priors. Full story below is the July log.</p>
  </div>

  <h1>It walks. Ten seconds, and it can be told what to do.</h1>
  <p class="lede">Five days of CPU training could sprint but never walk —
  no policy survived 10&nbsp;s, and day 5 proved the missing ingredient was
  scale. Tonight's first GPU run (150M steps in 2h18m on a desk-side RTX
  4070&nbsp;Ti) produced <b>one policy that walks, turns, pivots, and stands
  on command</b> — with the GoPro mounted, 0–8 ms latency, gear backlash,
  and IMU-only sensing, verified in the CPU engine it wasn't trained in.</p>
  <div class="meta">
    <span>2026·07·09 → 07·13</span><span>2048× parallel envs · GPU</span>
    <span>{n_runs} CPU policies + 1 that ends the era</span>
  </div>

  <div class="kpis">
    <div class="kpi"><div class="v" style="color:var(--accent)">10.0<span style="font-size:15px"> s</span></div><div class="k">sustained walk · the old wall</div></div>
    <div class="kpi"><div class="v">6/6</div><div class="k">command scenarios pass CPU referee</div></div>
    <div class="kpi"><div class="v">150M</div><div class="k">steps · 2h18m · ~19× all of day 5</div></div>
    <div class="kpi"><div class="v">5.2<span style="font-size:15px"> W</span></div><div class="k">commanded stand · ~110 min battery</div></div>
  </div>

  <figure style="margin-top:34px">
    <img class="film" src="{mjxwalk}" alt="Filmstrip of the biped walking steadily for ten seconds with a GoPro mounted on top">
    <figcaption>mjx_cmd_v1 · commanded 0.6 m/s walk, full 10 s — CPU-referee take (best of 8; 7/8 seeds survive), GoPro + latency + backlash + IMU-noise DR</figcaption>
  </figure>

  <h2><span class="n">01</span> The wall came down at scale</h2>
  <p>The day-5 diagnosis said sustained walking was a <i>training-scale</i>
  problem, not a reward problem. Tested tonight: the same reward family and the
  same plant, ported to MJX (JAX) and trained with brax PPO at 2048 parallel
  robots on Mira's RTX 4070&nbsp;Ti — <b>150M steps in 2h18m</b>, versus ~8M
  overnight on the CPU rig. Hard mode from step zero: realizable IMU-only
  observations, 0–8 ms latency, 0.5–1° backlash, servo-gain error, random
  shoves, GoPro payload. Mean episode length rose 36 → 465/500 with no
  curriculum and no warm start.</p>
  <p>Trust rule: MJX numbers are never the claim. The port is parity-tested
  against the CPU engine (per-step physics exact to 1e-11; one documented
  contact-manifold difference at impact transients), and every policy is
  re-evaluated by the <b>CPU referee</b> — the engine every previous result
  lived in — under the conditions of the claim. 8 seeds per scenario, 10 s
  episodes:</p>
  <div class="tblwrap">
    <table>
      <thead><tr><th>Command</th><th>Survive 10 s</th><th>Speed err</th><th>Wobble RMS</th><th>Servo draw</th></tr></thead>
      <tbody>
        <tr><td class="name"><b>walk 0.6 m/s</b></td><td><span class="pill g">7/8</span></td><td>0.12 m/s</td><td>0.73 rad/s · calm</td><td>19.4 W</td></tr>
        <tr><td class="name">walk 0.35 m/s</td><td><span class="pill g">8/8</span></td><td>0.06 m/s</td><td>0.58</td><td>14.5 W</td></tr>
        <tr><td class="name">stand</td><td><span class="pill g">8/8</span></td><td>0.01 m/s</td><td>0.06</td><td>5.2 W</td></tr>
        <tr><td class="name">pivot left / right</td><td><span class="pill g">16/16</span></td><td>—</td><td>0.08</td><td>2–7 W</td></tr>
        <tr><td class="name">walking turn 0.4 + 0.4 rad/s</td><td><span class="pill g">8/8</span></td><td>0.09 m/s</td><td>0.66</td><td>15.5 W</td></tr>
      </tbody>
    </table>
  </div>
  <div class="duo" style="margin:18px 0 6px">
    <figure><img class="film" src="{mjxturn}" alt="Filmstrip of a walking left turn">
      <figcaption>commanded walking turn (0.4 m/s, +0.4 rad/s) — turning while walking, first time in the project</figcaption></figure>
    <figure><img class="film" src="{mjxstand}" alt="Filmstrip of a motionless commanded stand">
      <figcaption>commanded stand — 8/8, ~zero drift, 5.2 W (a relaxed stand, not a trembling one)</figcaption></figure>
  </div>
  <p class="muted">One policy does all of it — the per-skill expert +
  distillation plan is retired. Soft spots, named: one walk seed in eight
  falls; heading wanders during straight walks (loose yaw-rate tracking,
  next reward iteration); pivot turn-rate authority still to be quantified.
  Full details in docs/archive/2026-07-to-09-prototype-design-log.md §Stage 2b.</p>

  <h2><span class="n">02</span> It sits up — and that's a design finding</h2>
  <p>New scenario: get up after a fall. Trained from 2048 settled ragdoll
  falls (no fall termination; reward = height + uprightness progress + a
  standing bonus). The run was <b>stopped at 100M steps by a pre-agreed
  rule</b>: reward had plateaued for 30M+ steps while the standing metric
  never left zero. The policy's answer, verified by the CPU referee (0/8
  recoveries): from any fall it reorganizes into a stable <b>sit</b> in
  about a second — then waits, motionless, at 0.9 W.</p>
  <figure style="margin:18px 0 6px">
    <img class="film" src="{getup}" alt="Filmstrip: the fallen robot props itself into a seated position and stays there">
    <figcaption>mjx_getup_v1 · best of 8 referee takes — a reliable sit-up, never a stand-up</figcaption>
  </figure>
  <p>The follow-up study made it precise — and found a bug that had
  handicapped every policy ever trained: the action mapping couldn't reach
  the deep half of the knee's range (capped at −50° of −95°). With that
  fixed and the joint-limit question answered by static path analysis
  (<b>a balanced sit→stand exists at ≥95° of hip flexion, provably not at
  ≤90°</b> — the current yoke stops at 60°), a retrain at 110° moved the
  ceiling:</p>
  <figure style="margin:18px 0 6px">
    <img class="film" src="{getup2}" alt="Filmstrip: the fallen robot rises to an upright kneel and holds">
    <figcaption>mjx_getup_v2 (hip 110°, full action range) · best of 8 referee takes — rises from any fall to an upright <b>kneel</b> and holds; v1's ceiling was the sit</figcaption>
  </figure>
  <p>The remaining gap is the last 14 cm: the pike from kneel/squat to
  standing traverses a <b>±20 mm balance corridor</b> on a 90 mm foot.
  Probes cleared the physics suspects (peak torque 1.08 of 2.72 N·m
  available; failure identical at 1–4× floor friction) — it's a
  closed-loop balance problem, plus a corridor that bigger sole pads would
  widen directly. <b>Decision pending:</b> yoke redesign to −110°/+60°
  (the 95° bound stands regardless) + larger feet + one more training
  round, or ship v1 with manual reset after falls.</p>

  <h2><span class="n">03</span> The reckoning: the old gait was unbuildable</h2>
  <p>Until now the sim's actuators were idealized position servos — infinitely
  strong. Day three replaced them with the real thing: PD control clamped to the
  STS3215's torque–speed envelope (2.94 N·m stall tapering to zero at no-load
  speed, scaled by supply voltage; parameters fitted to a servo-like step
  response, then randomized in training). Verdict on the old champion:
  <b>terrain_v4 demanded ~3 N·m at 4.4 rad/s — outside the motor's envelope at
  any voltage</b>. Dropped onto honest actuators it collapses within 1.5 s.
  Warm-starting couldn't fix it (same lesson as the shuffle); training from
  scratch inside the envelope could.</p>

  <h2><span class="n">04</span> The battery verdict: 2S works, 3S wins — <b>3S it is</b></h2>
  <p>Same dash task, two supply voltages (16 episodes each; a finish = crossing
  2 m and standing upright 1 s later):</p>
  <div class="tblwrap">
    <table>
      <thead><tr><th>Policy</th><th>V</th><th>Flat</th><th>Median dash</th><th>+GoPro 154 g</th><th>10 mm bumps</th><th>GoPro + bumps</th><th>Model-error DR</th></tr></thead>
      <tbody>
        <tr><td class="name"><b>dash_11v1_hard</b></td><td>11.1</td>
          <td><span class="pill g">16/16</span></td><td>2.72 s</td>
          <td><span class="pill g">16/16</span></td><td><span class="pill g">16/16</span></td>
          <td><span class="pill g">16/16</span></td><td><span class="pill g">16/16</span></td></tr>
        <tr><td class="name">dash_7v4_hard</td><td>7.4</td>
          <td><span class="pill g">16/16</span></td><td>4.36 s</td>
          <td><span class="pill g">15/16</span></td><td><span class="pill g">16/16</span></td>
          <td><span class="pill a">12/16</span></td><td><span class="pill g">16/16</span></td></tr>
      </tbody>
    </table>
  </div>
  <figure style="margin:18px 0 6px">
    <img class="film" src="{dash7}" alt="Filmstrip of the 7.4-volt dash gait">
    <figcaption>dash_7v4_hard · the 2S gait — slower but grounded (no flight phase), arguably the better first-hardware candidate</figcaption>
  </figure>
  <p class="muted" style="margin-top:12px"><b>Decision made 07·11: 3S.</b> The
  tower was reworked around it — a 3S 850 mAh pack (~80 g, XT30) now
  tilt-loads through a window in the rear wall for tool-free swaps (peel the
  belt, tug the ribbon; the fly-in animation below shows the pack passing
  through the window). Torso inertia was rebuilt for the lighter pack and the
  dash policies re-verified on it: 16/16, median 2.67 s with the GoPro on.
  2S remains a tested fallback at every level.</p>

  <h2><span class="n">05</span> The camera rides on top</h2>
  <div class="card">
    <div class="cadgrid">
      {cad_img}
      <div>
        <p style="margin-bottom:10px">A GoPro MAX (154 g) now mounts on a printable
        three-prong base atop the tower — a bolt-on <b>crash fuse</b> that shears
        before the tower does. The driver board moved inside; total
        1043 g, CG +29 mm. The policy trains with the payload randomized 0–170 g,
        so <b>one policy handles camera-on and camera-off</b>.</p>
        <ul class="plain" style="font-size:15px">
          <li>Slots 3.2 mm — test-fit the MAX's fingers before printing everything.</li>
          <li>All 30 joint-sweep interference checks still pass.</li>
        </ul>
      </div>
    </div>
    <figure style="margin-top:18px">
      <img class="film" src="{flyin}" alt="Frames from the fly-in assembly animation">
      <figcaption>assembly fly-in — every part approaches along its real insertion path (full animation: build/v5/movies/assembly_flyin.mov)</figcaption>
    </figure>
  </div>

  <h2><span class="n">06</span> How it got here</h2>
  <ol class="timeline">
    <li>
      <h3>A Gymnasium env around the MuJoCo model</h3>
      <p>36-dim observation, actions as residual target angles around the
      standing pose. Reward: forward velocity + upright + alive − energy − jitter.</p>
      <span class="tag">day 1 · walker_env.py</span>
    </li>
    <li>
      <h3>Baseline PPO found the cheat, not the gait</h3>
      <p>Uncapped forward reward → a 1.3 m faceplant dive. Fixed by capping
      rewarded speed so a steady gait out-earns a lunge; domain randomization
      then hardened the walk against ±15% model error.</p>
      <figure style="margin:4px 0 12px">
        <img class="film" src="{lunge}" alt="Filmstrip of the robot lunging forward and falling">
        <figcaption>ppo_baseline · a forward dive, not a walk</figcaption>
      </figure>
      <span class="tag">day 1 · shaped_v2 → v6</span>
    </li>
    <li>
      <h3>The shuffle became a stride</h3>
      <p>Feet-air-time + single-support shaping restructured the gait (speed
      rose 0.53→0.79 m/s with the cap unchanged), and a per-episode procedural
      heightfield made it hold up on ±15 mm rough ground.</p>
      <div class="duo" style="margin:4px 0 12px">
        <figure><img class="film" src="{shuffle}" alt="Old shuffling gait">
          <figcaption>before — shaped_v6 shuffle</figcaption></figure>
        <figure><img class="film" src="{stride}" alt="New striding gait">
          <figcaption>after — terrain_v4 stride</figcaption></figure>
      </div>
      <span class="tag">day 2 · gait_v6 → terrain_v4</span>
    </li>
    <li>
      <h3>Honest muscles, real body, a stopwatch</h3>
      <p>CAD-true masses and mesh-derived inertia, the STS3215 torque–speed
      envelope, the GoPro payload, and the timed 2 m dash — the policies above.</p>
      <span class="tag">day 3 · dash_11v1_hard / dash_7v4_hard</span>
    </li>
    <li>
      <h3>Real senses, commands, and an honest reckoning</h3>
      <p>The robot lost every sensor it doesn't own (IMU-only observations),
      gained a command interface (velocity + yaw rate, zero = stand), survived
      an external review (pad-true feet, backlash, power metering) — and then
      a reframe landed: dash episodes end 1 s past the line, so <b>no policy
      had ever practiced walking 10 s</b>. Eight CPU runs failed to fix it;
      the write-up called scale the binding constraint.</p>
      <span class="tag">day 4–5 · imu_hard / cmd_11v2 / the wall</span>
    </li>
    <li>
      <h3>MJX at 2048 robots: the wall comes down</h3>
      <p>The env ported to JAX (parity 1e-11 vs the CPU engine), brax PPO on
      the RTX 4070 Ti, 150M hardened steps in 2h18m — and the first policy
      that walks, turns, pivots, and stands on command, confirmed by the CPU
      referee. Scale was the whole story.</p>
      <span class="tag">day 5 night · sim/mjx · mjx_cmd_v1</span>
    </li>
  </ol>

  <h2><span class="n">07</span> Open items</h2>
  <div class="card accent">
    <ul class="plain" style="margin:0">
      <li><s><b>Control latency</b> — the day-3 top risk.</s> Closed: the 0/16
      collapse was an artifact of a doubled whole-step delay; with sub-step
      modeling, realistic 2–5 ms latency barely registers. Latency-DR
      fine-tunes (<b>dash_11v1_hardlat3</b>: 28/32, median 2.72 s at 4 ms +
      GoPro; <b>dash_7v4_hardlat</b>: 32/32, 4.50 s) push the cliff to
      ~10–14 ms — beyond that it's a firmware call (run the loop on the
      ESP32), not a training problem. Details in docs/archive/2026-07-to-09-prototype-design-log.md §sub-step latency.</li>
      <li><s><b>2S or 3S</b> — the battery-bay decision above.</s> Decided: 3S,
      bay reworked for tool-free swap, order unblocked.</li>
      <li><b>Overnight (day 4):</b> the robot got its real sensor suite in sim.
      <b>dash_11v1_imu_hard</b> runs on encoders + a noisy BNO085 IMU only
      (no torso velocity/height — nothing measures them): 16/16 @ 2.28 s
      flat, 15/16 on terrain and at 6 ms latency, but <b>8–9/16 with the
      GoPro fixed at 154 g</b> — the realizable policy's one weak column.
      Fix candidates: an on-ESP32 velocity estimator fed as an observation,
      or payload-focused training.</li>
      <li><s><b>Stop-and-stand is an open problem.</b></s> <b>Solved</b> — by
      changing the question. Three dash_stop attempts each found a new
      reward exploit (all documented in docs/archive/2026-07-to-09-prototype-design-log.md); the fix was retiring the
      finish-line structure for <b>command-conditioned locomotion</b>
      (track a commanded velocity + yaw rate, where zero = stand). The
      command policy stands on command 8/8 with ~4 cm drift, from any
      start, even hardened with GoPro + latency. It also gives first
      <b>turning</b> capability: pivots track both directions
      (≈0.2 rad/s left / 0.1 right — the identical-parts gait turns left
      for free), walking turns left-only so far.</li>
      <li><s><b>Day-5 evening reframe: NO policy has ever walked 10 s.</b></s>
      <b>Resolved the same night</b> — the scale hypothesis was correct.
      mjx_cmd_v1 (150M GPU steps) walks the full 10 s and passes all six
      command scenarios in the CPU referee (section 01). Bigger feet are now
      optional insurance rather than a blocker; the 2 m dash remains the
      snappiest hardware demo.</li>
      <li><s><b>Command-mode walking hit an honest wall</b> (day 5).</s>
      <b>Resolved by scale</b>; the distillation plan is retired — one
      GPU-trained policy handles the whole command family. The day's
      metrics stack (wobble RMS, electrical watts) carried forward and
      referees every new policy. New soft spots to work: 1/8 walk-seed
      fall, wandering heading on straight walks (yaw kernel or heading
      term), pivot turn-rate authority unquantified.</li>
      <li><b>The 11.1 V gait still jogs</b> (flight phase); the grounded 7.4 V
      gait is the more sim-to-real-plausible first candidate.</li>
      <li><b>Repeated shoves</b> remain unsolved (unchanged from day 1).</li>
    </ul>
  </div>

  <hr class="rule">
  <p class="muted" style="font-size:14px">Every animation also exists as .mov/.mp4 next
  to its gif (macOS Preview doesn't animate gifs); the embedded clips above are
  cut from those reels into <code>sim/runs/_clips/</code> by
  <code>sim/build_report.py</code> — keep the folder beside the page when you
  copy it. Reproduce the headline:
  <code>cd sim &amp;&amp; python mjx/eval_ref.py --run mjx_cmd_v1 --video</code>
  · CPU-era policies: <code>python eval_policy.py --run-name dash_11v1_hard --render</code>
  · full write-up in <code>DESIGN.md</code> (history: <code>docs/archive/</code>) · CAD in <code>cad/</code>.</p>
</div>
"""

out = 'runs/night_summary.html'

# Recover legacy strips from the last committed page. The laptop->mira move
# (2026-08-02) brought loco_* runs only, so the July-era source gifs are gone
# from this machine -- but their rendered strips live in git. Any placeholder
# image in the fresh build gets swapped for the committed image with the same
# alt text, so republishing from mira never degrades the July sections.
import re, subprocess
def _imgs(html):
    return {m.group(2): m.group(1) for m in re.finditer(
        r'<img class="film" src="(data:image/png;base64,[^"]*)" alt="([^"]*)"',
        html)}
try:
    old = subprocess.run(
        ['git', 'show', 'HEAD:sim/runs/night_summary.html'],
        capture_output=True, text=True, check=True, timeout=GIT_TIMEOUT).stdout
    committed = _imgs(old)
    swapped = 0
    for alt, src in _imgs(HTML).items():
        if len(src) < 1000 and len(committed.get(alt, '')) >= 1000:
            HTML = HTML.replace(src + '" alt="' + alt,
                                committed[alt] + '" alt="' + alt)
            swapped += 1
    print(f"recovered {swapped} legacy strips from git")
except subprocess.CalledProcessError:
    print("no committed page to recover strips from")

with open(out, 'w') as f:
    f.write(HTML)
print("wrote", out, "|", len(HTML) // 1024, "KB")
