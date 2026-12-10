"""
XIANG walking: a statically stable "intermittent crawl" for a 4-legged robot with 2 joints per leg.

Elephant style: a planted leg stays (almost) straight and only swings at the hip like a pendulum, so the
body bobs a few mm instead of the knees doing all the work. The knee bends only to lift a foot while it
swings forward. `crouch` is how much shorter than fully straight a planted leg is (mm).

One cycle (forward):
    lean forward -> lift rear-left, swing it forward, put it down -> lean back
    lean back    -> lift front-left, swing it forward, put it down -> lean forward
    body glides forward half a stride (all four feet on the ground)
    ... same for rear-right and front-right ... body glides forward again.

Why the lean: the legs can only swing forward and back (no sideways joint), and with a foot lifted the
robot stands on a triangle of 3 feet whose long edge runs right under the body's centre. Before a REAR
foot lifts, the planted feet push back so the body moves forward over the front feet; before a FRONT foot
lifts, the body moves back. check() measures how far inside the triangle the centre stays (the
"stability margin") for every lift and refuses a gait that would tip.

Coordinates per leg, relative to its hip axis: x forward (toward the head), z up, millimetres.
Joint angles from home: + hip = foot forward, + knee = shin swings forward. robot_config.json "sign"
maps these to each servo (left and right legs are mirror images).
"""
import math

# Geometry measured 2026-12-09 from Nancy's latest full assembly ("Assembly 5", the built robot): hip axis
# 20.5 mm below the body origin, knee 74.5 mm below the hip, foot sole 74.3 mm below the knee, straight under
# it. (The old numbers, 85 / 82 / 10 mm forward and hips 100 x 92 mm, came from the earlier XIANG-007 design.)
THIGH = 74.5               # hip axis to knee axis
SHIN = 74.3                # knee axis to the foot sole, along the shin
FOOT_FWD = 0.0             # the foot sits this far forward of the shin line
LS = math.hypot(SHIN, FOOT_FWD)                  # effective shin, knee to foot contact
BETA = math.atan2(FOOT_FWD, SHIN)                # its angle from the shin line
HIP_X, TRACK_Y = 86.25, 57.0                     # hips 172.5 mm apart fore-aft, feet 113 to 115 mm apart side to side
HIPS = {"FL": (HIP_X, TRACK_Y), "FR": (HIP_X, -TRACK_Y), "RL": (-HIP_X, TRACK_Y), "RR": (-HIP_X, -TRACK_Y)}
LEGS = ("FL", "FR", "RL", "RR")

DEFAULTS = dict(stride=30.0, lift=15.0, lean=15.0, crouch=1.0, speed=0.5,
                t_lean=0.6, t_lift=0.35, t_swing=0.6, t_body=1.0, dt=0.1)


class GaitError(Exception):
    pass


def fk(hip_deg, knee_deg):
    """Joint angles (deg from home) -> foot (x, z) relative to the hip."""
    th = math.radians(hip_deg)
    ph = th + math.radians(knee_deg) + BETA
    kx, kz = THIGH * math.sin(th), -THIGH * math.cos(th)
    return kx + LS * math.sin(ph), kz - LS * math.cos(ph)


KNEE_BEND = "forward"       # which way knees bend to lift a foot: "forward" (shin swings forward) or "back"


def ik(x, z, bend=None):
    """Foot (x, z) relative to the hip -> (hip_deg, knee_deg) from home.
    bend "back": knee points forward, shin swings back (like a person). "forward": the opposite."""
    bend = bend or KNEE_BEND
    d = math.hypot(x, z)
    if d > THIGH + LS - 0.5:
        raise GaitError(f"foot ({x:.0f}, {z:.0f}) mm is out of the leg's reach ({THIGH + LS:.0f} mm)")
    if d < abs(THIGH - LS) + 1:
        raise GaitError(f"foot ({x:.0f}, {z:.0f}) mm is too close to the hip")
    alpha = math.atan2(x, -z)                                    # hip -> foot direction, from straight down
    gamma = math.acos((THIGH ** 2 + d ** 2 - LS ** 2) / (2 * THIGH * d))
    th = alpha + gamma if bend == "back" else alpha - gamma
    kx, kz = THIGH * math.sin(th), -THIGH * math.cos(th)
    ph = math.atan2(x - kx, -(z - kz))                           # knee -> foot direction
    return math.degrees(th), math.degrees(ph - BETA - th)


def margin(feet_x, lifted, cog=(0.0, 0.0)):
    """Stability margin (mm) with `lifted` in the air: distance from the body centre to the nearest edge
    of the triangle of the other three feet. feet_x: {leg: x relative to its NEUTRAL foot spot}."""
    pts = [(HIPS[l][0] + FOOT_FWD + feet_x[l], HIPS[l][1]) for l in LEGS if l != lifted]
    best = float("inf")
    for i in range(3):
        (x1, y1), (x2, y2), (x3, y3) = pts[i], pts[(i + 1) % 3], pts[(i + 2) % 3]
        cr = lambda px, py: (x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)
        side = 1 if cr(x3, y3) > 0 else -1
        best = min(best, side * cr(*cog) / math.hypot(x2 - x1, y2 - y1))
    return best


def keyframes(p, cycles, _offset=None):
    """List of (duration_s, {leg: (x_rel, lifted_mm)}) keyframes. x_rel is relative to the leg's
    neutral foot spot (straight under the hip); lifted_mm is how high the foot is."""
    S, L, k = p["stride"], p["lean"], 1.0 / p["speed"]
    if _offset is None:              # first pass: find the range each foot covers, then centre it on its hip
        fr, _ = keyframes(p, 1, _offset={l: 0.0 for l in LEGS})
        _offset = {}
        for l in LEGS:
            xs = [pos[l][0] for _, pos in fr]
            _offset[l] = -(max(xs) + min(xs)) / 2
    start = {"FL": 0.0, "FR": S / 2, "RL": -S / 2, "RR": 0.0}
    f = {l: start[l] + _offset[l] for l in LEGS}
    z = {l: 0.0 for l in LEGS}
    frames = [(0.0, {l: (f[l], 0.0) for l in LEGS})]
    margins = []

    def snap(t):
        frames.append((t * k, {l: (f[l], z[l]) for l in LEGS}))

    for _ in range(cycles):
        for kind, leg in (("swing", "RL"), ("swing", "FL"), ("body", None),
                          ("swing", "RR"), ("swing", "FR"), ("body", None)):
            if kind == "body":
                for l in LEGS:
                    f[l] -= S / 2
                snap(p["t_body"])
                continue
            lean = L if leg[0] == "R" else -L        # rear lift: body forward; front lift: body back
            for l in LEGS:
                f[l] -= lean
            snap(p["t_lean"])
            margins.append((leg, margin(f, leg)))
            z[leg] = p["lift"]
            snap(p["t_lift"])
            f[leg] += S
            snap(p["t_swing"])
            z[leg] = 0.0
            snap(p["t_lift"])
            for l in LEGS:
                f[l] += lean
            snap(p["t_lean"])
    return frames, margins


def interpolate(frames, dt):
    """Turn keyframes into evenly spaced samples (every dt s), smooth start and stop of each segment."""
    out = [frames[0][1]]
    for (_, a), (dur, b) in zip(frames, frames[1:]):
        n = max(1, round(dur / dt))
        for i in range(1, n + 1):
            s = i / n
            s = s * s * (3 - 2 * s)                  # smoothstep: no jerk at the ends
            out.append({l: (a[l][0] + (b[l][0] - a[l][0]) * s, a[l][1] + (b[l][1] - a[l][1]) * s) for l in LEGS})
    return out


def plan(params=None, cycles=2):
    """Build the walk. Returns dict(samples=[{leg: (hip_deg, knee_deg)}], dt, margins, extremes).
    Raises GaitError if any foot is out of reach."""
    p = dict(DEFAULTS)
    p.update({k: float(v) for k, v in (params or {}).items() if k in DEFAULTS and v is not None})
    frames, margins = keyframes(p, int(cycles))
    samples = []
    ext = {}
    reach = THIGH + LS - max(0.6, p["crouch"])        # planted-leg length, hip to foot
    for pos in interpolate(frames, p["dt"]):
        row = {}
        for l, (x, lift) in pos.items():
            fx = FOOT_FWD + x
            if abs(fx) >= reach - 1:
                raise GaitError(f"{l}: foot {fx:.0f} mm from under the hip is out of reach; shorten the stride or lean")
            h, kn = ik(fx, -math.sqrt(reach ** 2 - fx ** 2) + lift)
            row[l] = (h, kn)
            for name, v in (("hip", h), ("knee", kn)):
                lo, hi = ext.get((l, name), (v, v))
                ext[(l, name)] = (min(lo, v), max(hi, v))
        samples.append(row)
    return dict(samples=samples, dt=p["dt"], margins=margins, params=p,
                extremes={f"{l}_{n}": v for (l, n), v in ext.items()},
                seconds=len(samples) * p["dt"],
                distance_mm=p["stride"] * int(cycles))


def check(walk, servos, min_margin=5.0):
    """Problems that should stop the walk from starting (list of strings; empty = OK).
    servos: robot_config servos with home/min/max/sign."""
    probs = []
    worst = min((m for _, m in walk["margins"]), default=99)
    if worst < min_margin:
        probs.append(f"balance margin only {worst:.1f} mm when a foot lifts (need {min_margin:.0f}). "
                     "Increase the lean or shorten the stride.")
    for j, (lo, hi) in walk["extremes"].items():
        s = servos[j]
        if "sign" not in s:
            probs.append(f"{j}: direction unknown (no 'sign' in robot_config.json)")
            continue
        if not s["holdable"]:
            probs.append(f"{j}: locked")
            continue
        for v in (lo, hi):
            servo = s["home"] + s["sign"] * v
            if not s["min"] - 0.5 <= servo <= s["max"] + 0.5:
                probs.append(f"{j}: needs {v:+.1f} deg from home, outside its safe range "
                             f"({(s['min'] - s['home']) * s['sign']:+.0f} to {(s['max'] - s['home']) * s['sign']:+.0f} "
                             "in walking direction)")
                break
    return probs


def to_servo(walk_row, servos):
    """{leg: (hip, knee)} -> {joint: servo angle}."""
    out = {}
    for l, (h, k) in walk_row.items():
        for name, v in (("hip", h), ("knee", k)):
            j = f"{l}_{name}"
            out[j] = servos[j]["home"] + servos[j]["sign"] * v
    return out


if __name__ == "__main__":
    # self-check: forward and inverse kinematics agree, and print the default walk's numbers
    for x, z in ((10, -167.0), (40, -155), (-30, -150), (50, -135)):
        if math.hypot(x, z) < THIGH + LS - 0.5:
            h, k = ik(x, z)
            fx, fz = fk(h, k)
            assert abs(fx - x) < 0.01 and abs(fz - z) < 0.01, (x, z, fx, fz)
    w = plan(cycles=1)
    print(f"one cycle: {w['seconds']:.1f} s, {w['distance_mm']:.0f} mm -> {w['distance_mm'] / w['seconds'] / 10:.2f} cm/s")
    print("margins (mm):", [(l, round(m, 1)) for l, m in w["margins"]])
    for j, (lo, hi) in sorted(w["extremes"].items()):
        print(f"  {j:8s} {lo:+6.1f} .. {hi:+6.1f} deg from home")


# ======================================================================================================
# Elephant walk: all four legs move all the time (no stops), lateral sequence, pillar legs, fore-aft rock
# ======================================================================================================
# How a real elephant walks, and how XIANG copies it:
#   * never stops: the body glides forward at a steady speed while the legs take turns
#   * lateral sequence: rear left, front left, rear right, front right, a quarter cycle apart
#   * high duty factor: each foot is on the ground most of the cycle (beta about 0.8), so 3 or 4 feet
#     are always down and only one is ever in the air
#   * pillar legs: a planted leg stays almost straight and the body rolls over it
#   * rocking: XIANG's legs only swing forward and back, so it cannot sway sideways like an elephant.
#     Instead the body rocks fore and aft in rhythm: forward while a rear foot is up, back while a front
#     foot is up, holding there during the short swing (otherwise the narrow 92 mm track would tip).

ELEPHANT = dict(stride=30.0, lift=15.0, rock_rear=35.0, rock_front=15.0, beta=0.85, lag=0.25, period=5.0,
                crouch=1.0, speed=1.0, dt=0.1, cog_y=0.0, foot_shift=0.0, settle=0.0, box=0.0, front_shift=0.0, knee_lift=0.0, knee_up=0.0)
# rock_rear: how far the body moves forward while a rear foot is up; rock_front: how far back while a front
# foot is up. Unequal is better (2026-11-17 search: 35 / 15 gives 19 mm margin vs 12 mm for 25 / 25).
# cog_y: how far the weight centre sits to the LEFT (mm, + = left), used only to report balance margins.


def _ss(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3 - 2 * u)


STRIDE = dict(ELEPHANT, stride=50.0, knee_lift=40.0, rock_rear=31.0, rock_front=21.0, front_shift=21.0,
              foot_shift=5.0, beta=0.85, settle=0.04, box=0.25, period=6.0)
# Long-stride walk (2026-12-09), after the elephant walk "slid in place" on the ground. Same lateral sequence
# (rear left, front left, rear right, front right). Tuned with the measured Assembly 5 geometry, inside the
# joint limits (FL hip -20..+40, other hips +-40, knees +-60):
#   * knee-fold swing (knee_lift): the knee folds to lift the foot while the hip carries it forward. A
#     Cartesian "straight up" lift needs the hip to swing far back; with the real geometry the old elephant
#     walk asked the FL hip for -25 deg and the rear hips for -43 deg, past their limits, so the panel clipped
#     them and the feet scuffed. A scuffing foot pulls the body back as much as the planted feet push it on.
#   * stride 50 mm (was 30) with rocking 31 / 21 mm: more of each foot's travel goes into moving forward.
#   * front_shift 21 mm: front feet further forward, rear feet further back, a longer base.
#   * settle 0.04: the body finishes each rock before a foot lifts, to allow for the motors' lag.
# Planned: 50 mm per 6 s cycle (0.83 cm/s), balance margin 14 mm, swing clearance 15 mm. The knees' +-60 deg
# limit is what caps the clearance: allowing them 75 deg would roughly let the foot clear 21 mm.

def _elephant_offsets(lag):
    return {"RL": 0.0, "FL": lag, "RR": 0.5, "FR": 0.5 + lag}


def _rock(t, off, beta, amp_rear, amp_front=None, settle=0.0):
    """Body position (mm, + = forward over the feet) at cycle fraction t.
    settle: fraction of the cycle the body holds still BEFORE each foot lifts (and after it lands), so the
    motors (about 0.2 s behind the plan on the ground) have really finished rocking before a foot leaves."""
    amp_front = amp_rear if amp_front is None else amp_front
    ev = sorted(((o + beta) % 1.0, (amp_rear if l[0] == "R" else -amp_front)) for l, o in off.items())
    sw = 1 - beta
    for k, (s0, v) in enumerate(ev):
        d = (t - s0) % 1.0
        if d <= sw:
            return v
        n_s, n_v = ev[(k + 1) % 4]
        gap = (n_s - s0) % 1.0
        if d < gap:
            a, b = sw + settle, gap - settle
            if b <= a:
                a, b = sw, gap
            return v + (n_v - v) * _ss((d - a) / (b - a))
    return 0.0


def _swing(u, S, lift, box):
    """Swing foot path, u = 0..1 through the swing. box = 0: the old arc (forward and up at once).
    box > 0: lift straight up first, then carry forward high, then put straight down (box = the share of
    the swing spent going up, and again coming down). A foot that rises before it moves cannot scuff."""
    if box <= 0:
        return -S / 2 + S * _ss(u), lift * math.sin(math.pi * u)
    up = _ss(u / box) if u < box else (_ss((1 - u) / box) if u > 1 - box else 1.0)
    return -S / 2 + S * _ss((u - box * 0.8) / (1 - 1.6 * box)), lift * up


DIAGONAL = dict(ELEPHANT, beta=0.75, rock_rear=0.0, rock_front=0.0, period=4.0, lift=25.0, foot_shift=25.0)
# lift 25 mm (2026-11-17): at 15 mm the swinging pair scraped the floor while the robot tipped onto it, and
# a foot scraping forward pushes the body BACKWARD (Nancy saw it walk backward). foot_shift 25 mm forward keeps
# the front-left hip inside its -20 deg limit with the bigger lift.
# Diagonal pairs (Nancy's idea, 2026-11-17): front-left + rear-right step together, then front-right + rear-left.
# Same footfall pairs as the Lecture 5 trot, but slow and with all four feet down between the pairs.
# While a pair is up the robot stands on a diagonal LINE, so balance is dynamic (not checked statically):
# keep the swing short (beta 0.75 = each pair in the air a quarter of the cycle).


def _diagonal_offsets(beta):
    first = (0.05 - beta) % 1.0              # front-left + rear-right lift first, shortly after the start
    return {"FL": first, "RR": first, "FR": (first + 0.5) % 1.0, "RL": (first + 0.5) % 1.0}


def plan_diagonal(params=None, cycles=2):
    p = dict(DIAGONAL)
    p.update({k: float(v) for k, v in (params or {}).items() if k in DIAGONAL and v is not None})
    w = plan_elephant(p, cycles, _diagonal=True)
    w["margins"] = []                        # two feet down at times: balance is dynamic, not checked
    return w


def plan_stride(params=None, cycles=2):
    p = dict(STRIDE)
    p.update({k: float(v) for k, v in (params or {}).items() if k in STRIDE and v is not None})
    return plan_elephant(p, cycles)


def plan_elephant(params=None, cycles=2, _diagonal=False):
    p = dict(ELEPHANT)
    p.update({k: float(v) for k, v in (params or {}).items() if k in ELEPHANT and v is not None})
    S, beta, T = p["stride"], p["beta"], p["period"] / p["speed"]
    off = _diagonal_offsets(beta) if _diagonal else _elephant_offsets(p["lag"])
    reach = THIGH + LS - max(0.6, p["crouch"])
    n = int(round(cycles * T / p["dt"]))
    samples, ext, worst = [], {}, {l: float("inf") for l in LEGS}
    low_clear = float("inf")
    for i in range(n + 1):
        t = (i * p["dt"] / T) % 1.0 if i < n else 0.0
        body = _rock(t, off, beta, p["rock_rear"], p["rock_front"], p["settle"])
        xs, lifted, row = {}, [], {}
        for l, o in off.items():
            phi = (t - o) % 1.0
            if phi < beta:
                x, z = S / 2 - S * phi / beta, 0.0
            else:
                x, z = _swing((phi - beta) / (1 - beta), S, p["lift"], p["box"])
            shift = p["foot_shift"] + (p["front_shift"] if l[0] == "F" else -p["front_shift"])
            xs[l] = x - body + shift
            bend = "back" if p["knee_up"] > 0 else None
            if p["knee_up"] > 0 and phi >= beta:
                # Animal-style step (Nancy, 2026-12-09): the knee lifts UP first (hip swings forward, shin
                # folds back, foot rises), then the leg reaches forward and the foot comes down ahead.
                u = (phi - beta) / (1 - beta)
                a = _stance_joints(-S / 2 - body + shift, reach, "back")
                b = _stance_joints(S / 2 - body + shift, reach, "back")
                lift_u = _ss(u / 0.4)                       # 0 -> 1 over the first 40%: knee comes up
                reach_u = _ss((u - 0.35) / 0.45)            # leg reaches forward from 35% to 80%
                down_u = _ss((u - 0.6) / 0.4)               # knee unfolds and the foot goes down, last 40%
                h = a[0] + (b[0] - a[0]) * reach_u + p["knee_up"] * 0.5 * (lift_u - down_u)
                kn = a[1] + (b[1] - a[1]) * reach_u - p["knee_up"] * (lift_u - down_u)
                fxz = fk(h, kn)
                xs[l] = fxz[0] - FOOT_FWD
                lifted.append(l)
                if 0.15 < u < 0.85:
                    low_clear = min(low_clear, fxz[1] + reach)
                row[l] = (h, kn)
                for name, v in (("hip", h), ("knee", kn)):
                    lo, hi = ext.get((l, name), (v, v))
                    ext[(l, name)] = (min(lo, v), max(hi, v))
                continue
            if p["knee_lift"] > 0 and phi >= beta:
                # Swing in JOINT space: the hip swings the leg forward while the knee folds and unfolds.
                # A Cartesian "straight up" lift needs the hip to swing far back first, past XIANG's hip
                # limits; folding the knee lifts the foot without that. Body holds still during a swing.
                u = (phi - beta) / (1 - beta)
                a, b = _stance_joints(-S / 2 - body + shift, reach), _stance_joints(S / 2 - body + shift, reach)
                bump = _ss(u / p["box"]) if u < p["box"] else (_ss((1 - u) / p["box"]) if u > 1 - p["box"] else 1.0)
                s_h = _ss((u - p["box"] * 0.6) / (1 - 1.2 * p["box"]))
                h = a[0] + (b[0] - a[0]) * s_h
                kn = a[1] + (b[1] - a[1]) * s_h + p["knee_lift"] * bump
                fxz = fk(h, kn)
                xs[l] = fxz[0] - FOOT_FWD
                lifted.append(l)
                clear = fxz[1] + reach
                if 0.15 < u < 0.85:
                    low_clear = min(low_clear, clear)
                row[l] = (h, kn)
                for name, v in (("hip", h), ("knee", kn)):
                    lo, hi = ext.get((l, name), (v, v))
                    ext[(l, name)] = (min(lo, v), max(hi, v))
                continue
            if z > 0.5:
                lifted.append(l)
            fx = FOOT_FWD + xs[l]
            if abs(fx) >= reach - 1:
                raise GaitError(f"{l}: foot {fx:.0f} mm from under the hip is out of reach; "
                                "shorten the stride or the rock")
            h, kn = ik(fx, -math.sqrt(reach ** 2 - fx ** 2) + z, bend)
            row[l] = (h, kn)
            for name, v in (("hip", h), ("knee", kn)):
                lo, hi = ext.get((l, name), (v, v))
                ext[(l, name)] = (min(lo, v), max(hi, v))
        if len(lifted) == 1:
            worst[lifted[0]] = min(worst[lifted[0]], margin(xs, lifted[0], cog=(0.0, p["cog_y"])))
        elif len(lifted) > 1:
            worst[lifted[0]] = min(worst[lifted[0]], -99.0)       # two feet up: not statically stable
        samples.append(row)
    return dict(samples=samples, dt=p["dt"], params=p, margins=[(l, m) for l, m in worst.items() if m < 1e8],
                extremes={f"{l}_{k}": v for (l, k), v in ext.items()}, seconds=n * p["dt"],
                distance_mm=S * cycles, clearance_mm=None if low_clear == float("inf") else low_clear)


def _stance_joints(x, reach, bend=None):
    fx = FOOT_FWD + x
    if abs(fx) >= reach - 1:
        raise GaitError(f"foot {fx:.0f} mm from under the hip is out of reach; shorten the stride or the rock")
    return ik(fx, -math.sqrt(reach ** 2 - fx ** 2), bend)


# ======================================================================================================
# Open-loop sine gaits (Lecture 5): theta = theta0 + s * A * sin(w t + b)
# ======================================================================================================
# theta0 = each servo's home, s = its sign (left/right mirror), A = amplitude, w = 2 pi f, b = phase.
# Hip makes the stride:  hip  = A_hip  * sin(w t + b)
# Knee lifts the foot:   knee = A_knee * max(0, sin(w t + b + knee_phase))   (knee_phase +90 or -90 deg)
# A gait is only the table of hip phases b (Hildebrand 1989; crawl after McGhee & Frank 1968).
# A sine gives duty factor 0.5, so the crawl here is only an approximation (see the lecture).

PHASES = {
    "pronk": {"FL": 0, "FR": 0, "RL": 0, "RR": 0},
    "bound": {"FL": 0, "FR": 0, "RL": 180, "RR": 180},
    "pace":  {"FL": 0, "FR": 180, "RL": 0, "RR": 180},
    "trot":  {"FL": 0, "FR": 180, "RL": 180, "RR": 0},
    "crawl": {"FL": 0, "FR": 180, "RL": 90, "RR": 270},
}
SINE = dict(freq=0.5, a_hip=10.0, a_knee=20.0, knee_phase=90.0, knee_dir=1.0, dt=0.05)


def plan_sine(gait_name, params=None, cycles=3):
    if gait_name not in PHASES:
        raise GaitError(f"unknown gait '{gait_name}' (choose {', '.join(PHASES)})")
    p = dict(SINE)
    p.update({k: float(v) for k, v in (params or {}).items() if k in SINE and v is not None})
    w = 2 * math.pi * p["freq"]
    n = int(round(cycles / p["freq"] / p["dt"]))
    samples, ext = [], {}
    for i in range(n + 1):
        t = i * p["dt"]
        row = {}
        for l, b_deg in PHASES[gait_name].items():
            b = math.radians(b_deg)
            h = p["a_hip"] * math.sin(w * t + b)
            k = p["knee_dir"] * p["a_knee"] * max(0.0, math.sin(w * t + b + math.radians(p["knee_phase"])))
            row[l] = (h, k)
            for name, v in (("hip", h), ("knee", k)):
                lo, hi = ext.get((l, name), (v, v))
                ext[(l, name)] = (min(lo, v), max(hi, v))
        samples.append(row)
    return dict(samples=samples, dt=p["dt"], params=p, margins=[], gait=gait_name,
                extremes={f"{l}_{k}": v for (l, k), v in ext.items()}, seconds=n * p["dt"],
                distance_mm=None)


# ======================================================================================================
# Step walk (2026-12-09): one leg at a time, with a slow lean between steps. Knee lifts UP, leg reaches
# forward, foot goes down. The body stays level (all planted feet at the same height).
# ======================================================================================================
# Why it replaces the Long-stride walk on the ground: that walk squeezed the fore-aft rock into ~0.1 s
# between steps (a lurch that tipped XIANG over) and, like the elephant walk, held "pillar" legs at fixed
# length, so feet far forward or back sat a few mm higher than the others and the body tilted.
# Here every phase is a separate, slow move:
#   1. lean: all four feet down, the body slides (over t_lean s) to where the three feet that stay down
#      hold it, and also moves forward by a quarter stride
#   2. lift: the knee comes up (hip swings forward, shin folds back), foot rises `knee_up` deg worth
#   3. reach: the leg swings forward while the foot is high
#   4. place: the knee unfolds and the foot goes down in front
# Order: rear left, front left, rear right, front right (the lateral sequence slow quadrupeds use).
# Planned with the defaults: 2 cycles in 23 s, about 58 mm forward (0.25 cm/s), balance margin >= 14 mm,
# swinging foot >= 15 mm off the floor, hips -18..+36 deg, knees -13..-48 deg (knees bend the "back" way:
# the knee points forward like a person's, so lifting the knee brings the foot up behind it).

STEP = dict(stride=50.0, height=140.0, pillar=147.8, knee_up=40.0, min_margin=15.0, back_allow=30.0, spread=0.0,
            t_lean=1.2, t_lift=0.5, t_reach=0.7, t_place=0.5, speed=1.0, dt=0.05)
# height: hip axis to the floor (mm); the legs are 148.8 mm long fully straight. pillar > 0 replaces it: planted
# legs keep this length (hip to sole) instead of a level body.
# min_margin: how far inside the triangle of the 3 planted feet the body centre must be before a foot lifts.
# back_allow: how far (mm) the body may slide BACK to get there before a front foot lifts.
# spread: front feet planted this far ahead of their hips and rear feet this far behind, for a longer base.


def _xz_joints(x, z, bend="back"):
    """Planted foot at x. z < 0: a fixed body height (level body). z > 0: a pillar leg of that length (the
    body bobs a few mm, as an elephant's does, but the legs stay near straight so the knee has room to lift)."""
    if z > 0:
        if abs(FOOT_FWD + x) >= z - 1:
            raise GaitError(f"foot {x:.0f} mm from under the hip is out of reach")
        z = -math.sqrt(z ** 2 - (FOOT_FWD + x) ** 2)
    return ik(FOOT_FWD + x, z, bend)


def plan_step(params=None, cycles=2):
    p = dict(STEP)
    p.update({k: float(v) for k, v in (params or {}).items() if k in STEP and v is not None})
    S, k = p["stride"], 1.0 / p["speed"]
    H = p["pillar"] if p["pillar"] > 0 else -p["height"]       # passed to _xz_joints as z
    hipx = {l: HIPS[l][0] for l in LEGS}
    home = {l: hipx[l] + (p["spread"] if l[0] == "F" else -p["spread"]) for l in LEGS}
    order = ("RL", "FL", "RR", "FR")
    # world foot x at the start: staggered so each leg steps S from a quarter-cycle-old position
    feet = {l: home[l] + S / 2 - S * (i + 1) / 4 for i, l in enumerate(order)}
    feet = {l: v - S / 8 for l, v in feet.items()}
    body = 0.0
    key = []                     # (duration, body_x, {leg: ("plant", x_world) or ("swing", u, x0, x1)})

    def rel(l, xw, bx):
        return xw - bx - hipx[l]

    def margin_at(bx, lifted):
        return margin({l: feet[l] - bx - HIPS[l][0] - FOOT_FWD for l in LEGS}, lifted)

    key.append((0.0, body, {l: ("plant", feet[l]) for l in LEGS}))
    margins = []
    for _ in range(int(cycles)):
        for l in order:
            target = body + S / 4
            cands = [target + d / 2 for d in range(int(-2 * (S / 4 + p["back_allow"])), 121)]
            ok = [c for c in cands if margin_at(c, l) >= p["min_margin"]]
            if ok:
                bx = min(ok, key=lambda c: abs(c - target))
            else:
                bx = max(cands, key=lambda c: margin_at(c, l))
            margins.append((l, margin_at(bx, l)))
            body = bx
            key.append((p["t_lean"] * k, body, {q: ("plant", feet[q]) for q in LEGS}))
            x0 = feet[l]
            x1 = body + hipx[l] + (home[l] - hipx[l]) + S / 2
            for ph, t in (("lift", p["t_lift"]), ("reach", p["t_reach"]), ("place", p["t_place"])):
                key.append((t * k, body, {**{q: ("plant", feet[q]) for q in LEGS if q != l},
                                          l: (ph, x0, x1)}))
            feet[l] = x1
    samples, ext = [], {}
    low_clear = float("inf")
    prev = key[0]
    for dur, bx1, legs in key[1:]:
        bx0 = prev[1]
        n = max(1, round(dur / p["dt"]))
        for i in range(1, n + 1):
            s = _ss(i / n)
            bx = bx0 + (bx1 - bx0) * s
            row = {}
            for l in LEGS:
                st = legs[l]
                if st[0] == "plant":
                    h, kn = _xz_joints(rel(l, st[1], bx), H)
                else:
                    ph, x0, x1 = st
                    a, b = _xz_joints(rel(l, x0, bx), H), _xz_joints(rel(l, x1, bx), H)
                    up = p["knee_up"]
                    if ph == "lift":         # knee comes up: hip forward, shin folds back
                        h, kn = a[0] + up * 0.5 * s, a[1] - up * s
                    elif ph == "reach":      # leg swings forward with the foot high
                        h = a[0] + up * 0.5 + (b[0] - a[0]) * s
                        kn = a[1] - up + (b[1] - a[1]) * s
                    else:                    # knee unfolds, foot goes down
                        h, kn = b[0] + up * 0.5 * (1 - s), b[1] - up * (1 - s)
                    fx, fz = fk(h, kn)
                    if ph == "reach":
                        floor = -math.sqrt(H ** 2 - min(fx ** 2, H ** 2 - 1)) if H > 0 else H
                        low_clear = min(low_clear, fz - floor)
                row[l] = (h, kn)
                for name, v in (("hip", h), ("knee", kn)):
                    lo, hi = ext.get((l, name), (v, v))
                    ext[(l, name)] = (min(lo, v), max(hi, v))
            samples.append(row)
        prev = (dur, bx1, legs)
    secs = len(samples) * p["dt"]
    return dict(samples=samples, dt=p["dt"], params=p, margins=margins, clearance_mm=low_clear,
                extremes={f"{l}_{n}": v for (l, n), v in ext.items()}, seconds=secs,
                distance_mm=body)
