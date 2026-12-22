"""Multi-leg posing, gait keyframes and resting a robot on its toes.

* :func:`apply_leg_poses` — ``{leg: (hip, knee)}`` (or ``(coxa, hip, knee)``)
  on a dict of :class:`~.legs.LegChain`; every angle is checked before any
  joint moves; legs left out go to 0.
* :class:`Gait` — named keyframes (each a leg pose table) with
  :func:`trot`, :func:`creep`, :func:`tripod` and :func:`wave` generators.
* :func:`floor_anchor` / :func:`ground_on_toes` — the floor plane under the
  lowest toes, as an anchor on the body, and re-grounding an assembly on it
  so the robot stands on the floor instead of hanging from its body.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from cadbuildr.foundation import make_anchor

__all__ = [
    "Gait",
    "apply_leg_poses",
    "creep",
    "floor_anchor",
    "ground_on_toes",
    "leg_joints",
    "tripod",
    "trot",
    "wave",
]

LegPose = Tuple[float, ...]


def leg_joints(chain: Any) -> List[Any]:
    """The servo joints of a leg chain, proximal first: ``[coxa,] hip, knee``."""
    coxa = getattr(chain, "coxa", None)
    return ([coxa] if coxa is not None else []) + [chain.hip, chain.knee]


def apply_leg_poses(legs: Mapping[str, Any], pose: Mapping[str, Sequence[float]]):
    """Pose several legs at once. ``pose[leg]`` lists one angle per joint of
    that leg (proximal first); omitted legs go to all-zero. Checks every
    angle (unknown legs, wrong arity, travel) before moving anything."""
    unknown = set(pose) - set(legs)
    if unknown:
        raise KeyError(f"unknown legs {sorted(unknown)}; known: {sorted(legs)}")
    plan = []
    for name, chain in legs.items():
        joints = leg_joints(chain)
        angles = tuple(pose.get(name, (0.0,) * len(joints)))
        if len(angles) != len(joints):
            raise ValueError(
                f"leg '{name}' has {len(joints)} joints; pose gives {len(angles)} angles"
            )
        for j, a in zip(joints, angles):
            j.check(a)
            plan.append((j, a))
    for j, a in plan:
        j.set(a)
    return legs


@dataclass
class Gait:
    """A named cycle of leg-pose keyframes (``{leg: angles}`` each)."""

    name: str
    keyframes: List[Dict[str, LegPose]] = field(default_factory=list)

    def __len__(self) -> int:
        return len(self.keyframes)

    def frame(self, i: int) -> Dict[str, LegPose]:
        return self.keyframes[i % len(self.keyframes)]

    def play(self, legs: Mapping[str, Any], i: int):
        """Apply keyframe ``i`` (wraps around)."""
        return apply_leg_poses(legs, self.frame(i))


def _cycle(
    groups: Sequence[Sequence[str]], phases: Dict[str, LegPose]
) -> List[Dict[str, LegPose]]:
    """One keyframe per (group, phase): the group lifts, swings forward and
    sets down while the others push back."""
    frames = []
    for g in groups:
        for ph in ("lift", "fwd", "stance"):
            f = {}
            for legs in groups:
                for leg in legs:
                    if leg in g:
                        f[leg] = phases[ph]
                    else:
                        f[leg] = phases["back"] if ph == "fwd" else phases["stance"]
            frames.append(f)
    return frames


def trot(
    stance: LegPose = (-30.0, 60.0),
    lift: LegPose = (-45.0, 90.0),
    stride: float = 15.0,
    legs: Sequence[str] = ("front_left", "front_right", "rear_left", "rear_right"),
) -> Gait:
    """Quadruped trot: diagonal pairs swing together (6 keyframes)."""
    fl, fr, rl, rr = legs
    ph = _phases(stance, lift, stride)
    return Gait("trot", _cycle([(fl, rr), (fr, rl)], ph))


def creep(
    stance: LegPose = (-30.0, 60.0),
    lift: LegPose = (-45.0, 90.0),
    stride: float = 15.0,
    legs: Sequence[str] = ("front_left", "rear_right", "front_right", "rear_left"),
) -> Gait:
    """Quadruped creep: one leg at a time, three always on the floor."""
    return Gait(
        "creep", _cycle([(leg,) for leg in legs], _phases(stance, lift, stride))
    )


def tripod(
    stance: LegPose = (0.0, -20.0, 60.0),
    lift: LegPose = (0.0, -40.0, 80.0),
    stride: float = 15.0,
    legs: Sequence[str] = ("l1", "l2", "l3", "r1", "r2", "r3"),
) -> Gait:
    """Hexapod tripod: l1 r2 l3 swing while r1 l2 r3 stand (6 keyframes)."""
    l1, l2, l3, r1, r2, r3 = legs
    return Gait(
        "tripod", _cycle([(l1, r2, l3), (r1, l2, r3)], _phases(stance, lift, stride))
    )


def wave(
    stance: LegPose = (0.0, -20.0, 60.0),
    lift: LegPose = (0.0, -40.0, 80.0),
    stride: float = 15.0,
    legs: Sequence[str] = ("l3", "l2", "l1", "r3", "r2", "r1"),
) -> Gait:
    """Hexapod wave: legs swing one at a time, rear to front."""
    return Gait("wave", _cycle([(leg,) for leg in legs], _phases(stance, lift, stride)))


def _phases(stance: LegPose, lift: LegPose, stride: float) -> Dict[str, LegPose]:
    """Swing the first "forward" joint (coxa for 3-DoF, hip for 2-DoF) by
    +/- stride/2 around the stance."""
    if len(stance) != len(lift):
        raise ValueError("stance and lift need the same number of joints")

    def shift(p: LegPose, d: float) -> LegPose:
        return (p[0] + d,) + tuple(p[1:])

    return {
        "stance": tuple(stance),
        "lift": tuple(lift),
        "fwd": shift(stance, stride / 2.0),
        "back": shift(stance, -stride / 2.0),
    }


# ── Floor contact ───────────────────────────────────────────────────────────


def _pos_in(asm: Any, anchor: Any) -> Tuple[np.ndarray, np.ndarray]:
    from cadbuildr.foundation.compute_functions import tf_in_component
    from cadbuildr.foundation.math_utils import quaternion_rotate_vector

    t, q = tf_in_component(anchor.frame, asm)
    cols = [quaternion_rotate_vector(q, e) for e in np.eye(3)]
    return np.array(t, float), np.array(cols, float).T


def _support_plane(
    pts: np.ndarray, center: np.ndarray
) -> Tuple[np.ndarray, np.ndarray]:
    """(point, unit normal pointing up toward the body) of the plane every
    point lies on or above. Up is body +Z. Prefers the triple whose triangle
    holds the body centre (stable stance), else the flattest."""
    up = np.array([0.0, 0.0, 1.0])
    best = None
    for a, b, c in itertools.combinations(range(len(pts)), 3):
        n = np.cross(pts[b] - pts[a], pts[c] - pts[a])
        ln = np.linalg.norm(n)
        if ln < 1e-6:
            continue
        n = n / ln
        if n @ up < 0:
            n = -n
        if n @ up < 0.2:
            continue
        d = (pts - pts[a]) @ n
        if d.min() < -1e-6:
            continue
        # centre inside the triangle (projected along n)?
        p = center - ((center - pts[a]) @ n) * n
        tri = [pts[a], pts[b], pts[c]]
        signs = [np.cross(tri[(k + 1) % 3] - tri[k], p - tri[k]) @ n for k in range(3)]
        inside = all(s >= -1e-6 for s in signs) or all(s <= 1e-6 for s in signs)
        score = (0 if inside else 1, -(n @ up))
        if best is None or score < best[0]:
            best = (score, pts[a], n)
    if best is not None:
        return best[1], best[2]
    # Collinear / two-point contact (diagonal legs): pitch about body Y only
    # through the lowest front and rear points.
    front = pts[pts[:, 0] >= center[0]]
    rear = pts[pts[:, 0] < center[0]]
    if len(front) == 0 or len(rear) == 0:
        low = pts[np.argmin(pts[:, 2])]
        return low, up
    f = front[np.argmin(front[:, 2])]
    r = rear[np.argmin(rear[:, 2])]
    pitch = math.atan2(f[2] - r[2], f[0] - r[0])
    n = np.array([-math.sin(pitch), 0.0, math.cos(pitch)])
    return r, n


def floor_anchor(
    asm: Any,
    body: Any,
    toes: Sequence[Any],
    *,
    toe_radius: float = 0.0,
    center: Optional[Sequence[float]] = None,
    name: str = "floor",
):
    """An anchor on ``body`` lying in the floor under the lowest ``toes``
    (anchors of the posed feet): +Z up toward the body, origin under the body
    centre (``center``, body coordinates, default its origin), X along the
    body's X. ``toe_radius`` drops it by a toe pad radius."""
    if len(toes) < 2:
        raise ValueError("floor_anchor needs at least two toe anchors")
    bt, br = _pos_in(asm, _body_ref(body))
    inv = br.T
    pts = np.array([inv @ (_pos_in(asm, t)[0] - bt) for t in toes])
    c = np.array(center if center is not None else (0.0, 0.0, 0.0), float)
    p0, n = _support_plane(pts, c)
    origin = c - ((c - p0) @ n) * n - toe_radius * n
    x = np.array([1.0, 0.0, 0.0])
    x = x - (x @ n) * n
    return body.add_anchor(
        make_anchor(name, tuple(origin), z_axis=tuple(n), x_axis=tuple(x))
    )


def _body_ref(body: Any) -> Any:
    """An anchor at the body's origin (added once) to read its pose."""
    for a in body.anchors:
        if a.name.value == "_origin":
            return a
    return body.add_anchor(make_anchor("_origin", (0.0, 0.0, 0.0)))


def ground_on_toes(
    asm: Any,
    body: Any,
    toes: Sequence[Any],
    *,
    toe_radius: float = 0.0,
    center: Optional[Sequence[float]] = None,
) -> Any:
    """Rest ``asm`` on the floor under its lowest toes.

    The first call grounds ``body`` by a floor anchor (call it instead of
    ``asm.ground(body)``, before connecting the rest, then again after each
    re-pose); later calls move that ground to the new floor and re-place
    everything. Returns the floor anchor."""
    joint = asm.__dict__.get("_floor_ground_joint")
    k = asm.__dict__.get("_floor_count", 0) + 1
    object.__setattr__(asm, "_floor_count", k)
    if joint is None:
        anchor = body.add_anchor(make_anchor(f"floor_{k}", (0.0, 0.0, 0.0)))
        asm.ground(anchor)
        object.__setattr__(asm, "_floor_ground_joint", asm.joints[-1])
        return anchor
    anchor = floor_anchor(
        asm, body, toes, toe_radius=toe_radius, center=center, name=f"floor_{k}"
    )
    joint.child_anchor = anchor
    joint.resolve()
    return anchor
