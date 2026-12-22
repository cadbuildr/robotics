"""Planar linkages built from :class:`~cadbuildr.robotics.mechanisms.links.Link` parts.

Every linkage is a connect sequence on pivot interfaces (no positions): the
ground link is grounded, each moving link pins onto the link below it, and
the last pin **closes the loop** (``connect`` checks the two stacks meet, so a
wrong kinematic solution fails loudly). The pose input (``crank_angle``, deg)
is solved in :mod:`cadbuildr.robotics.mechanisms.kinematics` and written into the
revolute joints; ``set_pose(deg)`` moves a built linkage the same way.

Stacking: ground link z = 0..t; crank and rocker on top of it (t..2t); the
coupler on top of the crank (2t..3t), whose far pin lands on the rocker's top
face (2t) -> the loop closes at the same height.
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Literal, Optional, Tuple

from cadbuildr.foundation import (
    Assembly,
    BoolParameter,
    Connection,
    FloatParameter,
    PinSlotJoint,
    StringParameter,
)
from cadbuildr.foundation.library import Num
from cadbuildr.robotics._library import assembly

from .kinematics import (
    MechanismError,
    coupler_point_xy,
    fourbar_coupler_curve,
    fourbar_pose,
    fourbar_velocity_ratio,
    grashof,
    watt_linkage,
    slider_crank_pose,
    transmission_angle,
)
from .links import SlideGuide, SliderBlock, Yoke, link_for

__all__ = ["FourBar", "ScissorLift", "ScotchYoke", "SliderCrank", "ToggleClamp"]


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _point(xy) -> Optional[Tuple[float, float]]:
    if xy is None:
        return None
    x, y = float(xy[0]), float(xy[1])
    return (x, y) if abs(x) > 1e-9 or abs(y) > 1e-9 else None


class _FourBarBase:
    """Shared four-bar build / pose logic (ground pivots A at the origin, D
    on +X). Not a library item; mixed into :class:`FourBar` and
    :class:`ToggleClamp`."""

    def _build_fourbar(
        self,
        ground,
        crank,
        coupler,
        rocker,
        crank_angle,
        branch,
        width,
        thickness,
        pin,
        points: Optional[Dict[str, Any]] = None,
        roles: Optional[Dict[str, str]] = None,
    ) -> None:
        self.grashof = grashof(ground, crank, coupler, rocker)
        self.branch = branch
        self.lengths = dict(
            ground=float(ground),
            crank=float(crank),
            coupler=float(coupler),
            rocker=float(rocker),
        )
        pose = self._solve(float(crank_angle))
        w, t, d = float(width), float(thickness), float(pin)
        points = {k: _point(v) for k, v in (points or {}).items()}
        roles = {
            "ground": "ground",
            "crank": "crank",
            "coupler": "coupler",
            "rocker": "rocker",
            **(roles or {}),
        }
        links = {}
        for name in ("ground", "crank", "coupler", "rocker"):
            links[name] = link_for(
                roles[name],
                self.lengths[name],
                w + 4 if name == "ground" else w,
                t,
                d,
                coupler_point=points.get(name),
            )
            links[name].name = StringParameter(value=name)
        self.points = points
        g = links["ground"]
        self.ground(g)
        angles = self._joint_angles(pose)
        self.pose_joints: Dict[str, Any] = {}
        self.pose_joints["crank"] = self.connect(
            links["crank"].interface("a_bottom"),
            g.interface("a_top"),
            angle=angles["crank"],
        ).joint
        self.pose_joints["coupler"] = self.connect(
            links["coupler"].interface("a_bottom"),
            links["crank"].interface("b_top"),
            angle=angles["coupler"],
        ).joint
        self.pose_joints["rocker"] = self.connect(
            links["rocker"].interface("a_bottom"),
            g.interface("b_top"),
            angle=angles["rocker"],
        ).joint
        # Loop closure: coupler pin C onto the rocker tip (checked).
        self.connect(
            links["coupler"].interface("b_bottom"), links["rocker"].interface("b_top")
        )
        self.links = links
        self.pose = pose
        self.crank_angle = float(crank_angle)

    def _solve(self, crank_angle_deg: float):
        L = self.lengths
        return fourbar_pose(
            L["ground"],
            L["crank"],
            L["coupler"],
            L["rocker"],
            math.radians(crank_angle_deg),
            self.branch,
        )

    @staticmethod
    def _joint_angles(pose) -> Dict[str, float]:
        return {
            "crank": _wrap(pose.theta2),
            "coupler": _wrap(pose.theta3 - pose.theta2),
            "rocker": _wrap(pose.theta4),
        }

    @property
    def transmission_angle_deg(self) -> float:
        return math.degrees(transmission_angle(self.pose))

    @property
    def velocity_ratio(self) -> float:
        """Rocker / crank angular velocity at the current pose."""
        L = self.lengths
        return fourbar_velocity_ratio(self.pose, L["crank"], L["rocker"])

    @property
    def mechanical_advantage(self) -> float:
        """Output / input torque at the current pose (inf at a toggle)."""
        v = self.velocity_ratio
        return math.inf if abs(v) < 1e-12 else abs(1.0 / v)

    def coupler_point_position(self) -> Tuple[float, float]:
        """Current (x, y) of the coupler point (the coupler pin B if none)."""
        return coupler_point_xy(self.pose, self.points.get("coupler") or (0.0, 0.0))

    def coupler_curve(self, samples: int = 72) -> List[Tuple[float, float, float]]:
        """``[(crank_angle_deg, x, y), ...]`` of the coupler point over the
        crank's reachable range (does not move the model)."""
        L = self.lengths
        pts = fourbar_coupler_curve(
            L["ground"],
            L["crank"],
            L["coupler"],
            L["rocker"],
            self.points.get("coupler") or (0.0, 0.0),
            self.branch,
            samples,
        )
        return [(math.degrees(a), x, y) for a, x, y in pts]

    def set_pose(self, crank_angle_deg: float) -> None:
        """Re-solve at a new crank angle (deg) and move the links."""
        pose = self._solve(float(crank_angle_deg))
        for name, value in self._joint_angles(pose).items():
            self.pose_joints[name].set_angle(value)
        self.pose = pose
        self.crank_angle = float(crank_angle_deg)


_WATT = watt_linkage(rocker=50, coupler=40)


@assembly(
    category="Linkages",
    name="Four-bar linkage",
    description="Crank, coupler and rocker pinned on a ground link; Grashof-classified, solved at the crank angle input (open or crossed branch), loop closed by connect.",
    configurations={
        "Crank-rocker": dict(ground=100, crank=30, coupler=90, rocker=70),
        "Double-crank (drag link)": dict(ground=30, crank=60, coupler=80, rocker=70),
        "Double-rocker": dict(
            ground=100, crank=70, coupler=30, rocker=80, crank_angle=70
        ),
        "Chebyshev straight-line": dict(
            ground=100,
            crank=125,
            coupler=50,
            rocker=125,
            crank_angle=70,
            coupler_point=25,
            branch="crossed",
        ),
        "Watt straight-line": dict(
            ground=round(_WATT["ground"], 3),
            crank=_WATT["crank"],
            coupler=_WATT["coupler"],
            rocker=_WATT["rocker"],
            crank_angle=round(_WATT["crank_angle_deg"], 3),
            coupler_point=_WATT["coupler_point"],
        ),
    },
)
class FourBar(_FourBarBase, Assembly):
    """Four-bar linkage (ground pivots A at the origin and D on +X).

    Attributes after build: ``grashof`` (classification), ``pose`` (solved
    angles), ``pose_joints`` ({"crank", "coupler", "rocker"} revolute joints),
    ``links``. ``set_pose(deg)`` re-solves and moves every link.

    Args:
        ground: distance between the two ground pivots A and D.
        crank: input link length (on A).
        coupler: floating link length (crank pin B to rocker pin C).
        rocker: output link length (on D).
        crank_angle: input pose, degrees from the ground line.
        branch: assembly branch (open = uncrossed).
        coupler_point: optional coupler point along the coupler (0 = none), mm from B.
        coupler_offset: coupler point offset perpendicular to the coupler.
        width: link bar width.
        thickness: link thickness (one layer).
        pin: pin diameter.
    """

    def __init__(
        self,
        ground: Num(min=10, max=500, step=1) = 100,
        crank: Num(min=5, max=500, step=1) = 30,
        coupler: Num(min=5, max=500, step=1) = 90,
        rocker: Num(min=5, max=500, step=1) = 70,
        crank_angle: Num(min=-360, max=360, step=1, unit="deg") = 45,
        branch: Literal["open", "crossed"] = "open",
        coupler_point: Num(min=-300, max=600, step=1) = 0,
        coupler_offset: Num(min=-300, max=300, step=1) = 0,
        width: Num(min=4, max=40, step=1) = 12,
        thickness: Num(min=1, max=12, step=0.5) = 4,
        pin: Num(min=1, max=12, step=0.5) = 4,
    ):
        self._build_fourbar(
            ground,
            crank,
            coupler,
            rocker,
            crank_angle,
            branch,
            width,
            thickness,
            pin,
            points={"coupler": (coupler_point, coupler_offset)},
        )


@assembly(
    category="Linkages",
    name="Slider-crank",
    description="Crank and connecting rod driving a slider block along a straight guide (piston / pump kinematics); pose = crank angle, loop closed by connect.",
    configurations={
        "Short stroke": dict(crank=20, rod=70),
        "Long rod": dict(crank=30, rod=140),
    },
)
class SliderCrank(Assembly):
    """In-line slider-crank on a :class:`SlideGuide`.

    Attributes: ``stroke``, ``pose`` (slider x, rod angle), ``pose_joints``
    ({"crank", "rod", "slider"}). ``set_pose(deg)`` moves it.

    Args:
        crank: crank radius (stroke = 2 x crank).
        rod: connecting rod length (pin to pin).
        crank_angle: input pose, degrees.
        width: link bar width.
        thickness: link thickness (one layer; the slider block is one layer high).
        pin: pin diameter.
    """

    def __init__(
        self,
        crank: Num(min=5, max=200, step=1) = 30,
        rod: Num(min=10, max=600, step=1) = 90,
        crank_angle: Num(min=-360, max=360, step=1, unit="deg") = 30,
        width: Num(min=4, max=40, step=1) = 12,
        thickness: Num(min=1, max=12, step=0.5) = 4,
        pin: Num(min=1, max=12, step=0.5) = 4,
    ):
        crank, rod = float(crank), float(rod)
        w, t, d = float(width), float(thickness), float(pin)
        self.crank_length, self.rod_length = crank, rod
        pose = slider_crank_pose(crank, rod, math.radians(float(crank_angle)))
        guide = SlideGuide(
            length=crank + rod + crank + 40 + w,
            width=max(2 * w, 24.0),
            height=t,
            back=crank + w,
            pin=d,
            way_width=w + 4,
        )
        self.ground(guide)
        crank_link = link_for("crank", crank, w, t, d)
        rod_link = link_for("coupler", rod, w, t, d)
        block = SliderBlock(length=2 * w, width=w + 8, height=t, pin=d, way_width=w + 4)
        self.pose_joints: Dict[str, Any] = {}
        angles = self._joint_angles(pose)
        self.pose_joints["crank"] = self.connect(
            crank_link.interface("a_bottom"),
            guide.interface("pivot_top"),
            angle=angles["crank"],
        ).joint
        self.pose_joints["rod"] = self.connect(
            rod_link.interface("a_bottom"),
            crank_link.interface("b_top"),
            angle=angles["rod"],
        ).joint
        self.pose_joints["slider"] = self.connect(
            block.interface("shoe"), guide.interface("way"), offset=pose.x
        ).joint
        # Loop closure: rod end onto the slider pivot (checked).
        self.connect(rod_link.interface("b_bottom"), block.interface("pivot_top"))
        self.links = {
            "guide": guide,
            "crank": crank_link,
            "rod": rod_link,
            "slider": block,
        }
        self.pose = pose
        self.stroke = 2 * crank
        self.crank_angle = float(crank_angle)

    @staticmethod
    def _joint_angles(pose) -> Dict[str, float]:
        return {"crank": _wrap(pose.theta), "rod": _wrap(pose.phi - pose.theta)}

    def set_pose(self, crank_angle_deg: float) -> None:
        """Re-solve at a new crank angle (deg) and move crank, rod and slider."""
        pose = slider_crank_pose(
            self.crank_length, self.rod_length, math.radians(float(crank_angle_deg))
        )
        for name, value in self._joint_angles(pose).items():
            self.pose_joints[name].set_angle(value)
        self.pose_joints["slider"].set_offset(pose.x)
        self.pose = pose
        self.crank_angle = float(crank_angle_deg)


@assembly(
    category="Linkages",
    name="Scotch yoke",
    description="Crank pin in a slotted yoke: rotation to pure harmonic sliding (x = r cos angle); pin-in-slot loop closed by a checked connection.",
    configurations={"r20": dict(crank=20), "r40": dict(crank=40)},
)
class ScotchYoke(Assembly):
    """Scotch yoke on a :class:`SlideGuide`. ``set_pose(deg)`` moves crank
    and yoke; ``yoke_x`` is the yoke position.

    Args:
        crank: crank radius (stroke = 2 x crank).
        crank_angle: input pose, degrees.
        thickness: link layer thickness.
        pin: crank pin diameter.
    """

    def __init__(
        self,
        crank: Num(min=5, max=150, step=1) = 30,
        crank_angle: Num(min=-360, max=360, step=1, unit="deg") = 30,
        thickness: Num(min=1, max=12, step=0.5) = 4,
        pin: Num(min=1, max=12, step=0.5) = 4,
    ):
        r, t, d = float(crank), float(thickness), float(pin)
        w = 12.0
        guide = SlideGuide(
            length=4 * r + 120,
            width=max(2 * w, 24.0),
            height=t,
            back=r + w,
            pin=d,
            way_width=w + 4,
        )
        crank_link = link_for("crank", r, w, t, d)
        yoke = Yoke(crank=r, pin=d, layer=t, rod_length=2 * r + 60, way_width=w + 4)
        for p, name in ((guide, "guide"), (crank_link, "crank"), (yoke, "yoke")):
            p.name = StringParameter(value=name)
        self.ground(guide)
        theta = math.radians(float(crank_angle))
        self.pose_joints: Dict[str, Any] = {}
        self.pose_joints["crank"] = self.connect(
            crank_link.interface("a_bottom"), guide.interface("pivot_top"), angle=theta
        ).joint
        self.pose_joints["yoke"] = self.connect(
            yoke.interface("shoe"), guide.interface("way"), offset=r * math.cos(theta)
        ).joint
        # Loop: the crank pin rides the yoke slot (pin-in-slot, checked).
        self.slot_joint = PinSlotJoint(
            parent_anchor=yoke.anchor("slot"),
            child_anchor=crank_link.anchor("b_top"),
            offset=FloatParameter(value=r * math.sin(theta)),
            flip=BoolParameter(value=False),
        )
        self.add_connection(
            Connection(name=StringParameter(value="pin-in-slot"), joint=self.slot_joint)
        )
        self.crank_length = r
        self.links = {"guide": guide, "crank": crank_link, "yoke": yoke}
        self.crank_angle = float(crank_angle)

    @property
    def yoke_x(self) -> float:
        return self.pose_joints["yoke"].offset.value

    def set_pose(self, crank_angle_deg: float) -> None:
        """Turn the crank; the yoke slides to ``crank x cos(angle)``."""
        theta = math.radians(float(crank_angle_deg))
        self.pose_joints["crank"].set_angle(theta)
        self.pose_joints["yoke"].set_offset(self.crank_length * math.cos(theta))
        self.slot_joint.offset = FloatParameter(
            value=self.crank_length * math.sin(theta)
        )
        self.crank_angle = float(crank_angle_deg)


def toggle_angle_deg(
    ground: float, crank: float, coupler: float, rocker: float
) -> float:
    """Crank angle (deg, open branch) at which crank and coupler line up
    (the toggle / dead point): |AC| = crank + coupler."""
    reach = crank + coupler
    cos_a = (reach**2 + ground**2 - rocker**2) / (2 * reach * ground)
    if not -1.0 <= cos_a <= 1.0:
        raise MechanismError(
            "these links never reach a toggle (crank + coupler cannot line up)"
        )
    return math.degrees(math.acos(cos_a))


@assembly(
    category="Linkages/Clamps",
    name="Toggle clamp",
    description="Hold-down toggle clamp: handle, link and clamp arm as an over-centre four-bar; reports the toggle angle, whether the handle is past it (locked) and the clamping mechanical advantage.",
    configurations={
        "Clamped (over centre)": dict(handle_angle=33),
        "Open": dict(handle_angle=-50),
    },
)
class ToggleClamp(_FourBarBase, Assembly):
    """Toggle clamp (four-bar: base = ground, handle = crank, link = coupler,
    clamp arm = rocker with the spindle at ``spindle_reach`` past its pin).

    ``toggle_angle`` is the handle angle where handle and link line up;
    ``over_center`` is True past it (the clamp locks: pushing on the arm
    drives the handle against its stop); ``mechanical_advantage`` grows
    without bound toward the toggle.

    Args:
        handle_angle: handle (crank) angle, degrees.
        base: ground pivot distance.
        handle: handle pivot-to-link-pin length.
        link: link length.
        arm: clamp arm pivot-to-link-pin length.
        handle_reach: handle grip extension past its link pin.
        spindle_reach: spindle position along the arm past its link pin.
        thickness: link thickness.
    """

    def __init__(
        self,
        handle_angle: Num(min=-180, max=180, step=0.5, unit="deg") = 33,
        base: Num(min=20, max=300, step=1) = 60,
        handle: Num(min=5, max=150, step=1) = 20,
        link: Num(min=10, max=300, step=1) = 50,
        arm: Num(min=10, max=300, step=1) = 35,
        handle_reach: Num(min=0, max=300, step=1) = 60,
        spindle_reach: Num(min=0, max=300, step=1) = 45,
        thickness: Num(min=1, max=12, step=0.5) = 4,
    ):
        self.toggle_angle = toggle_angle_deg(base, handle, link, arm)
        self._build_fourbar(
            base,
            handle,
            link,
            arm,
            handle_angle,
            "open",
            10,
            thickness,
            4,
            points={
                "crank": (float(handle) + float(handle_reach), 6.0),
                "rocker": (float(arm) + float(spindle_reach), -8.0),
            },
        )

    @property
    def over_center(self) -> bool:
        """True when the handle is past the toggle (crank and link lines
        crossed over: the clamp holds by itself)."""
        return self.crank_angle > self.toggle_angle

    def spindle_position(self) -> Tuple[float, float]:
        """(x, y) of the spindle (clamp tip) at the current pose."""
        x, y = self.points["rocker"]
        c, s = math.cos(self.pose.theta4), math.sin(self.pose.theta4)
        return (self.lengths["ground"] + x * c - y * s, x * s + y * c)


@assembly(
    category="Linkages/Lifts",
    name="Scissor lift",
    description="N-stage scissor lift standing on a slide guide: pairs of crossed arms pinned at their middles, a slider for the free foot, a platform on top; the lift angle input sets the height (N x arm x sin(angle)); every middle pin closes a checked loop.",
    configurations={
        "3 stages": dict(stages=3, lift_angle=30),
        "Low (2 stages)": dict(stages=2, lift_angle=15),
        "Tall (4 stages)": dict(stages=4, lift_angle=50, arm_length=100),
    },
)
class ScissorLift(Assembly):
    """Scissor lift in the guide's XZ plane (the guide stands up: its +Y is
    the lift's +Z). Arms ``A_i`` rise to the right from the fixed foot, arms
    ``B_i`` to the left from the sliding foot; ``height`` = ``stages x
    arm_length x sin(lift_angle)``; ``set_pose(deg)`` moves it.

    Args:
        lift_angle: arm angle from horizontal, degrees.
        stages: number of crossed pairs.
        arm_length: arm pivot-to-pivot length.
        width: arm width.
        thickness: arm thickness.
        pin: pin diameter.
    """

    def __init__(
        self,
        lift_angle: Num(min=5, max=80, step=0.5, unit="deg") = 30,
        stages: Num(min=1, max=8, step=1, integer=True, unit=None) = 3,
        arm_length: Num(min=20, max=1000, step=1) = 120,
        width: Num(min=4, max=60, step=1) = 10,
        thickness: Num(min=1, max=20, step=0.5) = 4,
        pin: Num(min=1, max=20, step=0.5) = 4,
    ):
        n, L = int(stages), float(arm_length)
        w, t, d = float(width), float(thickness), float(pin)
        theta = self._check_angle(float(lift_angle))
        guide = SlideGuide(
            length=L + 3 * w + 20, width=w + 10, height=t, back=w, pin=d, way_width=w
        )
        guide.name = StringParameter(value="base")
        foot = SliderBlock(length=2 * w, width=w + 6, height=t, pin=d, way_width=w)
        foot.name = StringParameter(value="sliding_foot")
        self.ground(guide.anchor("bottom"), rot_deg=(-90.0, 0.0, 0.0))
        self.n_stages, self.arm_length = n, L
        self.arm_joints: List[Any] = []  # (joint, kind) in build order
        self.foot_joint = self.connect(
            foot.interface("shoe"), guide.interface("way"), offset=L * math.cos(theta)
        ).joint
        arms_a, arms_b = [], []
        for i in range(n):
            a = link_for("crank", L, w, t, d, coupler_point=(L / 2, 0.0))
            b = link_for("rocker", L, w, t, d, coupler_point=(L / 2, 0.0))
            a.name = StringParameter(value=f"arm_a{i + 1}")
            b.name = StringParameter(value=f"arm_b{i + 1}")
            if i == 0:
                ja = self.connect(a.interface("a_bottom"), guide.interface("pivot_top"))
                jb = self.connect(b.interface("a_bottom"), foot.interface("pivot_top"))
                kinds = ("a0", "b0")
            else:
                ja = self.connect(
                    a.interface("a_bottom"), arms_b[-1].interface("b_top")
                )
                jb = self.connect(
                    b.interface("a_bottom"), arms_a[-1].interface("b_top")
                )
                kinds = ("a", "b")
            self.arm_joints += [(ja.joint, kinds[0]), (jb.joint, kinds[1])]
            self._apply(theta, only=self.arm_joints[-2:])
            # Middle pin: the upper arm's bottom onto the lower arm's top.
            if i % 2 == 0:
                self.connect(b.interface("p_bottom"), a.interface("p_top"))
            else:
                self.connect(a.interface("p_bottom"), b.interface("p_top"))
            arms_a.append(a)
            arms_b.append(b)
        deck = link_for("ground", L, w + 6, t, d)
        deck.name = StringParameter(value="platform")
        self.platform_joint = self.connect(
            deck.interface("a_bottom"), arms_b[-1].interface("b_top")
        ).joint
        self.arm_joints.append((self.platform_joint, "deck"))
        self._apply(theta, only=self.arm_joints[-1:])
        self.arms_a, self.arms_b, self.platform, self.base = arms_a, arms_b, deck, guide
        self.lift_angle = float(lift_angle)

    @staticmethod
    def _check_angle(deg: float) -> float:
        if not 5.0 <= deg <= 80.0:
            raise MechanismError(
                f"scissor lift angle {deg:g} deg outside 5..80 (arms would "
                "lock flat or stand up)"
            )
        return math.radians(deg)

    @staticmethod
    def _relative(kind: str, theta: float) -> float:
        return {
            "a0": theta,
            "b0": math.pi - theta,
            "a": 2 * theta - math.pi,
            "b": math.pi - 2 * theta,
            "deck": theta - math.pi,
        }[kind]

    def _apply(self, theta: float, only=None) -> None:
        for joint, kind in only if only is not None else self.arm_joints:
            joint.set_angle(_wrap(self._relative(kind, theta)))

    @property
    def height(self) -> float:
        """Platform pivot height above the fixed foot pivot."""
        return self.n_stages * self.arm_length * math.sin(math.radians(self.lift_angle))

    def set_pose(self, lift_angle_deg: float) -> None:
        """Set the arm angle (deg): moves the sliding foot and every arm."""
        theta = self._check_angle(float(lift_angle_deg))
        self.foot_joint.set_offset(self.arm_length * math.cos(theta))
        self._apply(theta)
        self.lift_angle = float(lift_angle_deg)
