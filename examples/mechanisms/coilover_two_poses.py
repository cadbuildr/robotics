"""A 210 x 50 metric coilover at two travel poses: top-out and bottomed.

The shock stands on the clevis tab of a test bench. ``TRAVEL`` picks the
pose that is shown. The 12.7 mm eyelets carry 22.2 mm reducers; both poses are computed and printed (eye-to-eye,
installed spring length, rate and force of the stdlib EN 13906-1 spring).

Run: python coilover_two_poses.py  (or Play in the CADbuildr Prototype)
"""

from cadbuildr.foundation import (
    Assembly,
    Extrusion,
    Part,
    Point,
    Rectangle,
    Sketch,
    show,
)
from cadbuildr.robotics.mechanisms import Coilover
from cadbuildr.robotics.mechanisms._geom import disc, face

SIZE = "210x50"
POSES = (0.0, 50.0)  # top-out, bottomed (the full 50 mm stroke)
TRAVEL = POSES[1]  # the pose to show
TAB = 5.0  # clevis tab thickness
HARDWARE = 22.2  # reducer width = the frame clevis gap (the eye itself is 12.7)
HALF_EYE = HARDWARE / 2

for travel in POSES:
    s = Coilover(size=SIZE, travel=travel)
    print(
        f"travel {travel:>4.0f} mm: eye-to-eye {s.eye_to_eye:.0f} mm, spring {s.spring_length:.0f} mm, "
        f"rate {s.spring_rate:.0f} N/mm ({s.spring_rate_lbin:.0f} lb/in), "
        f"force {s.spring_force:.0f} N, spring OD {s.spring_od:.1f}"
    )

bench = Part()
disc(bench, -40.0, -30.0, 120.0)  # bench plate
sk = Sketch(bench.xy())
bench.add_operation(
    Extrusion(
        Rectangle.from_center_and_sides(Point(sk, -HALF_EYE - TAB / 2, 0.0), TAB, 30.0),
        15.0,
        -30.0,
    )
)
face(
    bench, "tab", (-HALF_EYE, 0.0, 0.0), z_axis=(1.0, 0.0, 0.0), x_axis=(0.0, 0.0, 1.0)
)
bench.paint("#8a9099")

rig = Assembly()
rig.ground(bench)
rig.connect(
    Coilover(size=SIZE, travel=TRAVEL, hardware_width=HARDWARE).interface(
        "eye_lower_face"
    ),
    bench.interface("tab"),
    name="shock",
)
show(rig)
