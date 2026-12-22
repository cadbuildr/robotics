"""Mechanism interface types and their mate rules.

* ``PivotTop(d)`` (top face around a pin hole, +Z up) <-> ``PivotBottom(d)``
  (bottom face around a pin hole, +Z down out of the face): a **revolute**
  joint about the pin, face to face, same pin diameter. Planar linkages stack
  layer on layer: a link's bottom pivot on the top pivot of the link (or
  ground) below it, so a loop closes when two stacks meet at the same height.
* ``SlideWay(width)`` (guide / rail face, +Z out, +X along the stroke... see
  below) <-> ``SlideShoe(width)`` (slider underside): a **slider** joint.
  The slide direction is the way anchor's +Z; the way's anchor sits on the
  rail top face with +Z along the stroke, so both interfaces use
  ``flip=False`` (the shoe frame equals the way frame, moved by ``offset``).

Pivot interfaces are not axisymmetric: the joint angle is the pose of the
link and the assembly check reports it (``moves``).
"""

from cadbuildr.foundation.interfaces import Interface, mate_rule

__all__ = ["PivotBottom", "PivotTop", "SlideShoe", "SlideWay"]


class PivotTop(Interface):
    """Top face of a pin joint (+Z out of the face, along the pin)."""

    PARAMS = ("d",)
    ROLE = "female"


class PivotBottom(Interface):
    """Bottom face of a pin joint (+Z out of the face, down the pin)."""

    PARAMS = ("d",)
    ROLE = "male"


class SlideWay(Interface):
    """A straight guide (+Z along the stroke, +X out of the bearing face)."""

    PARAMS = ("width",)
    ROLE = "female"


class SlideShoe(Interface):
    """The sliding face of a slider / follower (same frame as its way)."""

    PARAMS = ("width",)
    ROLE = "male"


@mate_rule(PivotBottom, PivotTop, joint="revolute", equal=["d"])
def pin_joint(bottom, top, ctx):
    """A link pinned onto the link (or ground) below it."""
    return None


@mate_rule(SlideShoe, SlideWay, joint="slider", flip=False, equal=["width"])
def slide_on_way(shoe, way, ctx):
    """A slider on its straight guide."""
    return None
