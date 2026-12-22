"""Two-stage spur gearbox, 6:1 (15/45 then 20/40), on bearings in a plate.

CompoundGearTrain meshes both stages by connect, so turning INPUT_ANGLE
turns the output 1/6 as far.

Run: python two_stage_gearbox.py  (or Play in the CADbuildr Prototype)
"""

from cadbuildr.foundation import show
from cadbuildr.robotics.mechanisms import CompoundGearTrain

INPUT_ANGLE = 30.0  # deg

gearbox = CompoundGearTrain(z1=15, z2=45, z3=20, z4=40, input_angle=INPUT_ANGLE)
show(gearbox)
