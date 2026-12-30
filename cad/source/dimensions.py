"""Body dimensions taken from the local SpotMicroAI V1.00 assembly, in mm."""

# Bounds of the four original exterior shell pieces, including nose and tail.
# Only the overall envelope is used. The new body has its own geometry.
BODY_LENGTH = 322.6311
BODY_WIDTH = 114.0
BODY_HEIGHT = 74.0
BODY_END = BODY_LENGTH / 2
BODY_SIDE = BODY_WIDTH / 2
# The new drivetrain uses centered stations, based on the 184.5 mm
# shoulder pitch along the reference frame. The cover is independent.
HIP_X = 92.25
CAMERA_SHIFT = 26.0
