# Supported sensor installation

The initial editor supports the IMU in vessel-body-fixed slots: origin, deck and
pedestal. Position comes from the slot; orientation accepts roll/pitch/yaw up to
60 degrees each. Slot markers are selectable in the real 3D scene. Moving AZ/EL
frame placement is explicitly NOT YET MODELED and cannot be executed.

The sensor uses rigid-point acceleration: origin acceleration plus alpha cross r
plus omega cross (omega cross r). Angular rate and acceleration rotate into
sensor axes. The existing tilt estimate is transformed back for the controller
using its existing ideal yaw aid. Zero installation preserves the old path.

The analytical test with omega=(0,0,2), alpha=(0,0,3), r=(1,0,0) gives a specific
force difference (-4,3,0). A 90-degree yaw rotates (1,0,0) gyro truth to (0,-1,0).
These are software kinematics checks, not measured IMU validation. The illustrative
origin marker may be offset visually for visibility; slot transforms are the
authoritative physics inputs.
