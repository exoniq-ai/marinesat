"""Presentation fill light policy. Visual only. Not a solar ephemeris.

The light is isolated to the generic satellite meshes. Earth, orbit lines,
the ocean, the vessel, and the antenna stay on the default lighting channel.
"""

CLASSIFICATION = (
    'VISUAL_ONLY',
    'GENERIC_GEO_COMMUNICATION_SATELLITE_VISUAL',
    'NOT_PHYSICAL_TURKSAT_5B_GEOMETRY',
)
FILL_AFFECTS = ('SAT_GEO', 'SAT_LEO')
FILL_EXCLUDES = (
    'SAT_EARTH',
    'SAT_ATMOSPHERE',
    'SAT_ORBIT',
    'SAT_EQUATOR',
    'SAT_STARS',
    'PARAMETER_LINKED_VISUAL_OCEAN',
    'MarijemBetV3',
    'ANTENNA',
)
FILL_CHANNEL = 1
