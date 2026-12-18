"""V3 MarineSat presentation notes. The licensed mesh is not edited.

The imported USS Marijem Bet visual is one merged actor, MarijemBetV3.
Its material slots are generic names (Color_*, mast_*, body). None is an
independent dome or radome section. Hiding a slot would hide other structure.
V3_MARINESAT_CONFIGURATION therefore hides nothing.
"""

CONFIGURATION = 'V3_MARINESAT_CONFIGURATION'


def v3_marinesat_configuration():
    return dict(
        name=CONFIGURATION,
        applied=False,
        hidden_sections=(),
        affects_v1=False,
        affects_v2=False,
        source_mesh_edited=False,
        reason=(
            'MarijemBetV3 is one merged mesh. Material slots have generic '
            'Color/mast/body names and no independent dome section.'
        ),
    )
