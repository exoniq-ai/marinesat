"""Antenna presentation modes. Visual visibility only. AZ/EL are not changed."""

ENGINEERING_OPEN = 'ANTENNA_ENGINEERING_OPEN'
RADOME_MODE = 'ANTENNA_RADOME'


def visibility(mode):
    if mode == ENGINEERING_OPEN:
        return dict(radome_visible=False, mechanism_visible=True)
    if mode == RADOME_MODE:
        return dict(radome_visible=True, mechanism_visible=False)
    raise ValueError('Unknown antenna presentation mode')


def maritime_presentation():
    """Closed radome. The open mechanism is not drawn on top of it."""
    return RADOME_MODE
