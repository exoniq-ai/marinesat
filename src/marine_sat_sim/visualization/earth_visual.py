"""Geographic Earth presentation asset. VISUAL_ONLY. Not an orbit or chart solver.

The ellipse shader EARTH_POLISH_20260923D is retired and is not the presentation path.
"""

CLASSIFICATION = ('VISUAL_ONLY',)
RETIRED_SHADERS = ('EARTH_POLISH_20260923D',)
PRODUCT = 'Blue Marble: Next Generation'
DATASET = 'December, Blue Marble Next Generation w/ Topography and Bathymetry'
SOURCE_URL = (
    'https://eoimages.gsfc.nasa.gov/images/imagerecords/73000/73909/'
    'world.topo.bathy.200412.3x5400x2700.jpg'
)
VISIBLE_EARTH = (
    'https://visibleearth.nasa.gov/images/73909/'
    'december-blue-marble-next-generation-w-topography-and-bathymetry'
)
PRODUCER = 'Reto Stöckli, NASA Earth Observatory, NASA Goddard Space Flight Center'
ATTRIBUTION = 'NASA Earth Observatory'
REUSE = (
    'NASA Visible Earth: images are free to reuse, including commercially, '
    'unless a copyright holder is named. Blue Marble Next Generation asks for '
    'the credit "NASA Earth Observatory". This file names no separate copyright holder.'
)
RETRIEVED = '2026-09-24'
WIDTH = 5400
HEIGHT = 2700
SHA256 = 'a9f0088972dee0254610af851c4d6838ca3f2cf79176987e0a5713e2c15ec042'
SOURCE_FILE = (
    r'D:\MarineSat_Unreal\Projects\MarineSatVisualizer\Content\MarineSat\Earth\source'
    r'\world.topo.bathy.200412.3x5400x2700.jpg'
)
ASSET_TEXTURE = '/Game/MarineSat/Earth/T_BlueMarbleNG_200412'
CLOUDS = None
NIGHT_LIGHTS = None
# Fixed presentation sun in the render frame. Not a solar ephemeris.
PRESENTATION_SUN = (0.55, 0.22, 0.18)
# Minimum geographic brightness on the shadow side. Presentation only.
NIGHT_FLOOR = 0.20
EARTH_MATERIAL = 'M_EarthReadability20260924'
ATMOSPHERE_MATERIAL = 'M_EarthAtmosphere20260924'
ORIENTATION = dict(
    projection='equirectangular',
    left_edge='longitude -180 degrees',
    center='longitude 0, prime meridian',
    top='latitude +90, north pole',
    bottom='latitude -90, south pole',
    seam='longitude 180 degrees, texture u=0 and u=1',
    mesh_plus_x='ECEF +X, longitude 0, texture u=0.5',
    mesh_plus_y='ECEF +Y, longitude +90, texture u=0.75',
    mesh_plus_z='ECEF +Z, north pole, texture v=0',
    extra_yaw_deg=0,
)
ATMOSPHERE = dict(
    method='additive_fresnel_shell',
    radius_scale=1.025,
    ray_tracing=False,
    sunlit_limb='stronger',
    dark_limb='subtle',
)
SATELLITE_VISUAL = 'GENERIC_GEO_COMMUNICATION_SATELLITE_VISUAL'
V3_SOURCE_SHA256 = '65ab12bddd6ef5ad3a0f7a7a409617e21f7aabd48198185bb5964592ff1d9ba0'
V3_SOURCE_MESH = (
    r'D:\MarineSat_Unreal\Projects\MarineSatVisualizer\Content\MarineSat\Vessels\MarijemBet'
    r'\USS_Marijem_Bet_baked_zup_cm\StaticMeshes\USS_Marijem_Bet_baked_zup_cm.uasset'
)
