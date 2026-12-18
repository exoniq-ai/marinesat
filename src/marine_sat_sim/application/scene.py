"""Explicit truth-to-render transform adapter. No dynamic equations.

Qt Quick 3D right-handed frame: X=north/forward, Y=up, Z=east/starboard.
P maps NED to rendering. Geometry has local forward +X, up +Y, starboard +Z.
"""
import numpy as np
from scipy.spatial.transform import Rotation
from marine_sat_sim.math.rotations import euler_rotation,Rz,Ry

P=np.array([[1.,0,0],[0,0,-1],[0,1,0]])


def quaternion(matrix):
    x,y,z,w=Rotation.from_matrix(matrix).as_quat()
    return [float(w),float(x),float(y),float(z)]


def scene_snapshot(row,mount=(0,0,-5)):
    pos=np.array([row[f'vessel_{n}_m'] for n in ['surge','sway','heave']])
    rotation=euler_rotation(*[row[f'vessel_{n}_rad'] for n in ['roll','pitch','yaw']])
    az,el=row['antenna_azimuth_rad'],row['antenna_elevation_rad']
    target=Rz(row['target_azimuth_rad'])@Ry(row['target_elevation_rad'])@np.array([1.,0,0])
    bore=Rz(az)@Ry(el)@np.array([1.,0,0])
    return dict(position=(P@pos).tolist(),vessel_rotation=quaternion(P@rotation@P.T),
        az_rotation=quaternion(P@Rz(az)@P.T),el_rotation=quaternion(P@Ry(el)@P.T),
        mount=(P@np.array(mount)).tolist(),target=(P@rotation@target).tolist(),
        boresight=(P@rotation@bore).tolist(),mount_world=(P@(pos+rotation@mount)).tolist(),
        antenna_azimuth_rad=float(az),antenna_elevation_rad=float(el),
        target_azimuth_rad=float(row['target_azimuth_rad']),
        target_elevation_rad=float(row['target_elevation_rad']),
        los_marker=(P@(pos+rotation@mount)+P@rotation@target*22.).tolist(),
        satellite_visual='VISUAL MARKER ≠ ORBIT STATE')


def wave_surface(components,time_s,size=41,extent_m=35.):
    """Render samples of the SAME linear wave realization; spatial mesh is illustrative."""
    coord=np.linspace(-extent_m,extent_m,size); north,east=np.meshgrid(coord,coord)
    w=np.asarray(components['omega']); amplitude=np.asarray(components['amplitudes']); phase=np.asarray(components['phases'])
    direction=components['direction_rad']; distance=north*np.cos(direction)+east*np.sin(direction)
    height=np.cos(w[None,:]*time_s-distance.reshape(-1,1)*w[None,:]**2/9.80665+phase)@amplitude
    return np.c_[north.ravel(),height,east.ravel()]
