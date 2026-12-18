"""Presentation reference points for EngineeringAssembly.qml; never a plant input.

Hierarchy: vessel -> mount -> AZ(-Y) -> EL pivot(+Y) -> EL(+Z).
Reflector vertex and rim plane are distinct; the feed aperture is at the
representative parabola focus. All dimensions derive from the displayed mesh.
"""
import numpy as np
from marine_sat_sim.application.scene import P
from marine_sat_sim.math.rotations import euler_rotation, Rz, Ry
from .antenna_geometry import PIVOT_Z, RADIUS, FOCAL
from .engineering_bench import SCALE


def antenna_references(row, mount, draft_offset=0.):
    vessel=P@euler_rotation(*[float(row['vessel_'+k+'_rad']) for k in ('roll','pitch','yaw')])@P.T
    az=P@Rz(float(row['antenna_azimuth_rad']))@P.T
    el=P@Ry(float(row['antenna_elevation_rad']))@P.T
    position=P@np.array([row['vessel_'+k+'_m'] for k in ('surge','sway','heave')],float)
    position[1]+=draft_offset
    base=position+vessel@np.asarray(mount,float)
    pivot=base+vessel@az@np.array([0.,PIVOT_Z*SCALE,0.])
    rotation=vessel@az@el
    def point(x):return (pivot+rotation@np.array([x*SCALE,0.,0.])).tolist()
    normal=rotation@np.array([1.,0.,0.])
    target=vessel@P@Rz(float(row['target_azimuth_rad']))@Ry(float(row['target_elevation_rad']))@np.array([1.,0.,0.])
    angle=float(np.degrees(np.arctan2(np.linalg.norm(np.cross(normal,target)),np.dot(normal,target))))
    return dict(az_axis_world=(vessel@np.array([0.,1.,0.])).tolist(),
                elevation_axis_world=(vessel@az@np.array([0.,0.,1.])).tolist(),
                elevation_pivot_world=pivot.tolist(),dish_center_world=point(8.),
                aperture_world=point(8.+RADIUS**2/(4*FOCAL)),feed_world=point(83.),
                focal_world=point(8.+FOCAL),boresight_world_direction=normal.tolist(),
                true_los_world_direction=target.tolist(),visual_separation_deg=angle,
                calculation_origin='Recorded target angles in vessel body frame; scientific reference unchanged',
                visualization_origin='DISH APERTURE REFERENCE CENTER')
