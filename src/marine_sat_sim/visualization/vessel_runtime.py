"""Visual-only cached actor switch. Safe to import in Unreal's Python runtime.

No numpy, Qt, solver or scientific model dependencies; no per-frame asset load.
The backend owns one authoritative presentation root and preserved local adapters.
"""
import math
import threading

IDS = ('visual.vessel.generic-research-unreal-v1',
       'visual.vessel.generic-research-unreal-v2',
       'visual.vessel.generic-high-detail-offshore-unreal-v3')
ALIASES = dict(zip(('GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V1',
                   'GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V2',
                   'GENERIC_HIGH_DETAIL_OFFSHORE_VESSEL_UNREAL_VISUAL_V3'), IDS))


def resolve(value):
    value = ALIASES.get(value, value) if isinstance(value, str) else None
    return value if value in IDS else IDS[0]


def recenter_visual_on_root(actor_location, bounds_center, bounds_extent, root_location, draft_cm=900.0):
    """Move a visual so its bounds sit on the vessel root. Idempotent.

    The previous adapter subtracted the world-space bounds center from the
    actor location. A mesh whose pivot is far from its bounds then walked
    about 140 m off the root, and the antenna stayed on the root.
    """
    desired = (
        float(root_location[0]),
        float(root_location[1]),
        float(root_location[2]) - float(draft_cm) + float(bounds_extent[2]),
    )
    return tuple(float(actor_location[i]) + desired[i] - float(bounds_center[i]) for i in range(3))


class VesselVisualManager:
    def __init__(self, backend):
        self.backend = backend
        self.thread = threading.get_ident()
        self.active = None
        self.last_requested = None
        self.switch_count = 0
        self.last_pose = None
        self.last_warning = None
        backend.prepare()

    def apply(self, message):
        if threading.get_ident() != self.thread:
            raise RuntimeError('Vessel actors must be updated on their owning game/editor thread')
        if message.get('schema_version') != 1:
            raise ValueError('Unsupported bridge schema')
        vessel = message['vessel']
        ned = tuple(float(v) for v in vessel['position_ned_m'])
        if len(ned) != 3:
            raise ValueError('Expected position vector')
        angles = tuple(float(vessel[k+'_deg']) if k+'_deg' in vessel else
                       math.degrees(float(vessel[k+'_rad'])) for k in ('pitch','yaw','roll'))
        pose = (tuple(100*v for v in (ned[0],ned[1],-ned[2])), angles)
        if not all(math.isfinite(v) for part in pose for v in part):
            raise ValueError('Non-finite vessel pose')
        requested = message.get('scene', {}).get('visual_vessel_asset_id')
        self.last_requested = requested
        selected = resolve(requested)
        known = isinstance(requested,str) and (requested in IDS or requested in ALIASES)
        self.last_warning = None if known else 'LEGACY_OR_INVALID_ID_FALLBACK_V1'
        if not self.backend.available(selected):
            selected = IDS[0]
            self.last_warning = 'MISSING_ACTOR_FALLBACK_V1'
        if not self.backend.available(selected):
            raise RuntimeError('V1 fallback is missing; preserve previous visual')
        if selected != self.active:
            self.backend.activate(selected)
            self.active = selected
            self.switch_count += 1
        self.backend.pose(*pose)
        self.last_pose = pose
        return selected


class UnrealActorBackend:
    def __init__(self, unreal):
        self.u = unreal
        self.groups = {}
        self.roots = {}
        self.root = None

    def movable(self, actor):
        for component in actor.get_components_by_class(self.u.SceneComponent):
            component.set_mobility(self.u.ComponentMobility.MOVABLE)
        for component in actor.get_components_by_class(self.u.PrimitiveComponent):
            component.set_simulate_physics(False)
            component.set_collision_enabled(self.u.CollisionEnabled.NO_COLLISION)

    def attach(self, child, parent):
        rule = self.u.AttachmentRule.KEEP_WORLD
        child.attach_to_actor(parent, '', rule, rule, rule, False)

    def prepare(self):
        u = self.u
        self.sub = u.get_editor_subsystem(u.EditorActorSubsystem)
        actors = list(self.sub.get_all_level_actors())
        by_label = {a.get_actor_label(): a for a in actors}
        self.root = by_label.get('MARINESAT_AUTHORITATIVE_VISUAL_ROOT')
        if self.root is None:
            self.root = self.sub.spawn_actor_from_class(u.TargetPoint, u.Vector(0,0,0))
            self.root.set_actor_label('MARINESAT_AUTHORITATIVE_VISUAL_ROOT')
        self.movable(self.root)
        root_names = ('GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V1',
                      'RESEARCH_VESSEL_VISUAL_ROOT','MARINESAT_VESSEL_VISUAL_ROOT_V3')
        fallback_labels = {'boot_stripe','deck','rubbing_strake','superstructure',
                           'bridge','windows','rails','fittings','funnel','hull_mesh_v3'}
        for idx, asset_id in enumerate(IDS):
            root = by_label.get(root_names[idx])
            group = [a for a in actors if
                (idx == 0 and (a.get_actor_label() in fallback_labels or a.get_actor_label().startswith('hull_'))) or
                (idx == 1 and a.get_actor_label().startswith('ResearchVesselII')) or
                (idx == 2 and a.get_actor_label().startswith('MarijemBetV3'))]
            self.groups[asset_id] = group
            if root is None or not group:
                continue
            self.roots[asset_id] = root
            self.movable(root)
            for actor in group:
                self.movable(actor)
                if actor.get_attach_parent_actor() != root:
                    self.attach(actor, root)
                if idx == 2:
                    # The saved scene has +90 roll (mast below keel). Correct
                    # only the visual adapter. Bow was -X; yaw 180 matches the
                    # shared +X-forward frame. Mesh, scale and materials stay.
                    actor.set_actor_relative_rotation(u.Rotator(pitch=0,yaw=180,roll=-90),False,True)
                    origin, extent = actor.get_actor_bounds(False)
                    loc = actor.get_actor_location()
                    root_loc = self.root.get_actor_location()
                    placed = recenter_visual_on_root(
                        (loc.x, loc.y, loc.z),
                        (origin.x, origin.y, origin.z),
                        (extent.x, extent.y, extent.z),
                        (root_loc.x, root_loc.y, root_loc.z))
                    actor.set_actor_location(u.Vector(*placed), False, True)
            # Existing V2/V3 model orientation and draft remain local adapters.
            if root.get_attach_parent_actor() != self.root:
                self.attach(root, self.root)

    def available(self, asset_id):
        return asset_id in self.roots and bool(self.groups[asset_id])

    def activate(self, asset_id):
        for identity, actors in self.groups.items():
            for actor in actors:
                hidden = identity != asset_id
                actor.set_is_temporarily_hidden_in_editor(hidden)
                actor.set_actor_hidden_in_game(hidden)

    def pose(self, location, rotation):
        self.root.set_actor_location(self.u.Vector(*location), False, True)
        self.root.set_actor_rotation(self.u.Rotator(pitch=rotation[0],yaw=rotation[1],roll=rotation[2]), False)

    def snapshot(self):
        return {identity: [a.get_actor_label() for a in group
                          if not a.is_temporarily_hidden_in_editor()]
                for identity, group in self.groups.items()}

    def bounds(self, asset_id):
        """Union only this vessel's geometry, excluding sea, antenna and helpers."""
        boxes = []
        for actor in self.groups.get(asset_id, []):
            center, extent = actor.get_actor_bounds(False)
            c, e = (center.x, center.y, center.z), (extent.x, extent.y, extent.z)
            if all(math.isfinite(float(v)) for v in (*c, *e)) and min(e) >= 0 and max(e) > 0:
                boxes.append((c, e))
        if not boxes:
            raise RuntimeError('Active vessel has no usable visual bounds: ' + str(asset_id))
        low = tuple(min(c[i]-e[i] for c, e in boxes) for i in range(3))
        high = tuple(max(c[i]+e[i] for c, e in boxes) for i in range(3))
        return tuple((low[i]+high[i])/2 for i in range(3)), tuple((high[i]-low[i])/2 for i in range(3))
