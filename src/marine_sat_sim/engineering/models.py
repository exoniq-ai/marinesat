"""One operator-facing configuration. Presentation is saved and is not scientific."""
from typing import Literal
from pydantic import Field
from marine_sat_sim.application.project import Project
from marine_sat_sim.experiments.models import scientific_project
from marine_sat_sim.parametric.models import Model, canonical, digest

Binding = Literal['PROJECT_NATIVE', 'SIMULATION_CONFIGURATION']
Classification = Literal['PHYSICS_AND_VISUAL', 'PHYSICS_ONLY', 'VISUAL_ONLY', 'REFERENCE_ONLY']


class Presentation(Model):
    visual_vessel_id: str | None = None
    visual_antenna_id: str | None = None
    mount_socket_id: str = 'ANTENNA_MOUNT_01'
    camera_mode: str = 'FOLLOW'
    overlays: bool = True
    radome_visible: bool = True


class RoleParameter(Model):
    value: float | int | str
    unit: str
    effect: Literal['PHYSICS-ACTIVE', 'VISUAL-ONLY', 'METADATA-ONLY', 'NOT YET MODELED'] = 'PHYSICS-ACTIVE'
    provenance: str = 'SYNTHETIC'


class RoleRecord(Model):
    component_id: str
    version: str = '1.0.0'
    classification: Classification
    physics_implementation: str
    parameters: dict[str, RoleParameter] = Field(default_factory=dict)


class EngineeringConfiguration(Model):
    """Saved configuration. Legacy hashes stay frozen; v2 identities are additive."""

    configuration_type: Literal['ENGINEERING_CONFIGURATION'] = 'ENGINEERING_CONFIGURATION'
    name: str
    revision: int = 1
    binding: Binding
    geometry_match_status: Literal['NOT_MATCHED', 'MATCH_DECLARED'] = 'NOT_MATCHED'
    solver: dict
    seeds: dict
    roles: dict[str, RoleRecord]
    project_payload: dict
    simulation_configuration: dict | None = None
    role_overrides: dict[str, dict] | None = None
    presentation: Presentation = Field(default_factory=Presentation)
    warnings: list[str] = Field(default_factory=list)

    def restored_project(self) -> Project:
        if self.binding == 'SIMULATION_CONFIGURATION':
            if not self.simulation_configuration:
                raise ValueError('SIMULATION_CONFIGURATION is missing its captured configuration')
            return Project.model_validate(self.simulation_configuration['project'])
        return Project.model_validate(self.project_payload)

    def scientific_payload(self) -> dict:
        """Frozen legacy-v1 payload, including its historical scope limitations."""
        if self.binding == 'SIMULATION_CONFIGURATION':
            from marine_sat_sim.parametric.models import SimulationConfiguration
            core = SimulationConfiguration.model_validate(self.simulation_configuration).scientific_payload()
        else:
            core = scientific_project(self.restored_project())
        return {
            'binding': self.binding,
            'geometry_match_status': self.geometry_match_status,
            'core': core,
            'role_overrides': self.role_overrides,
        }

    @property
    def scientific_fingerprint(self) -> str:
        return digest(self.scientific_payload())

    @property
    def configuration_hash(self) -> str:
        return digest(self)

    @property
    def physics_identity(self) -> str:
        from .identity import engineering_physics_payload, physics_digest
        return physics_digest(engineering_physics_payload(self))

    def identity_metadata(self) -> dict:
        from .identity import engineering_identities
        return engineering_identities(self)

    def result_metadata(self) -> dict:
        return {
            'identities': self.identity_metadata(),
            'scientific_fingerprint': self.scientific_fingerprint,
            'configuration_hash': self.configuration_hash,
            'configuration_revision': self.revision,
            'solver_version': self.solver.get('method'),
            'component_ids': {role: {'id': role_record.component_id, 'version': role_record.version}
                              for role, role_record in self.roles.items()},
            'seeds': self.seeds,
            'warnings': list(self.warnings),
            'validation_result': 'PASS',
            'geometry_match_status': self.geometry_match_status,
        }


def dump_configuration(config: EngineeringConfiguration) -> str:
    return canonical(config)
