"""Milestone 0.5 planning contract only; no experiment execution claimed."""
from dataclasses import dataclass


@dataclass(frozen=True)
class ExperimentPlan:
    name: str
    project_path: str
    parameter_variants: tuple[dict,...]
    status: str = 'NOT_IMPLEMENTED_IN_0_4'
