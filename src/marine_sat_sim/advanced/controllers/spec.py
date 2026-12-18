"""Controller Lab — law selection carried by AxisControlSpec.law (ADVANCED ENGINEERING MODE, additive).

LawSpec(family, params, reference)
  family     a name registered in controllers.FAMILIES. Only an AVAILABLE family whose implementation module is installed
             validates; UNAVAILABLE / FUTURE families are refused with their registered reason (fail closed).
  params     family parameters (JSON scalars, lists, dicts; numbers finite). The family factory validates and resolves them;
             the resolved values enter the run identity through Law.inputs_record().
  reference  the signal-conditioning settings shared by every law (command filter w_f, zeta_f; rate filter). They are part of
             the information set a fair comparison holds constant (DESIGN §3), so they live beside, not inside, the law params.
             None fields are DERIVED at install time (controllers/reference.py) and recorded in inputs_record().

The spec is new (no stored record carries it), so its dump has no compatibility constraint; AxisControlSpec drops `law` when None.
"""
from __future__ import annotations

import math
from typing import Any, Optional

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator


def _check_json(value, path='params'):
    """Finite JSON value (str, bool, int, float, None, list, dict with str keys)."""
    if value is None or isinstance(value, (str, bool)):
        return
    if isinstance(value, (int, float)):
        if not math.isfinite(float(value)):
            raise ValueError(f'{path}: non-finite number {value!r}')
        return
    if isinstance(value, (list, tuple)):
        for i, item in enumerate(value):
            _check_json(item, f'{path}[{i}]')
        return
    if isinstance(value, dict):
        for key, item in value.items():
            if not isinstance(key, str):
                raise ValueError(f'{path}: key {key!r} is not a string')
            _check_json(item, f'{path}.{key}')
        return
    raise ValueError(f'{path}: {type(value).__name__} is not a JSON value')


class ReferenceSpec(BaseModel):
    """Command filter and rate estimator settings (None = DERIVED at install, controllers/reference.py)."""
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    w_f_rad_s: Optional[float] = Field(default=None, gt=0)       # state-variable filter natural frequency
    zeta_f: float = Field(default=1.0, gt=0)                      # ASSUMED critically damped command filter
    rate_filter_s: Optional[float] = Field(default=None, ge=0)    # first-order filter of the backward-difference rate


class LawSpec(BaseModel):
    """One axis law of the Controller Lab."""
    model_config = ConfigDict(extra='forbid', frozen=True, allow_inf_nan=False)
    family: str = Field(min_length=1)
    params: dict[str, Any] = Field(default_factory=dict)
    reference: ReferenceSpec = Field(default_factory=ReferenceSpec)

    @field_validator('params')
    @classmethod
    def _json_params(cls, value):
        _check_json(value)
        return value

    @model_validator(mode='after')
    def _registered(self):
        from . import check_family                     # registry lives in controllers/__init__.py (no import cycle)
        check_family(self.family)
        return self
