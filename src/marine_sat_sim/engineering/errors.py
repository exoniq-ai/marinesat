"""Operator-facing configuration failures. Tracebacks stay in the log."""
from pydantic import BaseModel, ConfigDict, Field
from typing import Literal

Status = Literal['PASS', 'WARNING', 'FAIL', 'NOT TESTED', 'NOT APPLICABLE', 'BLOCKED BY DATA']


class Finding(BaseModel):
    model_config = ConfigDict(extra='forbid')
    status: Status
    component: str
    field: str
    reason: str
    action: str = ''


class ConfigurationError(ValueError):
    """Science did not start. findings are the operator message."""

    def __init__(self, findings: list[Finding]):
        self.findings = list(findings)
        text = '; '.join(f'{item.component}.{item.field}: {item.reason}' for item in self.findings) or 'Configuration rejected'
        super().__init__(text)


def fail(component: str, field: str, reason: str, action: str = '') -> Finding:
    return Finding(status='FAIL', component=component, field=field, reason=reason, action=action)
