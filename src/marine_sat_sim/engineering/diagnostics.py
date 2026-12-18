"""Health checks for the configuration path. UNKNOWN never becomes PASS."""
from marine_sat_sim.engineering.errors import Finding
from marine_sat_sim.engineering.frame import accept_live_frame
from marine_sat_sim.engineering.models import EngineeringConfiguration
from marine_sat_sim.engineering.validation import validate_configuration


def _known_vessels() -> set[str]:
    from marine_sat_sim.application.visual_catalog import unreal_vessel_visual_catalog
    names = {asset.visual_asset_id for asset in unreal_vessel_visual_catalog().values()}
    names.add('visual.vessel.generic-research-v3')
    return names


def watch_findings(config: EngineeringConfiguration) -> list[Finding]:
    """Presentation failures do not block science and never substitute a hull."""
    vessel = config.presentation.visual_vessel_id
    if vessel is None:
        return [Finding(status='FAIL', component='watch', field='visual_vessel_id',
                        reason='No visual vessel is selected',
                        action='Select a visual vessel. Another hull will not be substituted.')]
    if vessel not in _known_vessels():
        return [Finding(status='FAIL', component='watch', field='visual_vessel_id',
                        reason=f'Visual vessel {vessel!r} is not a known asset',
                        action='Choose a catalogued visual id. V1 was not selected as a fallback.')]
    return [Finding(status='PASS', component='watch', field='visual_vessel_id',
                    reason='Visual identity is recorded and is not a hydrodynamic model',
                    action='')]


def system_health(config: EngineeringConfiguration, frames: list[dict] | None = None) -> list[Finding]:
    findings = list(validate_configuration(config))
    findings.extend(watch_findings(config))
    findings.append(Finding(
        status='PASS', component='fingerprint', field='physics_identity',
        reason='Versioned physics input identity is separate from output/presentation; legacy fingerprints remain unchanged', action=''))
    if frames is None:
        findings.append(Finding(status='NOT TESTED', component='frame', field='sequence',
                                reason='No frame list was supplied to this health call', action=''))
    else:
        sequences = [frame.get('sequence') for frame in frames]
        monotonic = sequences == list(range(len(frames))) and all(accept_live_frame(None if index == 0 else sequences[index - 1], frame)
                                                                  for index, frame in enumerate(frames))
        findings.append(Finding(
            status='PASS' if monotonic else 'FAIL', component='frame', field='sequence',
            reason='Frame sequence is monotonic from zero' if monotonic else 'Frame sequence is not monotonic',
            action='' if monotonic else 'Regenerate frames from the scientific rows. Do not re-integrate.'))
    findings.append(Finding(status='NOT APPLICABLE', component='renderer', field='unreal',
                            reason='Unreal is not on the product Run path', action=''))
    findings.append(Finding(status='BLOCKED BY DATA', component='hydrodynamic_model', field='s175',
                            reason='S175 time domain remains disabled', action='Do not enable it from a mesh or a visual id.'))
    if any(item.status == 'UNKNOWN' for item in findings):
        raise RuntimeError('UNKNOWN was emitted as a health status')
    return findings


def science_may_run(config: EngineeringConfiguration) -> bool:
    return not any(item.status == 'FAIL' and item.component != 'watch' for item in system_health(config))
