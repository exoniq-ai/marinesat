"""Skip tests whose inputs are not part of the public repository.

Some tests of the development suite compare against records of earlier development runs (``outputs/``), decode
the catalogue pictures of the interface, drive the author's Unreal Engine project, or read the "Research Vessel II" model or the ShipX data of the S175 hull.
These inputs are not distributed (see ``tests/README.md``). A test listed here is skipped only while its input is absent, so it runs
again as soon as the file is put in place.

The run fingerprints of the advanced mode hash computed floating-point values, and those change in the last bits
between NumPy versions. The two cases that compare them with stored values are skipped when NumPy is not the
version the values were recorded with, as the other hash tests of the suite already do.
"""
from pathlib import Path

import numpy
import pytest

ROOT = Path(__file__).resolve().parents[1]
OUTPUTS = ROOT / 'outputs'
PICTURES = ROOT / 'src' / 'marine_sat_sim' / 'gui' / 'assets' / 'components' / 'motor_baseline.png'
UNREAL = (Path(r'D:\MarineSat_Unreal'), ROOT / 'launch_unreal_d.ps1')

RECORD = 'needs a development run record that is not part of the public repository'
PICTURE = 'needs the catalogue pictures of the interface, which are not part of the public repository'
ENGINE = "needs the author's Unreal Engine project, which is not part of the public repository"
VESSEL = 'Research Vessel II asset not distributed'
VESSEL_ARCHIVE = (ROOT / 'research-vessel-ii.zip',)
S175_MAT = ROOT / 'veriler/acquired/mss/98970f71a21cfe81e7e29abdcc1bb6741789cddc/HYDRO/vessels_shipx/s175/s175.mat'
S175 = 'MSS s175 ShipX data not distributed (redistribution right unverified)'

REQUIRED = {   # (test file, test function) -> (paths that must all exist, reason)
    ('test_application.py', 'test_run_metadata_and_validation'):
        ((OUTPUTS / 'hydrodynamic_seakeeping_demo' / 'acceptance.json',), RECORD),
    ('test_asset_foundation.py', 'test_historical_frozen_experiment_still_opens'):
        ((OUTPUTS / 'milestone_0_5',), RECORD),
    ('test_components.py', 'test_old_experiment_hashes_open_unchanged'):
        ((OUTPUTS / 'milestone_0_5' / 'demo_index.json',), RECORD),
    ('test_control_study.py', 'test_stored_pid_parameters_match_the_product_pid_and_hashes_stay'):
        ((OUTPUTS / 'research_extension' / 'control' / 'cases' / 'calm_reference__existing_pid' / 'metadata.json',), RECORD),
    ('test_controller_lab_studies.py', 'test_reference_scenario_is_written_with_project_values'):
        ((OUTPUTS / 'master_20261031' / 'm1_drive' / 'design_project.json',), RECORD),
    ('test_controller_lab_studies.py', 'test_smoke_one_arm_14_ms_2_s'):
        ((OUTPUTS / 'master_20261031' / 'm1_drive' / 'design_project.json',), RECORD),
    ('test_engineering_configuration.py', 'test_frozen_and_template_compile_match_historical_solver'):
        ((OUTPUTS / 'gui_milestone_0_4_1' / 'physics_reference.msatproj',), RECORD),
    ('test_identity_boundaries.py', 'test_historical_records_read_without_migration'):
        ((OUTPUTS / 'geo_tracking' / 'experiments' / 'cd0c98ab-e01e-4743-bd0b-91953619444d',), RECORD),
    ('test_identity_boundaries.py', 'test_historical_retry_and_transition_preserve_original_payload'):
        ((OUTPUTS / 'geo_tracking' / 'experiments' / 'cd0c98ab-e01e-4743-bd0b-91953619444d',), RECORD),
    ('test_redteam3.py', 'test_the_flow_summary_names_the_record_row_and_adds_the_true_baseline'):
        ((OUTPUTS / 'phase3_20261104' / 'redteam2' / 'fix' / 'true_baseline.json',), RECORD),
    ('test_integrated_visuals.py', 'test_offline_preview_is_decodable'): ((PICTURES,), PICTURE),
    ('test_integrated_visuals.py', 'test_motor_variants_have_distinct_offline_art'): ((PICTURES,), PICTURE),
    ('test_application_integration.py', 'test_launcher_plan_is_local_and_scoped_to_d'): (UNREAL, ENGINE),
    ('test_mss_source.py', 'test_actual_source_arrays_preserved'): ((S175_MAT,), S175),
    ('test_mss_source.py', 'test_wrong_hash_rejected_before_parse'): ((S175_MAT,), S175),
    ('test_propeller_visual.py', 'test_measured_propeller_group_pivot_and_shaft_axis'): (VESSEL_ARCHIVE, VESSEL),
    ('test_propeller_visual.py', 'test_runtime_mesh_stays_on_the_measured_pivots'): (VESSEL_ARCHIVE, VESSEL),
    ('test_propeller_visual.py', 'test_propeller_spin_is_carried_by_the_vessel_transform'): (VESSEL_ARCHIVE, VESSEL),
    ('test_visual_side_and_antenna_platform.py', 'test_platform_stands_on_the_roof_and_clears_the_column'): (VESSEL_ARCHIVE, VESSEL),
    ('test_next8_runtime.py', 'test_managed_launch_avoids_foreground_runner'): (UNREAL, ENGINE),
    ('test_next9_desktop_runtime.py', 'test_desktop_launcher_visible_and_managed'): (UNREAL, ENGINE),
}


RECORDED_WITH_NUMPY = '2.3.5'
NUMPY_BOUND = {   # (test file, test case): stored fingerprints of computed values
    ('test_manifest_golden_u8a.py', 'test_legacy_and_advanced_fingerprints_are_unchanged[advanced]'),
    ('test_manifest_golden_u8a.py', 'test_legacy_and_advanced_fingerprints_are_unchanged[advanced_wind_aided]'),
}


def pytest_collection_modifyitems(config, items):
    for item in items:
        if (item.path.name, item.name) in NUMPY_BOUND and numpy.__version__ != RECORDED_WITH_NUMPY:
            item.add_marker(pytest.mark.skip(reason=f'fingerprint recorded with numpy {RECORDED_WITH_NUMPY}'))
            continue
        entry = REQUIRED.get((item.path.name, getattr(item, 'originalname', None) or item.name))
        if entry is None:
            continue
        paths, reason = entry
        missing = [path for path in paths if not path.exists()]
        if missing:
            item.add_marker(pytest.mark.skip(reason=f'{reason} ({missing[0].name})'))
