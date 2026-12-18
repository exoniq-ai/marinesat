from pathlib import Path
import numpy as np
import pytest
from scipy.io import loadmat
from marine_sat_sim.assets.mss import read_mss_vessel

SOURCE = Path(__file__).resolve().parents[1] / 'veriler/acquired/mss/98970f71a21cfe81e7e29abdcc1bb6741789cddc/HYDRO/vessels_shipx/s175/s175.mat'
DIGEST = '34acf3ee403bb4c56fd2b7c78b41462d7e151239edef575b16729083d37bbe6d'

def test_actual_source_arrays_preserved():
    source = read_mss_vessel(SOURCE, DIGEST)
    original = loadmat(SOURCE, simplify_cells=True)['vessel']
    for key, field in [('MRB','mass'), ('A','added_mass'), ('B','damping'), ('C','restoring')]:
        assert np.array_equal(original[key], getattr(source, field))
        assert not getattr(source, field).flags.writeable
    for key, prefix in [('forceRAO','force'), ('motionRAO','motion')]:
        for field, suffix in [('amp','amplitude'), ('phase','phase')]:
            assert np.array_equal(np.stack(list(original[key][field])), getattr(source,prefix+'_'+suffix))
    assert source.summary()['transfer_velocity_slots'] == 10
    assert len(source.velocities) == 5
    with pytest.raises(ValueError, match='SOURCE_CONVENTION_REVIEW_PENDING'):
        source.canonical_dataset()

def test_wrong_hash_rejected_before_parse():
    with pytest.raises(ValueError, match='SHA-256'):
        read_mss_vessel(SOURCE, '0'*64)
