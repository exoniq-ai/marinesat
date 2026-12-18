import numpy as np
import pytest
from marine_sat_sim.sensors.encoder import Encoder,EncoderParameters

def test_quantization_and_hold():
    encoder=Encoder(EncoderParameters(counts_per_revolution=100,sample_rate_hz=100))
    step=2*np.pi/100
    sample=encoder.sample(0,1.2*step)
    assert sample.true_value==1.2*step
    assert sample.measured_value==pytest.approx(step)
    assert encoder.sample(.001,2*step)==sample
    assert encoder.sample(.01,2.6*step).measured_value==pytest.approx(3*step)
