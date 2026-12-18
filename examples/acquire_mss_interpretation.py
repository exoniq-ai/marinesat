"""Additional pinned MIT source evidence; no source code execution."""
import acquire_mss_source as acquisition

acquisition.DEST = acquisition.DEST / 'interpretation_sources'
acquisition.PATHS = [
    'LICENSE', 'HYDRO/utils/ABCtransform.m', 'HYDRO/vessel2ss.m',
    'LIBRARY/environment/waveForceRAO.m', 'LIBRARY/environment/waveMotionRAO.m',
    'mssExamples/exWaveForceRAO.m', 'SIMULINK/init/Wave_init.m']

if __name__ == '__main__':acquisition.run()
