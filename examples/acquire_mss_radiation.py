"""Pinned radiation evidence only; downloaded MATLAB/Simulink is never executed."""
import acquire_mss_source as acquisition
acquisition.DEST = acquisition.DEST / 'radiation_sources'
acquisition.PATHS = ['LICENSE','HYDRO/utils/viscous.m','HYDRO/veres2vessel.m',
    # FDI/FDIRadMod.m is deliberately not acquired or distributed: the header states no licence. See THIRD_PARTY_NOTICES.md.
    'SIMULINK/mssWamitShipXTemplates/DP_ForceRAO.slx']
if __name__=='__main__':acquisition.run()
