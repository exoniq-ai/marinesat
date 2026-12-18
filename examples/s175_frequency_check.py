"""Independent diagnostic FD comparison; never tunes or grants TD acceptance."""
import json,hashlib,shutil
from pathlib import Path
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from marine_sat_sim.hydrodynamics.source_frequency import DOFS,frequency_response,rao_error_metrics,PHASE_MASK_RULE

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'outputs/s175_validation'
SOURCE=ROOT/'veriler/acquired/mss/98970f71a21cfe81e7e29abdcc1bb6741789cddc/HYDRO/vessels_shipx/s175/s175.mat'
PLOT=OUT/'frequency_domain_check.png'


def run():
    if not SOURCE.is_file():
        raise SystemExit('MSS s175 ShipX data not distributed (redistribution right unverified); this check needs the file.')
    raw=SOURCE.read_bytes();digest=hashlib.sha256(raw).hexdigest()
    assert digest=='34acf3ee403bb4c56fd2b7c78b41462d7e151239edef575b16729083d37bbe6d'
    v=loadmat(SOURCE,simplify_cells=True)['vessel'];w=np.asarray(v['freqs'],float);records=[];summaries=[]
    OUT.mkdir(parents=True,exist_ok=True)
    if PLOT.exists():
        shutil.copy2(PLOT,OUT/'frequency_domain_check.v1.png')
    fig,axes=plt.subplots(2,2,figsize=(11,7),layout='constrained')
    for hi in (0,9,18):
        f=np.stack([amp[:,hi,0]*np.exp(1j*phase[:,hi,0]) for amp,phase in zip(v['forceRAO']['amp'],v['forceRAO']['phase'])],axis=1)
        ref=np.stack([amp[:,hi,0]*np.exp(1j*phase[:,hi,0]) for amp,phase in zip(v['motionRAO']['amp'],v['motionRAO']['phase'])],axis=1)
        for policy in ('potential_only','explicit_stored_Bv_once'):
            q=[];conditions=[]
            for i,omega in enumerate(w):
                viscous=v['Bv'][:,:,i] if policy=='explicit_stored_Bv_once' else None
                x,k=frequency_response(omega,v['MRB'],v['A'][:,:,i,0],v['B'][:,:,i,0],v['C'][:,:,i,0],f[i],viscous=viscous)
                q.append(x);conditions.append(k)
            q=np.array(q);metrics=rao_error_metrics(q,ref,conditions)
            heading=float(np.rad2deg(v['headings'][hi]))
            compact=dict(heading_deg=heading,policy=policy,condition_number=metrics['condition_number'],dofs=metrics['dofs'])
            summaries.append(compact)
            record=dict(heading_deg=heading,policy=policy,frequency_rad_s=w.tolist(),
                condition_number=conditions,metrics=metrics,
                relative_complex_rms_error=[d['relative_complex_rms_error'] for d in metrics['dofs']],
                reference_rms=[d['reference_rms'] for d in metrics['dofs']],
                predicted_real=q.real.tolist(),predicted_imag=q.imag.tolist(),
                source_real=ref.real.tolist(),source_imag=ref.imag.tolist(),
                phase_error_rad=np.angle(q*np.conjugate(ref)).tolist(),
                phase_warning=PHASE_MASK_RULE)
            records.append(record)
            if hi==18 and policy=='potential_only':
                for col,dof in enumerate((2,4)):
                    axes[0,col].plot(w,abs(ref[:,dof]),label='Published motion RAO');axes[0,col].plot(w,abs(q[:,dof]),label='Independent potential-only solve')
                    axes[1,col].plot(w,np.angle(ref[:,dof]),label='Published motion RAO');axes[1,col].plot(w,np.angle(q[:,dof]),label='Independent solve')
                    axes[0,col].set_title(('Heave','Pitch')[col]+' / head seas / zero speed')
                    axes[0,col].set_ylabel(('m/m','rad/m')[col]);axes[1,col].set_ylabel('Phase [rad]')
                    for ax in axes[:,col]:ax.set_xlabel('Frequency [rad/s]');ax.legend(fontsize=8);ax.grid(alpha=.2)
    fig.suptitle('S175 source comparison — diagnostic only, NOT validated; MSS pinned source')
    fig.savefig(PLOT,dpi=150);plt.close(fig)
    heat,labels=[],[]
    for item in summaries:
        labels.append(f"{item['heading_deg']:.0f}deg/{item['policy']}")
        heat.append([d['relative_complex_rms_error'] if d['relative_metrics_applicable'] else np.nan for d in item['dofs']])
    fig,ax=plt.subplots(figsize=(10,4.5),layout='constrained')
    image=ax.imshow(np.array(heat,float),aspect='auto',cmap='viridis',vmin=0,vmax=0.25)
    ax.set_xticks(range(6),DOFS);ax.set_yticks(range(len(labels)),labels,fontsize=8)
    ax.set_title('Relative complex RMS (NaN = low-amplitude relative metric not applicable)')
    fig.colorbar(image,ax=ax,label='|q-ref|_rms / |ref|_rms')
    fig.savefig(OUT/'frequency_domain_metrics.png',dpi=150);plt.close(fig)
    interpretation=dict(
        label='SOURCE_REPRODUCTION',
        proves=[
            'Independent linear FD operator [C-w^2(MRB+A)+iw B] q = F using stored zero-speed arrays',
            'Comparison against motion RAO stored in the same MSS/ShipX payload',
        ],
        does_not_prove=[
            'Independent experimental validation',
            'Time-domain radiation realization',
            'Correctness of fitted Ar/Br/Cr/Dr or stored Minv',
            'That viscous Bv belongs inside the published motion RAO',
        ],
        primary_interpretation='B_internal_self_consistency_of_same_MSS_chain',
        secondary_interpretation='A_partial_MarineSat_coefficient_reading_for_the_linear_FD_operator_only',
    )
    report=dict(path='C',time_domain_enabled=False,source_sha256=digest,
        status='FD_REFERENCE_ONLY; coefficient reconstruction not accepted',
        interpretation=interpretation,
        policy='No tuning; stored matrices used once; Bv addition is separately labelled diagnostic, not fit',
        phase_mask_rule=PHASE_MASK_RULE,
        level_1=False,level_1_decision='NOT_GRANTED_PENDING_ACCEPTANCE_CRITERION',
        level_2=False,level_2_decision='NOT_EVALUATED',
        level_3='BLOCKED_LICENSE_SCOPE',
        summary=summaries,records=records)
    compact=dict({k:report[k] for k in report if k!='records'},records='omitted; see frequency_domain_check.json')
    (OUT/'frequency_domain_check.json').write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    (OUT/'frequency_domain_metrics.json').write_text(json.dumps(compact,indent=2,allow_nan=False),encoding='utf-8')
    printable=[{'heading_deg':s['heading_deg'],'policy':s['policy'],
        'dofs':{d['dof']:{k:d[k] for k in ('relative_complex_rms_error','relative_magnitude_rms_error',
            'phase_rms_error_rad','phase_status','relative_metrics_applicable')} for d in s['dofs']}} for s in summaries]
    print(json.dumps(printable,indent=2))
if __name__=='__main__':run()
