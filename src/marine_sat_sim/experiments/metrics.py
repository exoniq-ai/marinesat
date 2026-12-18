"""Raw-sample metrics and seed-aware statistics. No plotting input is accepted."""
import numpy as np
from scipy.stats import t as student_t
from .models import MetricResult, AnalysisWindow
from marine_sat_sim.application.service import STATUS


def evaluate(rows, definitions, window=None):
    window=window or AnalysisWindow()
    if not rows: raise ValueError('No raw telemetry')
    times=np.asarray([r['time_s'] for r in rows],float)
    if not np.isfinite(times).all() or np.any(np.diff(times)<=0): raise ValueError('Time must be finite and strictly increasing')
    if window.start_s is not None and (window.start_s<times[0] or window.end_s>times[-1]+1e-10):
        raise ValueError('Window must lie inside recorded telemetry')
    mask=np.ones(len(times),bool) if window.start_s is None else (times>=window.start_s)&(times<=window.end_s)
    selected=[row for row,keep in zip(rows,mask) if keep];t=times[mask]
    if not len(t): raise ValueError('No samples in analysis window')
    results=[]
    for definition in definitions:
        d=definition
        result=MetricResult(metric_id=d.id,value=None,unit=d.unit,window=window,
            samples=len(t),actual_start_s=float(t[0]),actual_end_s=float(t[-1]))
        try:
            y=np.asarray([r[d.channel] for r in selected],float)
            if d.absolute: y=np.abs(y)
            if not np.isfinite(y).all(): raise ValueError('Nonfinite channel values')
            op=d.operation
            if op=='energy':
                if not d.second_channel: raise ValueError('Energy requires current and applied voltage channels')
                y=y*np.asarray([r[d.second_channel] for r in selected],float)
                if not np.isfinite(y).all(): raise ValueError('Nonfinite power')
            if op in ('integral','energy','above','below') and len(t)<2: raise ValueError('Duration metric needs at least two samples')
            if op in ('above','below'):
                if d.threshold is None: raise ValueError('Threshold not configured')
                active=(y>=d.threshold if d.inclusive else y>d.threshold) if op=='above' else (y<=d.threshold if d.inclusive else y<d.threshold)
                # Left-held flag over [sample_i, sample_i+1); no interpolated crossings.
                value=np.sum(active[:-1]*np.diff(t))
            elif op in ('integral','energy'): value=np.trapezoid(y,t)
            elif op=='std': value=np.std(y,ddof=0)
            elif op=='rms': value=np.sqrt(np.mean(y*y))
            elif op=='abs_peak': value=np.max(np.abs(y))
            elif op=='peak_to_peak': value=np.ptp(y)
            elif op=='percentile': value=np.percentile(y,d.percentile)
            else: value={'mean':np.mean,'min':np.min,'max':np.max}[op](y)
            result.value=float(value)
        except (KeyError,ValueError) as exc:
            result.status='N/A';result.reason=str(exc)
        results.append(result)
    return results


def statistics(values, run_ids, failed_n=0):
    a=np.asarray(values,float);n=len(a)
    if not np.isfinite(a).all(): raise ValueError('Statistics require finite successful metrics')
    result=dict(n=n,failed_n=failed_n,contributing_run_ids=list(run_ids),validation_status=STATUS,
        mean=None,std=None,min=None,max=None,median=None,p05=None,p95=None,ci95_low=None,ci95_high=None,
        ci_method='Student t, two-sided 95% mean interval; independent unique wave seeds; no CI for n<2')
    if n:
        result.update(mean=float(a.mean()),min=float(a.min()),max=float(a.max()),median=float(np.median(a)),p05=float(np.percentile(a,5)),p95=float(np.percentile(a,95)))
    if n>1:
        std=float(a.std(ddof=1));half=float(student_t.ppf(.975,n-1)*std/np.sqrt(n))
        result.update(std=std,ci95_low=result['mean']-half,ci95_high=result['mean']+half)
    return result


def aggregate(records, metrics_by_run):
    groups={}
    for r in records: groups.setdefault(r.configuration_hash,[]).append(r)
    results=[]
    for config,group in groups.items():
        ids=sorted({m.metric_id for r in group for m in metrics_by_run.get(r.run_id,[])})
        for metric_id in ids:
            seen=set();values=[];contributors=[];duplicates=[];unit=None;na=0
            for r in group:
                if r.status!='COMPLETED': continue
                m=next((m for m in metrics_by_run.get(r.run_id,[]) if m.metric_id==metric_id),None)
                if m is None or m.status!='OK' or m.value is None: na+=1;continue
                unit=m.unit
                if r.seed in seen: duplicates.append(r.run_id);continue
                seen.add(r.seed);values.append(m.value);contributors.append(r.run_id)
            result=statistics(values,contributors,sum(r.status in ('FAILED','INTERRUPTED') for r in group))
            result.update(configuration_hash=config,metric_id=metric_id,unit=unit,na_n=na,
                cancelled_n=sum(r.status=='CANCELLED' for r in group),duplicate_seed_run_ids=duplicates)
            results.append(result)
    return results


def compare(records, metrics_by_run, definition):
    def values(configuration):
        found={}
        for r in records:
            if r.configuration_hash!=configuration or r.status!='COMPLETED': continue
            metric=next((m for m in metrics_by_run.get(r.run_id,[]) if m.metric_id==definition.metric_id),None)
            if metric is None or metric.status!='OK':continue
            if r.seed in found: raise ValueError('Ambiguous duplicate seed: select original or reproduced runs, not both')
            found[r.seed]=(metric.value,r.run_id,metric.unit,(metric.window.model_dump_json(),metric.actual_start_s,metric.actual_end_s))
        return found
    a=values(definition.baseline_hash);b=values(definition.candidate_hash)
    common=sorted(set(a)&set(b))
    contexts={v[2:] for v in list(a.values())+list(b.values())}
    if len(contexts)>1:raise ValueError('Comparison requires matching units and analysis windows')
    if definition.design=='PAIRED':
        if not common: raise ValueError('No common seeds; explicitly select UNPAIRED if intended')
        pairs=[dict(seed=s,baseline=a[s][0],candidate=b[s][0],difference=b[s][0]-a[s][0],
            percent_change=None if abs(a[s][0])<1e-12 else 100*(b[s][0]-a[s][0])/a[s][0],
            baseline_run_id=a[s][1],candidate_run_id=b[s][1]) for s in common]
        summary=statistics([p['difference'] for p in pairs],[rid for p in pairs for rid in (p['baseline_run_id'],p['candidate_run_id'])])
        return dict(design='PAIRED',direction='candidate minus baseline',metric_id=definition.metric_id,unit=a[common[0]][2],
            pairs=pairs,summary=summary,unmatched_baseline_seeds=sorted(set(a)-set(b)),unmatched_candidate_seeds=sorted(set(b)-set(a)),validation_status=STATUS)
    if common: raise ValueError('Common seeds exist: use paired analysis (unpaired independence is not justified)')
    if not a or not b: raise ValueError('Two nonempty groups required')
    sa=statistics([v[0] for v in a.values()],[v[1] for v in a.values()]);sb=statistics([v[0] for v in b.values()],[v[1] for v in b.values()])
    return dict(design='UNPAIRED',baseline=sa,candidate=sb,absolute_difference=sb['mean']-sa['mean'],
        percent_change=None if abs(sa['mean'])<1e-12 else 100*(sb['mean']-sa['mean'])/sa['mean'],validation_status=STATUS)
