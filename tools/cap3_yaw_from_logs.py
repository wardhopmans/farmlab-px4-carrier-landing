# Heading error in the descent and detection rate per flight of 4 Nov 2026, from the lab data
# repository (github.com/wardhopmans/lab-data-farmlab, cloned at ~/MDP/lab-data-farmlab).
# Run: python3 tools/cap3_yaw_from_logs.py, with the lab data repository cloned at ~/MDP/lab-data-farmlab
import csv, math, glob, os, statistics as st
D='/home/ward/MDP/lab-data-farmlab/2026-11-04'
def wrap(a):
    return (a+180)%360-180
runs=['c62','c63','c64','c65','c66','c67','c70','c71','c72','c73','c74','c76','c77','c78','c79','c80','c81','c83','c84']
phases=set(); out=[]
for r in runs:
    f=f'{D}/{r}.csv'
    if not os.path.exists(f): print('missing',r); continue
    rows=list(csv.DictReader(open(f)))
    for x in rows: phases.add(x['phase'])
    # descent rows with a fresh detection and a deck heading estimate
    des=[x for x in rows if x['phase'].startswith('desc')]
    def fl(v):
        try: return float(v)
        except: return float('nan')
    err=[]; t_last=None; alt_last=None; e_last=None
    for x in des:
        y=fl(x['yaw']); ey=fl(x['est_yaw']); age=fl(x['vis_age'])
        if math.isnan(y) or math.isnan(ey) or age>0.3: continue
        # yaw in rad? check magnitude
        e=wrap(math.degrees(y)-math.degrees(ey)) if abs(y)<7 else wrap(y-ey)
        err.append(abs(e)); t_last=fl(x['t']); alt_last=fl(x['alt']); e_last=e
    # detection rate over loop-closed rows: distinct det_t per second
    lc=[x for x in rows if x['loop_closed']=='1']
    rate=float('nan')
    if len(lc)>20:
        ts=[fl(x['t']) for x in lc]; dets=sorted(set(fl(x['det_t']) for x in lc if fl(x['det_t'])>0))
        span=ts[-1]-ts[0]; rate=len(dets)/span if span>0 else float('nan')
    out.append((r,len(des),len(err),st.median(err) if err else float('nan'),max(err) if err else float('nan'),e_last,alt_last,rate))
print('phases:',sorted(phases))
print('run  desc_rows  fresh  |yawerr| median  max   at_last_decode  alt_last  det/s(loop closed)')
for o in out: print('%-4s %6d %6d %8.1f %8.1f %10.1f %8.2f %8.1f'%(o[0],o[1],o[2],o[3],o[4],o[5] if o[5] is not None else float('nan'),o[6] if o[6] else float('nan'),o[7]))
allmed=[o[3] for o in out if not math.isnan(o[3])]; alllast=[abs(o[5]) for o in out if o[5] is not None]
print('over runs: median of medians %.1f deg; median |err| at last decode %.1f deg; max at last decode %.1f deg'%(st.median(allmed),st.median(alllast),max(alllast)))
rates=[o[7] for o in out if not math.isnan(o[7])]; print('detections/s: median %.1f, min %.1f, max %.1f over %d runs'%(st.median(rates),min(rates),max(rates),len(rates)))
