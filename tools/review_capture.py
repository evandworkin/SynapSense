"""Check recorded XIAO decisions against Python and plot a USB recording."""
import argparse,csv,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
from detector_reference import ReplayDetector, load_config

def main():
    p=argparse.ArgumentParser();p.add_argument('csv',type=Path);args=p.parse_args()
    rows=list(csv.DictReader(args.csv.open()))
    if not rows:raise SystemExit('Empty capture')
    config=load_config()
    replay=ReplayDetector(config['tree'],config['consecutive'])
    mismatches=[];checked=0;gaps=0;previous=None
    times=[];elapsed=0;deltas=[]
    for i,r in enumerate(rows):
        timestamp=int(r['t_us']);seq=int(r['seq'])
        if previous is not None:
            dt=(timestamp-previous[0])&0xffffffff;elapsed+=dt/1e6;deltas.append(dt)
            # Firmware resets its buffer if a sample is >5ms late.
            if seq!=previous[1]+1 or dt>67500 or seq==0:
                replay.reset();gaps+=1
        times.append(elapsed);previous=(timestamp,seq)
        if int(r['valid'])==0:replay.reset();continue
        expected=replay.update([float(r[k]) for k in ['ax_g','ay_g','az_g']])
        board_checked=bool(int(r['checked']))
        if (expected is not None)!=board_checked:mismatches.append(dict(row=i,reason='window schedule'))
        elif board_checked:
            checked+=1
            if bool(expected)!=bool(int(r['active'])):mismatches.append(dict(row=i,reason='active decision'))
    report=dict(samples=len(rows),checked_windows=checked,replay_mismatches=mismatches,resets_or_gaps=gaps,invalid_samples=sum(int(r['valid'])==0 for r in rows),events=sum(int(r['event']) for r in rows),sample_interval_us=dict(min=min(deltas) if deltas else None,max=max(deltas) if deltas else None,median=float(np.median(deltas)) if deltas else None),dropped_lines=int(rows[-1]['dropped_lines']))
    args.csv.with_suffix('.review.json').write_text(json.dumps(report,indent=2))
    fig,axes=plt.subplots(2,1,figsize=(11,6),sharex=True)
    for axis in ['ax_g','ay_g','az_g']:axes[0].plot(times,[float(r[axis]) for r in rows],label=axis)
    axes[0].set_ylabel('Acceleration (g)');axes[0].legend();axes[0].set_title(rows[0]['activity'])
    axes[1].step(times,[int(r['active']) for r in rows],where='post',label='Detector active')
    axes[1].set_xlabel('Seconds');axes[1].set_ylabel('Flag');axes[1].legend();fig.tight_layout();fig.savefig(args.csv.with_suffix('.png'),dpi=150)
    print(json.dumps(report,indent=2))
    if mismatches:raise SystemExit(1)
if __name__=='__main__':main()
