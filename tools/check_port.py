"""Compare actual C++ detector features/decisions against Python on UEA."""
import argparse, json, subprocess, os
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parents[1]
import detector_reference as reference

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--executable',type=Path,default=root/'tools'/('replay.exe' if os.name=='nt' else 'replay'))
    parser.add_argument('--dataset',type=Path,help='Optional downloaded UEA Epilepsy.zip; no dataset needed for synthetic checks')
    args=parser.parse_args()
    args.executable=args.executable.resolve()
    if not args.executable.is_file():parser.error('Compile tools/replay.cpp first; see USB_TESTING.txt')
    model=reference.load_config()['tree']
    errors=np.zeros(4);windows=0;clips=0
    for split in (['TRAIN','TEST'] if args.dataset else []):
        data,labels=reference.load_dataset(args.dataset,split)
        for clip in data:
            wire='R\n'+''.join(','.join(format(float(v),'.9g') for v in row)+'\n' for row in clip)
            result=subprocess.run([args.executable],input=wire,text=True,capture_output=True,check=True)
            actual=np.array([[float(v) for v in row.split(',')] for row in result.stdout.splitlines()])
            features=reference.window_features(clip)
            expected=features
            assert actual.shape==(9,6),actual.shape
            errors=np.maximum(errors,np.max(abs(actual[:,:4]-expected),axis=0))
            flags=np.array([reference.predict(model,row) for row in features])
            streak=0;active=[]
            for flag in flags:
                streak=streak+1 if flag else 0;active.append(streak>=3)
            assert np.array_equal(actual[:,4].astype(bool),flags),'Window decision mismatch'
            assert np.array_equal(actual[:,5].astype(bool),active),'Persistence mismatch'
            windows+=len(flags);clips+=1
    # Stationary, periodic and reset-between-sessions cases, beyond archive clips.
    t=np.arange(206)/16
    signals=[np.zeros((206,3)),np.tile([0,0,1.0],(206,1))]
    for hz in [1,3.5,6]:signals.append(np.column_stack([np.sin(2*np.pi*hz*t),np.zeros(206),np.ones(206)]))
    for clip in signals:
        wire='R\n'+''.join(','.join(format(float(v),'.9g') for v in row)+'\n' for row in clip)
        actual=np.array([[float(v) for v in row.split(',')] for row in subprocess.run([args.executable],input=wire,text=True,capture_output=True,check=True).stdout.splitlines()])
        flags=[reference.predict(model,row) for row in reference.window_features(clip)]
        assert np.array_equal(actual[:,4].astype(bool),flags),'Synthetic decision mismatch'
    # Invalid sample clears a partially filled buffer; no premature window.
    wire='R\n'+'0,0,1\n'*63+'nan,0,1\n'+'0,0,1\n'*63
    assert not subprocess.run([args.executable],input=wire,text=True,capture_output=True,check=True).stdout
    assert np.all(errors < np.array([1e-6,2e-5,2e-5,2e-5])),errors
    report=dict(dataset_checked=bool(args.dataset),clips=clips,windows=windows,synthetic_cases=len(signals),decision_mismatches=0,max_absolute_feature_errors=errors.tolist())
    print(json.dumps(report,indent=2))
if __name__=='__main__':main()
