"""Portable Python reference for the firmware's four selected UEA features."""
import json
from pathlib import Path
from zipfile import ZipFile
import numpy as np
from scipy.signal import detrend

FS=16; WINDOW=64; STRIDE=16
NAMES=['dominant_hz','high_band_fraction','axis_dominance','autocorrelation']

def load_config():
    return json.loads(Path(__file__).with_name('detector.json').read_text())

def features(x):
    x=np.asarray(x,dtype=float)
    if x.shape!=(WINDOW,3) or not np.isfinite(x).all():
        raise ValueError('Expected 64 finite three-axis acceleration samples')
    a=detrend(x,axis=0)
    power=np.sum(abs(np.fft.rfft(a*np.hanning(WINDOW)[:,None],axis=0))**2,axis=1)
    freq=np.fft.rfftfreq(WINDOW,1/FS)
    power[freq<.5]=0
    dominant=freq[int(np.argmax(power))]
    high=power[(freq>=3)&(freq<=7)].sum()/max(power.sum(),1e-12)
    energy=np.sum(a*a,axis=0)
    axis=energy.max()/max(energy.sum(),1e-12)
    ac=max(np.sum(a[:-lag]*a[lag:])/max(np.sqrt(np.sum(a[:-lag]**2)*np.sum(a[lag:]**2)),1e-12) for lag in range(3,17))
    return np.array([dominant,high,axis,ac])

def window_features(clip):
    return np.array([features(clip[start:start+WINDOW]) for start in range(0,len(clip)-WINDOW+1,STRIDE)])

def predict(node,row):
    if 'feature' not in node:return node['predict']
    branch='left' if row[NAMES.index(node['feature'])]<=node['threshold'] else 'right'
    return predict(node[branch],row)

class ReplayDetector:
    def __init__(self,model,consecutive):
        self.model=model;self.required=consecutive;self.reset()
    def reset(self):
        self.samples=[];self.count=0;self.streak=0
    def update(self,sample):
        sample=np.asarray(sample,dtype=float)
        if sample.shape!=(3,) or not np.isfinite(sample).all():
            self.reset();raise ValueError('Invalid acceleration sample: detector reset')
        self.samples.append(sample.copy());self.samples=self.samples[-WINDOW:];self.count+=1
        if self.count<WINDOW or (self.count-WINDOW)%STRIDE:return None
        self.streak=self.streak+1 if predict(self.model,features(self.samples)) else 0
        return self.streak>=self.required

def load_dataset(archive,split):
    with ZipFile(archive) as z:
        text=z.read(f'Epilepsy_{split}.ts').decode('utf-8',errors='replace')
    clips=[];labels=[]
    for line in text.split('@data',1)[1].strip().splitlines():
        parts=line.strip().split(':')
        clip=np.array([[float(v) for v in axis.split(',')] for axis in parts[:3]]).T
        if clip.shape!=(206,3) or not np.isfinite(clip).all():raise ValueError('Unexpected UEA record')
        clips.append(clip);labels.append(parts[3])
    return np.stack(clips),np.array(labels)
