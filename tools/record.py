"""USB recorder. Install tools/requirements.txt with your Python interpreter."""
import argparse, csv, json, math, re, time
from datetime import datetime, timezone
from pathlib import Path
import serial
from serial.tools.list_ports import comports

def select_port(explicit):
    if explicit:return explicit
    candidates=[p.device for p in comports() if p.vid==0x2886 and p.pid==0x8045]
    if len(candidates)==1:return candidates[0]
    if not candidates:raise ValueError("No running XIAO detected. List ports with python -m serial.tools.list_ports -v, then pass --port PORT.")
    raise ValueError("Multiple XIAO boards detected; choose one with --port PORT: "+", ".join(candidates))
FIELDS='seq t_us ax_g ay_g az_g gx_dps gy_dps gz_dps valid ready checked positive streak active event dominant_hz high_band axis_dominance autocorrelation dropped_lines'.split()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',help='Serial port; auto-detect a single running XIAO if omitted');p.add_argument('--label',required=True)
    p.add_argument('--seconds',type=float,default=30)
    p.add_argument('--output',type=Path,default=Path(__file__).resolve().parents[1]/'recordings')
    args=p.parse_args()
    if args.seconds<=0 or not math.isfinite(args.seconds):p.error('--seconds must be finite and positive')
    try:args.port=select_port(args.port)
    except ValueError as error:p.error(str(error))
    args.output.mkdir(parents=True,exist_ok=True)
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    name=stamp+'_'+re.sub('[^A-Za-z0-9_-]','_',args.label)
    base=args.output/name;count=0;events=0;malformed=0;gaps=0;lastseq=None;ack=False
    started=time.monotonic()
    try:
        with serial.Serial(args.port,115200,timeout=.25,write_timeout=1) as port, base.with_suffix('.csv').open('x',newline='') as csvfile, base.with_suffix('.log').open('x') as log:
            writer=csv.writer(csvfile);writer.writerow(['host_utc','activity']+FIELDS)
            port.reset_input_buffer();port.write(b'R');port.flush()
            print('Waiting for firmware reset acknowledgement...',flush=True)
            while not ack and time.monotonic()-started<8:
                line=port.readline().decode('utf-8',errors='replace').strip()
                if line:log.write(line+'\n')
                ack=line=='# RESET'
            if not ack:raise RuntimeError('No # RESET received. Check serial port, firmware and closed Serial Monitor.')
            print(f'Recording {args.label} for {args.seconds:g} seconds. Ctrl+C stops early.',flush=True)
            deadline=time.monotonic()+args.seconds
            try:
                while time.monotonic()<deadline:
                    line=port.readline().decode('utf-8',errors='replace').strip()
                    if not line:continue
                    log.write(line+'\n')
                    if line.startswith('#'):
                        print(line,flush=True);continue
                    parts=line.split(',')
                    if parts[0]!='D' or len(parts)!=len(FIELDS)+1:malformed+=1;continue
                    try:
                        nums=[float(v) for v in parts[1:]]
                        if not all(math.isfinite(v) for v in nums):raise ValueError()
                        seq=int(parts[1])
                    except ValueError:malformed+=1;continue
                    if lastseq is not None and seq!=lastseq+1:gaps+=1
                    lastseq=seq
                    writer.writerow([datetime.now(timezone.utc).isoformat(),args.label]+parts[1:]);count+=1
                    if int(parts[15]):events+=1
                    if int(parts[11]):
                        print(f'{count} samples | streak {parts[13]} | active {parts[14]}',flush=True)
                    if count%16==0:csvfile.flush();log.flush()
            except KeyboardInterrupt:print('Stopped early.')
    except (serial.SerialException,RuntimeError,OSError) as error:
        print(f'Recording failed: {error}');raise SystemExit(1)
    summary=dict(port=args.port,label=args.label,samples=count,events=events,sequence_gaps=gaps,malformed_lines=malformed,reset_acknowledged=ack)
    base.with_suffix('.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2));print('Saved:',base.with_suffix('.csv'))
    if not count:raise SystemExit('No data captured.')
if __name__=='__main__':main()
