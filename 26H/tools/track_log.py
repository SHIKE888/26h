import csv, time, sys
from pathlib import Path
import serial

folder=Path(__file__).resolve().parents[1]/'build'/'tracklogs'
folder.mkdir(parents=True,exist_ok=True)
path=folder/time.strftime('track-%Y%m%d-%H%M%S.csv')
keys='host_s target_a speed_a target_b speed_b ms frame x filtered error angle_cdeg tx busy mask turn'.split()
with serial.Serial(sys.argv[1] if len(sys.argv)>1 else 'COM8',115200,timeout=1) as port, path.open('x',newline='',buffering=1) as log:
    print(path,flush=True)
    writer=csv.writer(log);writer.writerow(keys)
    start=time.monotonic(); last=start; moving=False
    while time.monotonic()-start<1800 and not (folder/'stop.flag').exists():
        raw=port.readline(256)
        if not raw.endswith(b'\n'): continue
        try: row=list(map(int,raw.split(b',')))
        except ValueError: continue
        if len(row)!=14: continue
        now=time.monotonic();writer.writerow([round(now-start,3),*row])
        if any(row[:4]):
            if not moving: print('motion',row,flush=True)
            moving=True;last=now
        elif moving and now-last>2:
            print('stopped',row,flush=True);moving=False
