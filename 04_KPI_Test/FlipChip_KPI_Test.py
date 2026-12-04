"""Kinematic scene verification; not physical metrology or GUI safety validation."""
import csv
import math
import time
from pathlib import Path
from datetime import datetime
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

sim = RemoteAPIClient().require('sim')
axes = ('X','Y','Z','Theta')
joints = {a:sim.getObject('/'+a+'_joint') for a in axes}
limits = {'X':(-12.5,12.5),'Y':(-12.5,12.5),'Z':(0,25),'Theta':(-5,5)}
scale = {'X':.001,'Y':.001,'Z':-.001,'Theta':math.pi/180}
rows=[]
path=Path(__file__).resolve().parent / ('KPI_Motion_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')

def read(a):
    return sim.getJointPosition(joints[a])/scale[a]

def move(a,target):
    lo,hi=limits[a]
    if not lo <= target <= hi: raise ValueError('Travel limit')
    if a!='Z' and abs(read('Z'))>.001: raise RuntimeError('Z must be HOME')
    sim.setJointPosition(joints[a],target*scale[a])
    return read(a)

def record(test,a,trial,target,actual,tol,unit,elapsed=''):
    error=actual-target
    ok=abs(error)<=tol
    rows.append([test,a,trial,target,actual,error,tol,unit,elapsed,'PASS' if ok else 'FAIL'])
    print(f'{test:20} {a:5} #{trial:2} target={target:.6f} actual={actual:.6f} {unit}  '+('PASS' if ok else 'FAIL'),flush=True)

def timed_move(target,speed):
    a='Z'; start=read(a); distance=abs(target-start); duration=distance/speed
    t0=time.monotonic()
    while True:
        r=min(1,(time.monotonic()-t0)/duration)
        actual=move(a,start+(target-start)*r)
        if r>=1: break
        time.sleep(.05)
    elapsed=time.monotonic()-t0
    return abs(actual-start)/elapsed,elapsed

if any(abs(read(a))>.001 for a in axes):
    raise RuntimeError('Return all axes to HOME in GUI before running.')
if sim.getSimulationState()!=sim.simulation_stopped:
    raise RuntimeError('Stop CoppeliaSim simulation first.')
print('Keep other controllers closed. Kinematic motion test; Ctrl+C to abort.',flush=True)
try:
    for a in axes:
        unit='deg' if a=='Theta' else 'mm'
        for i,target in enumerate(limits[a],1):
            record('Travel endpoint',a,i,target,move(a,target),.001,unit)
        move(a,0)
    for a,target,tol in [('X',5,.005),('Y',5,.005),('Z',20,.05)]:
        values=[]
        for i in range(1,11):
            move(a,0)
            actual=move(a,target); values.append(actual)
            record('Repeated target',a,i,target,actual,tol,'mm')
        mean=sum(values)/len(values)
        record('Max spread from mean',a,0,0,max(abs(v-mean) for v in values),tol,'mm')
        move(a,0)
    for a in ('X','Y'):
        move(a,0); before=read(a); after=move(a,.005)
        record('5 um command',a,1,.005,after-before,.0005,'mm')
        move(a,0)
    for i,speed in enumerate((.1,1,2),1):
        move('Z',0)
        actual,elapsed=timed_move(1,speed)
        record('Timed Z test','Z',i,speed,actual,speed*.10,'mm/s',elapsed)
        move('Z',0)
finally:
    try:
        move('Z',0)
        for a in ('X','Y','Theta'): move(a,0)
    finally:
        with path.open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f); w.writerow(['test','axis','trial','target','actual','error','tolerance','unit','elapsed_s','result']); w.writerows(rows)
        print('\nCSV:',path,flush=True)
        print('PASS:',sum(r[-1]=='PASS' for r in rows),'/',len(rows),flush=True)
        print('These are simulator joint readbacks, not measured physical repeatability.',flush=True)
