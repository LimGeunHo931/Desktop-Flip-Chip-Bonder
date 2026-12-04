from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import cv2
import numpy as np
import math
import time
import csv
from pathlib import Path
from datetime import datetime

client = RemoteAPIClient()
sim = client.require('sim')
sensor = sim.getObject('/Bonding_Vision')
joints = [sim.getObject('/'+a+'_joint') for a in ('X','Y','Theta')]
z = sim.getObject('/Z_joint')
scale = np.array([.001,.001,math.pi/180])
limits = np.array([12.5,12.5,5.])

def move(q):
    if abs(sim.getJointPosition(z)) > 1e-6:
        raise RuntimeError('Z must be at HOME')
    if np.any(np.abs(q)>limits+1e-9):
        raise RuntimeError('Axis limit')
    for j,p in zip(joints,q*scale):
        sim.setJointPosition(j,float(p))
    time.sleep(.15)

def capture():
    sim.handleVisionSensor(sensor)
    raw,res = sim.getVisionSensorImg(sensor)
    img = np.frombuffer(raw,np.uint8).reshape(res[1],res[0],3)
    img = cv2.cvtColor(cv2.flip(img,0),cv2.COLOR_RGB2BGR)
    mask = cv2.inRange(cv2.cvtColor(img,cv2.COLOR_BGR2HSV),np.array([35,70,40]),np.array([85,255,255]))
    contours,_ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    if not contours: raise RuntimeError('Substrate not detected')
    c=max(contours,key=cv2.contourArea)
    if cv2.contourArea(c)<500: raise RuntimeError('Substrate too small')
    x,y,w,h=cv2.boundingRect(c)
    if x<=0 or y<=0 or x+w>=res[0] or y+h>=res[1]:
        raise RuntimeError('Substrate clipped by image boundary')
    mask=np.zeros_like(mask)
    cv2.drawContours(mask,[c],-1,255,cv2.FILLED)
    return img,mask

def score(mask):
    a=mask>0; b=reference>0
    return float(np.count_nonzero(a&b)/np.count_nonzero(a|b))

def show(img,mask,value,status):
    c,_=cv2.findContours(reference,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(img,c,-1,(0,0,255),2)
    c,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(img,c,-1,(0,255,255),1)
    cv2.putText(img,status,(10,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,0),2)
    cv2.putText(img,f'Overlap: {100*value:.2f}%',(10,50),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,255,255),2)
    cv2.imshow('Vision KPI Test',img)
    return cv2.waitKey(30)&255 == ord('q')

if abs(sim.getJointPosition(z))>1e-6:
    raise RuntimeError('Return Z to HOME first')
if np.max(np.abs(np.array([sim.getJointPosition(j) for j in joints])/scale))>0.001:
    raise RuntimeError('Return all axes to HOME first')
_,reference=capture()
path=Path(__file__).resolve().parent / ('KPI_Vision_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')
cases=[(3,-2,2),(-3,2,-2),(2,3,-1),(-2,-3,3),(1.5,-2.5,1.5)]
fields=['case','initial_X_mm','initial_Y_mm','initial_Theta_deg','initial_IoU_pct','final_IoU_pct','iterations','elapsed_s','final_X_mm','final_Y_mm','final_Theta_deg','result','note']
class Cancelled(Exception): pass

def run(start):
    move(np.array(start,dtype=float))
    q=np.array([sim.getJointPosition(j) for j in joints])/scale
    t0=time.perf_counter(); iterations=0
    initial=None; best=None; note=''; result='FAIL'
    try:
        img,mask=capture(); initial=best=score(mask)
        if show(img,mask,best,'BEFORE ALIGNMENT'): raise Cancelled()
        step=np.ones(3)
        while best<.995 and iterations<40 and max(step)>=.03125:
            winner=q.copy(); value=best
            for axis in range(3):
                for sign in (-1,1):
                    trial=q.copy(); trial[axis]+=sign*step[axis]
                    if np.any(np.abs(trial)>limits): continue
                    move(trial)
                    try:
                        img,mask=capture(); v=score(mask)
                    except RuntimeError:
                        move(q); continue
                    if v>value+1e-7: winner=trial.copy(); value=v
                    if show(img,mask,v,'TESTING CORRECTION'): raise Cancelled()
                    move(q)
            if value>best+1e-7: q=winner
            else: step*=.5
            move(q); img,mask=capture(); best=score(mask); iterations+=1
            if show(img,mask,best,'ALIGNING'): raise Cancelled()
        result='PASS' if best>=.995 else 'FAIL'
        if result=='FAIL': note='IoU threshold not reached'
    except Cancelled:
        result='CANCELLED'; note='User cancelled'
    except RuntimeError as e:
        note=str(e)
    finally:
        move(q)
    try:
        img,mask=capture(); best=score(mask)
    except RuntimeError as e:
        best=None; note=str(e)
        if result!='CANCELLED': result='FAIL'
    if result=='PASS' and (best is None or best<.995): result='FAIL'
    elapsed=time.perf_counter()-t0
    final=np.array([sim.getJointPosition(j) for j in joints])/scale
    return [*start, None if initial is None else 100*initial,None if best is None else 100*best,iterations,round(elapsed,3),*final,result,note]

results=[]
try:
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f); writer.writerow(fields); f.flush()
        for i,start in enumerate(cases,1):
            row=run(start); writer.writerow([i,*row]); f.flush(); results.append(row)
            print(f'Case {i}: {row[-2]} | Initial IoU={row[3]} | Final IoU={row[4]} | Iterations={row[5]} | Residual={row[7:10]}',flush=True)
            if row[-2]=='CANCELLED': break
finally:
    move(np.zeros(3)); cv2.destroyAllWindows()
print(f'PASS: {sum(r[-2]=="PASS" for r in results)}/{len(cases)}')
print('CSV saved:',path)
