from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import cv2
import numpy as np
import math
import time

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
    cv2.imshow('Vision AutoAlign V3',img)
    return cv2.waitKey(30)&255 == ord('q')

if abs(sim.getJointPosition(z))>1e-6:
    raise RuntimeError('Return Z to HOME first')
# HOME is used ONLY to capture the known-good reference before the test.
move(np.zeros(3))
_,reference=capture()
move(np.array([3.,-2.,2.]))
q=np.array([sim.getJointPosition(j) for j in joints])/scale
img,mask=capture(); best=score(mask)
print('Initial overlap:',best,flush=True)
step=np.array([1.,1.,1.])
cancelled=show(img,mask,best,'BEFORE ALIGNMENT')
try:
    for iteration in range(40):
        if cancelled or best>=.995: break
        winner=q.copy(); value=best
        for axis in range(3):
            for sign in (-1,1):
                trial=q.copy(); trial[axis]+=sign*step[axis]
                if np.any(np.abs(trial)>limits): continue
                move(trial)
                try:
                    img,mask=capture(); s=score(mask)
                except RuntimeError:
                    move(q); continue
                if s>value+1e-7:
                    winner=trial.copy(); value=s
                if show(img,mask,s,'TESTING CORRECTION'):
                    cancelled=True; break
            if cancelled: break
        if cancelled: break
        if value>best+1e-7:
            q=winner; best=value
        else:
            step*=.5
        move(q)
        img,mask=capture(); best=score(mask)
        print(f'Iteration {iteration+1}: overlap={best:.6f}, step={step}',flush=True)
        cancelled=show(img,mask,best,'ALIGNING')
        if max(step)<.03125: break
finally:
    move(q)

img,mask=capture(); best=score(mask)
success=best>=.995 and not cancelled
status='ALIGNMENT COMPLETE' if success else ('CANCELLED' if cancelled else 'ALIGNMENT NOT CONVERGED')
print(status)
print('Final overlap:',best)
print('Final axis positions (verification only):',np.array([sim.getJointPosition(j) for j in joints])/scale)
print('Success:',success)
if not cancelled:
    show(img,mask,best,status)
    cv2.waitKey(0)
cv2.destroyAllWindows()
