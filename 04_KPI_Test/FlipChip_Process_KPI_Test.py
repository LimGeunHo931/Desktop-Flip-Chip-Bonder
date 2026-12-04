import tkinter as tk
from tkinter import messagebox, ttk
import math
import csv
from datetime import datetime
import time
import cv2
import numpy as np
from pathlib import Path
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')
axes = ('X', 'Y', 'Z', 'Theta')
joints = {a: sim.getObject('/' + a + '_joint') for a in axes}
sensor = sim.getObject('/Bonding_Vision')
chip = sim.getObject('/Chip')
substrate = sim.getObject('/Substrate')
chip_parent = sim.getObjectParent(chip)
# Require a loaded chip underneath the Z head at startup.
ancestor = chip_parent
while ancestor != -1 and ancestor != joints['Z']:
    ancestor = sim.getObjectParent(ancestor)
if ancestor != joints['Z']:
    raise RuntimeError('Load Chip under Z moving head before starting GUI.')
chip_initial_pose = sim.getObjectPose(chip, chip_parent)
# Calibrated startup pose: Z home, chip under tool.
if abs(sim.getJointPosition(joints['Z'])) > 1e-6:
    raise RuntimeError('Start with Z at HOME.')
chip_world_pose = sim.getObjectPose(chip, -1)

root = tk.Tk()
root.title('Flip-Chip Bonder - Process KPI Recorder')
root.geometry('1160x820')
root.minsize(1050,740)
BG, PANEL, GREEN = '#182233', '#29384D', '#55DD88'
root.configure(bg=BG)
limits = {'X':(-12.5,12.5),'Y':(-12.5,12.5),'Z':(0,25),'Theta':(-5,5)}
step = tk.DoubleVar(value=1)
speed = tk.DoubleVar(value=2)
temp_target = tk.StringVar(value='300')
force_target = tk.StringVar(value='20')
force_limit = tk.StringVar(value='30')
dwell = tk.StringVar(value='3')
temp = tk.DoubleVar(value=25)
force = tk.DoubleVar(value=0)
status = tk.StringVar(value='READY')
phase = tk.StringVar(value='STANDBY')
log = tk.StringVar(value='Press LOAD CHIP to simulate manual placement.')
chip_state = tk.StringVar(value='UNLOADED')
vacuum = tk.StringVar(value='OFF')
progress = tk.DoubleVar(value=0)
vision_text = tk.StringVar(value='Set reference at HOME before alignment.')
overlap_text = tk.StringVar(value='--')
reference_mask = None
preview_enabled = True
preview_job = None
vision_axes = ('X','Y','Theta')
positions, labels = {}, {}
busy = stopped = auto_running = False
job = None
recipe = None
# Hide the reusable demo die until the operator loads it.
chip_layer = sim.getObjectInt32Param(chip, sim.objintparam_visibility_layer)
sim.setObjectInt32Param(chip, sim.objintparam_visibility_layer, 0)

# All linear GUI values are mm; positive Z means downward.
def to_sim(a,v):
    return math.radians(v) if a=='Theta' else (-v if a=='Z' else v)/1000

def from_sim(a,v):
    return math.degrees(v) if a=='Theta' else v*1000*(-1 if a=='Z' else 1)

def read(a):
    return from_sim(a, sim.getJointPosition(joints[a]))

def show(a):
    labels[a].config(text=f'{positions[a]:.3f} '+('°' if a=='Theta' else 'mm'))

def refresh():
    for a in axes:
        positions[a]=read(a)
        show(a)

def set_axis(a,v):
    sim.setJointPosition(joints[a],to_sim(a,v))
    positions[a]=read(a)
    show(a)

def set_status(s,c=GREEN):
    status.set(s)
    status_label.config(fg=c)

def schedule(ms,fn):
    global job
    def run():
        global job
        job=None
        if stopped: return
        try: fn()
        except Exception as e: fault(e)
    job=root.after(ms,run)

def emergency_stop():
    global stopped,busy,auto_running,job
    stopped=True
    busy=auto_running=False
    if job is not None:
        root.after_cancel(job)
        job=None
    # Virtual actuator command stopped; not a physical safety circuit.
    set_status('EMERGENCY STOP','#FF5555')
    phase.set('STOPPED')
    kpi_finish('STOPPED')
    log.set('Motion and process commands stopped. Reset required.')

def fault(e):
    emergency_stop()
    log.set('ERROR: '+str(e))

def reset():
    global stopped
    if busy or auto_running: return
    try:
        refresh()
        stopped=False
        force.set(0)
        progress.set(0)
        phase.set('STANDBY')
        set_status('READY')
        log.set('Reset complete. Check chip state and HOME if required.')
    except Exception as e: fault(e)

def smooth_move(a,target,done=None):
    global busy
    if stopped: return
    lo,hi=limits[a]
    if not math.isfinite(target) or not lo<=target<=hi:
        fault(f'{a} travel limit exceeded'); return
    start=read(a)
    velocity=recipe['speed'] if auto_running and recipe else speed.get()
    duration=abs(target-start)/velocity
    t0=time.monotonic()
    busy=True
    if not auto_running: set_status('MOVING','#55AAFF')
    def tick():
        global busy
        r=min(1,(time.monotonic()-t0)/duration) if duration else 1
        set_axis(a,start+(target-start)*r)
        if r<1:
            schedule(50,tick)
        else:
            if abs(positions[a]-target)>0.001:
                fault(f'{a} target not reached'); return
            busy=False
            if not auto_running: set_status('READY')
            if done: done()
            else: log.set(f'{a} movement completed.')
    tick()

def manual(a,d):
    if stopped or busy or auto_running: return
    if chip_state.get() == 'PLACED' and a == 'Z':
        log.set('VACUUM ON before moving Z.'); return
    try:
        target=round(read(a)+d*step.get(),4)
        lo,hi=limits[a]
        if not lo<=target<=hi:
            log.set(f'{a} limit exceeded: {lo} to {hi}')
            return
        # Avoid lateral movement with head lowered.
        if a!='Z' and abs(read('Z'))>0.001:
            log.set('Retract Z to HOME before XY/Theta motion.'); return
        smooth_move(a,target)
    except Exception as e: fault(e)

def sequence(commands,done):
    if stopped: return
    if not commands: done(); return
    a,v=commands[0]
    smooth_move(a,v,lambda:sequence(commands[1:],done))

def home():
    global auto_running,recipe
    if stopped or busy or auto_running: return
    if chip_state.get() == 'PLACED':
        log.set('VACUUM ON before homing.'); return
    recipe=None
    auto_running=True
    set_status('HOMING','#55AAFF')
    phase.set('HOME')
    def done():
        global auto_running
        auto_running=False
        set_status('READY')
        phase.set('STANDBY')
        log.set('All axes at home.')
    try: sequence([('Z',0),('X',0),('Y',0),('Theta',0)],done)
    except Exception as e: fault(e)

def read_recipe():
    r=dict(temp=float(temp_target.get()),force=float(force_target.get()),limit=float(force_limit.get()),dwell=float(dwell.get()),speed=float(speed.get()))
    if not all(math.isfinite(v) for v in r.values()): raise ValueError('Finite numbers required.')
    if not 25<=r['temp']<=300: raise ValueError('Temperature: 25 to 300 C')
    if not 0<r['force']<=r['limit']<=100: raise ValueError('Require 0 < target force <= force limit <= 100 N (demo range).')
    if not 0.5<=r['dwell']<=60: raise ValueError('Dwell: 0.5 to 60 s')
    if not 0.1<=r['speed']<=2: raise ValueError('Speed: 0.1 to 2')
    return r

# Process KPI logging: actual GUI software values, not physical sensors.
kpi_run = None

def kpi_sample(*args):
    if kpi_run is None:
        return
    now = time.monotonic()
    kpi_run['rows'].append(dict(time_s=round(now-kpi_run['start'],6),
        phase=phase.get(), temperature_C=temp.get(), force_N=force.get()))

def kpi_stage(name):
    global kpi_run
    now = time.monotonic()
    if name == 'PRECHECK':
        kpi_run = dict(start=now, recipe=recipe.copy(), rows=[], stages={},
                       dwell_end=None, dwell_samples=None,
                       stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    if kpi_run is None:
        return
    kpi_run['stages'][name] = now
    kpi_sample()
    if name == 'COMPLETE':
        kpi_finish('COMPLETE')

def kpi_dwell_end():
    if kpi_run is not None:
        kpi_sample()
        kpi_run['dwell_end'] = time.monotonic()
        kpi_run['dwell_samples'] = [r.copy() for r in kpi_run['rows'] if r['phase']=='BONDING DWELL']

def kpi_finish(result):
    global kpi_run
    if kpi_run is None:
        return
    run, kpi_run = kpi_run, None
    r, st = run['recipe'], run['stages']
    total = time.monotonic()-run['start']
    samples = run['dwell_samples'] or []
    # Exclude the initial phase-transition sample; the dwell controller has
    # not yet issued its first hold command at that point.
    samples = samples[1:]
    dt = run['dwell_end']-st['BONDING DWELL'] if run['dwell_end'] is not None and 'BONDING DWELL' in st else None
    te = max((abs(x['temperature_C']-r['temp']) for x in samples),default=None)
    fe = max((abs(x['force_N']-r['force']) for x in samples),default=None)
    peak = max((x['force_N'] for x in run['rows']),default=0)
    def verdict(v,tol):
        return 'PASS' if result=='COMPLETE' and v is not None and v<=tol else 'NOT PASS'
    summary=dict(result=result,target_temperature_C=r['temp'],target_force_N=r['force'],
        force_limit_N=r['limit'],target_dwell_s=r['dwell'],speed_mm_s=r['speed'],
        initial_temperature_C=run['rows'][0]['temperature_C'],
        max_dwell_temperature_error_C=te,max_dwell_force_error_N=fe,
        peak_force_N=peak,actual_dwell_s=dt,
        dwell_error_s=abs(dt-r['dwell']) if dt is not None else None,
        heating_time_s=st['VISION ALIGNMENT']-st['THERMAL CONDITIONING'] if 'VISION ALIGNMENT' in st and 'THERMAL CONDITIONING' in st else None,
        alignment_time_s=st['Z APPROACH']-st['VISION ALIGNMENT'] if 'Z APPROACH' in st and 'VISION ALIGNMENT' in st else None,
        total_cycle_s=total,temperature_test=verdict(te,1.0),force_test=verdict(fe,0.5),
        dwell_test=verdict(abs(dt-r['dwell']) if dt is not None else None,0.5),
        force_limit_test=verdict(max(0,peak-r['limit']),0))
    try:
        folder=Path(__file__).resolve().parent
        for suffix,rows in [('Trace',run['rows']),('Summary',[summary])]:
            file=folder/f"KPI_Process_{run['stamp']}_{suffix}.csv"
            with file.open('w',newline='',encoding='utf-8-sig') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]))
                writer.writeheader(); writer.writerows(rows)
            print('CSV saved:',file,flush=True)
        print('PROCESS KPI:',summary,flush=True)
    except Exception as e:
        print('KPI export failed:',e,flush=True)

def stage(name,p,msg):
    phase.set(name); progress.set(p); log.set(msg)
    kpi_stage(name)

def auto_bonding():
    global auto_running,recipe
    if stopped or busy or auto_running: return
    try:
        if chip_state.get() != 'HELD' or vacuum.get() != 'ON' or sim.getObjectParent(chip)!=chip_parent:
            log.set('LOAD CHIP and VACUUM ON before AUTO BONDING.'); return
        if reference_mask is None:
            log.set('SET REFERENCE at HOME first.'); return
        if abs(read('Z')) > 0.001:
            log.set('Return Z to HOME before AUTO BONDING.'); return
        recipe=read_recipe()
    except ValueError as e:
        messagebox.showwarning('Recipe error',str(e)); return
    except Exception as e: fault(e); return
    auto_running=True
    force.set(0)
    set_status('AUTO BONDING','#55AAFF')
    stage('PRECHECK',5,'Keeping current XY/Theta position for vision alignment.')
    try: heating()
    except Exception as e: fault(e)

def heating():
    stage('THERMAL CONDITIONING',15,'Virtual temperature ramp, 60x accelerated.')
    initial=temp.get(); target=recipe['temp']
    # Linear endpoint-based approximation: 25 -> 300 C in 600 model seconds.
    duration=abs(target-initial)/(275/600*60)
    t0=time.monotonic()
    def tick():
        r=min(1,(time.monotonic()-t0)/duration) if duration else 1
        temp.set(round(initial+(target-initial)*r,1))
        progress.set(15+25*r)
        if r<1: schedule(100,tick)
        else: alignment()
    tick()

def capture_vision():
    sim.handleVisionSensor(sensor)
    raw,res=sim.getVisionSensorImg(sensor)
    img=np.frombuffer(raw,np.uint8).reshape(res[1],res[0],3)
    return cv2.cvtColor(cv2.flip(img,0),cv2.COLOR_RGB2BGR)


def substrate_mask(img):
    mask=cv2.inRange(cv2.cvtColor(img,cv2.COLOR_BGR2HSV),
                     np.array([35,70,40]),np.array([85,255,255]))
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    if not contours: raise RuntimeError('Substrate not detected')
    c=max(contours,key=cv2.contourArea)
    if cv2.contourArea(c)<500: raise RuntimeError('Substrate too small')
    x,y,w,h=cv2.boundingRect(c)
    if x<=0 or y<=0 or x+w>=img.shape[1] or y+h>=img.shape[0]:
        raise RuntimeError('Substrate clipped by image boundary')
    mask=np.zeros_like(mask)
    cv2.drawContours(mask,[c],-1,255,cv2.FILLED)
    return mask


def overlap(mask):
    if reference_mask is None or reference_mask.shape!=mask.shape:
        raise RuntimeError('Reference missing or resolution changed')
    a,b=mask>0,reference_mask>0
    return float(np.count_nonzero(a&b)/np.count_nonzero(a|b))


def render_vision(img,mask=None,value=None):
    if reference_mask is not None and reference_mask.shape==img.shape[:2]:
        c,_=cv2.findContours(reference_mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img,c,-1,(0,0,255),2)
    if mask is not None:
        c,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img,c,-1,(0,255,255),1)
    if value is not None:
        overlap_text.set(f'{100*value:.2f}%')
    else:
        overlap_text.set('--')
    rgb=cv2.cvtColor(cv2.resize(img,(400,300)),cv2.COLOR_BGR2RGB)
    ppm=b'P6\n400 300\n255\n'+rgb.tobytes()
    photo=tk.PhotoImage(data=ppm,format='PPM')
    vision_image.configure(image=photo)
    vision_image.image=photo


def preview_tick():
    global preview_job
    if preview_enabled and not stopped:
        try:
            img=capture_vision()
            try:
                mask=substrate_mask(img)
                value=overlap(mask) if reference_mask is not None and abs(read('Z'))<=0.001 else None
            except RuntimeError:
                mask=None; value=None
            render_vision(img,mask,value)
        except Exception as e:
            vision_text.set('Vision unavailable: '+str(e))
    preview_job=root.after(500,preview_tick)


def toggle_preview():
    global preview_enabled
    preview_enabled=not preview_enabled
    preview_button.config(text='LIVE VISION: ON' if preview_enabled else 'LIVE VISION: OFF')


def set_reference():
    global reference_mask
    if not idle(): return
    try:
        if any(abs(read(a))>0.001 for a in axes):
            log.set('HOME all axes and verify physical alignment before SET REFERENCE.'); return
        if chip_state.get()!='HELD':
            log.set('LOAD CHIP and VACUUM ON before capturing reference.'); return
        if not messagebox.askyesno('Reference','Is the substrate correctly aligned below the bonding tool at HOME?'):
            return
        img=capture_vision(); mask=substrate_mask(img)
        reference_mask=mask.copy()
        # Save evidence; reference is deliberately captured again each GUI session.
        np.savez(Path(__file__).resolve().parent/'vision_reference_v3.npz',mask=mask)
        render_vision(img,mask,1.0)
        vision_text.set('Reference captured at HOME')
        log.set('Reference saved. Jog XY/Theta to test or start bonding.')
    except Exception as e: fault(e)


def align_fail(msg):
    global auto_running,busy,recipe
    auto_running=busy=False
    recipe=None
    phase.set('ALIGNMENT FAILED')
    kpi_finish('ALIGNMENT FAILED')
    set_status('ALIGNMENT FAILED','#FF5555')
    vision_text.set(msg)
    log.set(msg+' — bonding blocked; Z remains at HOME.')


def start_alignment(done):
    # V3 greedy coordinate search: no programmed HOME return or injected error.
    if reference_mask is None or abs(read('Z'))>0.001:
        align_fail('Reference required and Z must be at HOME'); return
    stage('VISION ALIGNMENT',40,'Searching for the best substrate image overlap.')
    set_status('ALIGNING','#55AAFF')
    q=np.array([read(a) for a in vision_axes])
    increments=np.ones(3)
    iteration=0
    try:
        img=capture_vision(); mask=substrate_mask(img); best=overlap(mask)
        render_vision(img,mask,best)
    except Exception as e:
        align_fail(str(e)); return
    print('Initial overlap:',best,flush=True)

    def move_to(target,callback):
        if stopped: return
        if abs(read('Z'))>0.001:
            fault('Z left HOME during alignment'); return
        commands=[(a,float(v)) for a,v in zip(vision_axes,target) if abs(read(a)-v)>1e-6]
        sequence(commands,lambda:schedule(150,callback))

    def next_iteration():
        nonlocal iteration,best,q
        if stopped: return
        img=capture_vision(); mask=substrate_mask(img); best=overlap(mask)
        render_vision(img,mask,best)
        vision_text.set(f'Iteration {iteration} | overlap {best*100:.2f}%')
        if best>=.995:
            vision_text.set(f'ALIGNMENT COMPLETE | {best*100:.2f}%')
            print('ALIGNMENT COMPLETE',q,best,flush=True)
            done(); return
        if iteration>=40 or max(increments)<.03125:
            align_fail('Alignment did not converge'); return
        iteration+=1
        trials=[]
        for i,a in enumerate(vision_axes):
            for sign in (-1,1):
                trial=q.copy(); trial[i]+=sign*increments[i]
                if limits[a][0]<=trial[i]<=limits[a][1]: trials.append(trial)
        winner=q.copy(); value=best

        def evaluate(index):
            nonlocal winner,value,q,best
            if stopped: return
            if index==len(trials):
                if value>best+1e-7:
                    q=winner.copy(); best=value
                else:
                    increments[:] *= .5
                move_to(q,next_iteration); return
            trial=trials[index]
            def inspect():
                nonlocal winner,value
                img=capture_vision()
                try:
                    mask=substrate_mask(img); score=overlap(mask)
                except RuntimeError:
                    score=-1; mask=None
                render_vision(img,mask,score if score>=0 else None)
                if score>value+1e-7:
                    winner=trial.copy(); value=score
                move_to(q,lambda:evaluate(index+1))
            move_to(trial,inspect)
        evaluate(0)
    next_iteration()


def alignment():
    start_alignment(lambda: (set_status('AUTO BONDING','#55AAFF'),approach()))


def manual_alignment():
    global auto_running,recipe
    if not idle(): return
    if reference_mask is None or abs(read('Z'))>0.001 or chip_state.get()!='HELD':
        log.set('Load and hold chip, set reference and keep Z at HOME.'); return
    try:
        recipe=read_recipe(); auto_running=True
        def done():
            global auto_running,recipe
            auto_running=False; recipe=None
            stage('ALIGNMENT COMPLETE',100,'Vision alignment complete. Ready for bonding.')
            set_status('READY')
        start_alignment(done)
    except Exception as e: fault(e)

def approach():
    stage('Z APPROACH',55,'Head descending to calibrated demo position.')
    smooth_move('Z',25,force_ramp)

def check_force(v):
    force.set(round(v,2))
    if v>recipe['limit']:
        fault('Virtual force limit exceeded.'); return False
    return True

def force_ramp():
    stage('FORCE RAMP',70,'Virtual force command increasing; no sensor measurement.')
    t0=time.monotonic()
    def tick():
        r=min(1,(time.monotonic()-t0)/1.5)
        if not check_force(recipe['force']*r): return
        if r<1: schedule(100,tick)
        else: bonding()
    tick()

def bonding():
    stage('BONDING DWELL',80,'Holding virtual force and temperature.')
    t0=time.monotonic()
    def tick():
        elapsed=time.monotonic()-t0
        if not check_force(recipe['force']): return
        log.set(f'Bonding dwell: {min(elapsed,recipe["dwell"]):.1f} / {recipe["dwell"]:.1f} s')
        if elapsed<recipe['dwell']: schedule(100,tick)
        else: release_chip()
    tick()

def release_chip():
    kpi_dwell_end()
    # Kinematic attachment only. Contact geometry must be calibrated by user.
    sim.setObjectParent(chip,substrate,True)
    vacuum.set('OFF')
    chip_state.set('BONDED')
    force.set(0)
    stage('RETRACT',90,'Chip transferred to substrate; retracting head.')
    smooth_move('Z',0,finish_bonding)

def finish_bonding():
    global auto_running
    auto_running=False
    stage('COMPLETE',100,'Bonding demo completed. UNLOAD PRODUCT before next cycle.')
    set_status('READY')

def idle():
    return not (stopped or busy or auto_running)

def load_chip():
    if not idle(): return
    try:
        if chip_state.get() != 'UNLOADED' or abs(read('Z')) > 0.001:
            log.set('Unload product and HOME Z before loading.'); return
        # World-fixed pose represents a die held by the operator, not a feeder.
        sim.setObjectParent(chip,-1,True)
        sim.setObjectPose(chip,chip_world_pose,-1)
        sim.setObjectInt32Param(chip,sim.objintparam_visibility_layer,chip_layer)
        chip_state.set('PLACED')
        phase.set('MANUAL LOADING')
        log.set('Manual die placement simulated. Press VACUUM ON.')
    except Exception as e: fault(e)

def vacuum_on():
    if not idle(): return
    try:
        if chip_state.get() != 'PLACED' or abs(read('Z')) > 0.001:
            log.set('LOAD CHIP at Z HOME first.'); return
        sim.setObjectParent(chip,chip_parent,True)
        sim.setObjectPose(chip,chip_initial_pose,chip_parent)
        vacuum.set('ON'); chip_state.set('HELD')
        phase.set('STANDBY'); log.set('Virtual vacuum ON. Ready for AUTO BONDING.')
    except Exception as e: fault(e)

def vacuum_off():
    if not idle(): return
    try:
        if chip_state.get() != 'HELD' or abs(read('Z')) > 0.001:
            log.set('Manual vacuum release allowed only at Z HOME with a held die.'); return
        sim.setObjectParent(chip,-1,True)
        vacuum.set('OFF'); chip_state.set('PLACED')
        log.set('Virtual vacuum OFF; operator holds die at loading pose.')
    except Exception as e: fault(e)

def unload_product():
    if not idle(): return
    try:
        if chip_state.get() != 'BONDED' or abs(read('Z')) > 0.001:
            log.set('Complete bonding and retract Z before unloading.'); return
        # Reuse the same die geometry; substrate remains a fixture demo.
        sim.setObjectInt32Param(chip,sim.objintparam_visibility_layer,0)
        sim.setObjectParent(chip,chip_parent,True)
        sim.setObjectPose(chip,chip_initial_pose,chip_parent)
        chip_state.set('UNLOADED'); vacuum.set('OFF')
        force.set(0); progress.set(0); phase.set('STANDBY')
        log.set('Product removal simulated. LOAD CHIP for next cycle.')
    except Exception as e: fault(e)

# Compact GUI

def label(parent,text=None,variable=None,size=11,color='white',bg=BG,bold=False):
    return tk.Label(parent,text=text,textvariable=variable,font=('Arial',size,'bold' if bold else 'normal'),fg=color,bg=bg)

def button(parent,text,cmd,color=None):
    opts={'bg':color,'fg':'white'} if color else {}
    return tk.Button(parent,text=text,command=cmd,font=('Arial',10,'bold'),**opts)

left=tk.Frame(root,bg=BG); left.pack(side='left',fill='both',expand=True,padx=8)
right=tk.Frame(root,bg=PANEL,padx=12,pady=12); right.pack(side='right',fill='y',padx=8,pady=12)
label(left,'Flip-Chip Bonder Control System',size=20,bold=True).pack(pady=(9,2))
label(left,'CoppeliaSim Connected',color=GREEN).pack()
status_label=label(left,variable=status,color=GREEN,size=14,bold=True); status_label.pack(pady=3)
bar=tk.Frame(left,bg=BG); bar.pack()
label(bar,'Step (mm / deg)').pack(side='left')
for v in (0.005,0.1,1,5):
    tk.Radiobutton(bar,text=str(v),variable=step,value=v,bg=BG,fg='white',selectcolor=PANEL).pack(side='left')
bar2=tk.Frame(left,bg=BG); bar2.pack()
label(bar2,'Speed (mm/s or deg/s)').pack(side='left')
tk.Scale(bar2,from_=0.1,to=2,resolution=0.1,orient='horizontal',variable=speed,length=200,bg=BG,fg='white',highlightthickness=0).pack(side='left')
frame=tk.Frame(left,bg=BG); frame.pack()
for i,a in enumerate(axes):
    p=tk.Frame(frame,bg=PANEL,padx=20,pady=5); p.grid(row=i//2,column=i%2,padx=5,pady=4)
    label(p,a+' Axis',bg=PANEL).pack()
    labels[a]=label(p,'',size=19,bold=True,bg=PANEL); labels[a].pack()
    positions[a]=read(a); show(a)
    button(p,'- ',lambda a=a:manual(a,-1)).pack(side='left',ipadx=20,padx=4)
    button(p,'+ ',lambda a=a:manual(a,1)).pack(side='left',ipadx=20,padx=4)
params=tk.Frame(left,bg=PANEL,padx=12,pady=7); params.pack(pady=6)
label(params,'PROCESS PARAMETERS',bg=PANEL,bold=True).grid(row=0,column=0,columnspan=4,pady=2)
for i,(name,var) in enumerate([('Temperature (°C)',temp_target),('Target force (N)',force_target),('Force limit (N)',force_limit),('Bonding time (s)',dwell)]):
    r,c=1+i//2,2*(i%2)
    label(params,name,bg=PANEL).grid(row=r,column=c,sticky='e',padx=6,pady=3)
    tk.Entry(params,textvariable=var,width=8).grid(row=r,column=c+1)
label(params,'Simulated temp (°C)',bg=PANEL).grid(row=3,column=0,columnspan=2,pady=(5,0))
label(params,'Simulated force (N)',bg=PANEL).grid(row=3,column=2,columnspan=2,pady=(5,0))
label(params,variable=temp,size=18,color='#FFAA55',bg=PANEL,bold=True).grid(row=4,column=0,columnspan=2)
label(params,variable=force,size=18,color='#65BAFF',bg=PANEL,bold=True).grid(row=4,column=2,columnspan=2)
label(left,variable=phase,bold=True,color=GREEN).pack()
ttk.Progressbar(left,variable=progress,maximum=100,length=420).pack(pady=4)
controls=tk.Frame(left,bg=BG); controls.pack(pady=4)
for text,cmd,col in [('HOME',home,None),('EMERGENCY STOP',emergency_stop,'#C0392B'),('RESET',reset,None)]:
    button(controls,text,cmd,col).pack(side='left',padx=4,ipadx=8)
button(left,'AUTO BONDING',auto_bonding,'#2471A3').pack(pady=4,ipadx=110)
loading=tk.Frame(left,bg=BG); loading.pack(pady=4)
for name,cmd in [('LOAD CHIP',load_chip),('VACUUM ON',vacuum_on),('VACUUM OFF',vacuum_off),('UNLOAD PRODUCT',unload_product)]:
    button(loading,name,cmd,'#A77B12').pack(side='left',padx=3)
statebar=tk.Frame(left,bg=BG); statebar.pack()
label(statebar,'Chip: ').pack(side='left')
label(statebar,variable=chip_state,color=GREEN).pack(side='left')
label(statebar,'    Virtual vacuum: ').pack(side='left')
label(statebar,variable=vacuum,color=GREEN).pack(side='left')
label(left,'SYSTEM LOG',bold=True).pack()
tk.Label(left,textvariable=log,fg=GREEN,bg='#101827',wraplength=520,width=66,height=2).pack(pady=3)
label(right,'LIVE BONDING VISION',size=16,bold=True,bg=PANEL).pack(pady=8)
vision_image=tk.Label(right,bg='#101827',width=400,height=300)
# Image dimensions are in pixels once a PhotoImage is attached.
blank=tk.PhotoImage(width=400,height=300)
vision_image.configure(image=blank); vision_image.image=blank
vision_image.pack(pady=5)
label(right,'IMAGE OVERLAP (IoU)',bg=PANEL,bold=True).pack(pady=(10,0))
label(right,variable=overlap_text,size=25,color=GREEN,bg=PANEL,bold=True).pack()
tk.Label(right,textvariable=vision_text,bg=PANEL,fg='white',wraplength=390,height=3).pack()
preview_button=button(right,'LIVE VISION: ON',toggle_preview,'#2471A3'); preview_button.pack(fill='x',pady=4)
button(right,'SET REFERENCE',set_reference,'#A77B12').pack(fill='x',pady=4)
button(right,'AUTO ALIGNMENT',manual_alignment,'#2471A3').pack(fill='x',pady=4)
tk.Label(right,text='Red: reference / Yellow: detected substrate\nVision alignment only at Z HOME.\nSimulation only: no physical accuracy certification.',bg=PANEL,fg='#B8C4D4',wraplength=390,justify='left').pack(pady=12)
preview_job=root.after(100,preview_tick)
def close():
    emergency_stop()
    if preview_job is not None:
        root.after_cancel(preview_job)
    # Restore the calibrated scene only when the head is at HOME.
    try:
        if abs(read('Z')) <= 0.001:
            sim.setObjectParent(chip,chip_parent,True)
            sim.setObjectPose(chip,chip_initial_pose,chip_parent)
        sim.setObjectInt32Param(chip,sim.objintparam_visibility_layer,chip_layer)
    finally:
        root.destroy()
root.protocol('WM_DELETE_WINDOW',close)
temp.trace_add("write", kpi_sample)
force.trace_add("write", kpi_sample)
root.mainloop()
