import tkinter as tk
from tkinter import messagebox, ttk
import math
import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')
axes = ('X', 'Y', 'Z', 'Theta')
joints = {a: sim.getObject('/' + a + '_joint') for a in axes}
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

root = tk.Tk()
root.title('Flip-Chip Bonder - Advanced Controller')
root.geometry('760x790')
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
log = tk.StringVar(value='CoppeliaSim connected. Chip loaded.')
progress = tk.DoubleVar(value=0)
positions, labels = {}, {}
busy = stopped = auto_running = False
job = None
recipe = None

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
        log.set('Reset complete. HOME or RELOAD CHIP if required.')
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

def stage(name,p,msg):
    phase.set(name); progress.set(p); log.set(msg)

def auto_bonding():
    global auto_running,recipe
    if stopped or busy or auto_running: return
    try:
        if sim.getObjectParent(chip)!=chip_parent:
            log.set('RELOAD CHIP before starting another cycle.'); return
        recipe=read_recipe()
    except ValueError as e:
        messagebox.showwarning('Recipe error',str(e)); return
    except Exception as e: fault(e); return
    auto_running=True
    force.set(0)
    set_status('AUTO BONDING','#55AAFF')
    stage('HOMING',5,'Returning axes to initial position.')
    try: sequence([('Z',0),('X',0),('Y',0),('Theta',0)],heating)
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

def alignment():
    stage('ALIGNMENT DEMO',40,'Preset XY/Theta correction; no image processing.')
    sequence([('X',5),('Y',-3),('Theta',2),('X',0),('Y',0),('Theta',0)],approach)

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
    # Kinematic attachment only. Contact geometry must be calibrated by user.
    sim.setObjectParent(chip,substrate,True)
    force.set(0)
    stage('RETRACT',90,'Chip transferred to substrate; retracting head.')
    smooth_move('Z',0,finish_bonding)

def finish_bonding():
    global auto_running
    auto_running=False
    stage('COMPLETE',100,'Bonding demo completed. RELOAD CHIP for next cycle.')
    set_status('READY')

def reload_chip():
    if stopped or busy or auto_running: return
    try:
        if abs(read('Z'))>0.001:
            log.set('HOME Z before reloading.'); return
        sim.setObjectParent(chip,chip_parent,True)
        sim.setObjectPose(chip,chip_initial_pose,chip_parent)
        force.set(0); temp.set(25); progress.set(0)
        phase.set('STANDBY'); log.set('Chip reloaded. Virtual temperature reset.')
    except Exception as e: fault(e)

# Compact GUI

def label(parent,text=None,variable=None,size=11,color='white',bg=BG,bold=False):
    return tk.Label(parent,text=text,textvariable=variable,font=('Arial',size,'bold' if bold else 'normal'),fg=color,bg=bg)

def button(parent,text,cmd,color=None):
    opts={'bg':color,'fg':'white'} if color else {}
    return tk.Button(parent,text=text,command=cmd,font=('Arial',10,'bold'),**opts)

label(root,'Flip-Chip Bonder Control System',size=20,bold=True).pack(pady=(9,2))
label(root,'CoppeliaSim Connected',color=GREEN).pack()
status_label=label(root,variable=status,color=GREEN,size=14,bold=True); status_label.pack(pady=3)
bar=tk.Frame(root,bg=BG); bar.pack()
label(bar,'Step (mm / deg)').pack(side='left')
for v in (0.005,0.1,1,5):
    tk.Radiobutton(bar,text=str(v),variable=step,value=v,bg=BG,fg='white',selectcolor=PANEL).pack(side='left')
bar2=tk.Frame(root,bg=BG); bar2.pack()
label(bar2,'Speed (mm/s or deg/s)').pack(side='left')
tk.Scale(bar2,from_=0.1,to=2,resolution=0.1,orient='horizontal',variable=speed,length=200,bg=BG,fg='white',highlightthickness=0).pack(side='left')
frame=tk.Frame(root,bg=BG); frame.pack()
for i,a in enumerate(axes):
    p=tk.Frame(frame,bg=PANEL,padx=20,pady=5); p.grid(row=i//2,column=i%2,padx=5,pady=4)
    label(p,a+' Axis',bg=PANEL).pack()
    labels[a]=label(p,'',size=19,bold=True,bg=PANEL); labels[a].pack()
    positions[a]=read(a); show(a)
    button(p,'- ',lambda a=a:manual(a,-1)).pack(side='left',ipadx=20,padx=4)
    button(p,'+ ',lambda a=a:manual(a,1)).pack(side='left',ipadx=20,padx=4)
params=tk.Frame(root,bg=PANEL,padx=12,pady=7); params.pack(pady=6)
label(params,'PROCESS PARAMETERS',bg=PANEL,bold=True).grid(row=0,column=0,columnspan=4,pady=2)
for i,(name,var) in enumerate([('Temperature (°C)',temp_target),('Target force (N)',force_target),('Force limit (N)',force_limit),('Bonding time (s)',dwell)]):
    r,c=1+i//2,2*(i%2)
    label(params,name,bg=PANEL).grid(row=r,column=c,sticky='e',padx=6,pady=3)
    tk.Entry(params,textvariable=var,width=8).grid(row=r,column=c+1)
label(params,'Simulated temp (°C)',bg=PANEL).grid(row=3,column=0,columnspan=2,pady=(5,0))
label(params,'Simulated force (N)',bg=PANEL).grid(row=3,column=2,columnspan=2,pady=(5,0))
label(params,variable=temp,size=18,color='#FFAA55',bg=PANEL,bold=True).grid(row=4,column=0,columnspan=2)
label(params,variable=force,size=18,color='#65BAFF',bg=PANEL,bold=True).grid(row=4,column=2,columnspan=2)
label(root,variable=phase,bold=True,color=GREEN).pack()
ttk.Progressbar(root,variable=progress,maximum=100,length=420).pack(pady=4)
controls=tk.Frame(root,bg=BG); controls.pack(pady=4)
for text,cmd,col in [('HOME',home,None),('EMERGENCY STOP',emergency_stop,'#C0392B'),('RESET',reset,None)]:
    button(controls,text,cmd,col).pack(side='left',padx=4,ipadx=8)
button(root,'AUTO BONDING',auto_bonding,'#2471A3').pack(pady=4,ipadx=110)
button(root,'RELOAD CHIP',reload_chip,'#A77B12').pack(pady=4,ipadx=110)
label(root,'SYSTEM LOG',bold=True).pack()
tk.Label(root,textvariable=log,fg=GREEN,bg='#101827',wraplength=650,width=78,height=2).pack(pady=3)
root.protocol('WM_DELETE_WINDOW',lambda:(emergency_stop(),root.destroy()))
root.mainloop()
