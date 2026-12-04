"""Wall-clock Z velocity retest in stopped kinematic scene, not hardware metrology."""
import csv
import time
from pathlib import Path
from datetime import datetime
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

sim = RemoteAPIClient().require('sim')
joints = {a: sim.getObject('/'+a+'_joint') for a in ('X','Y','Z','Theta')}
z = joints['Z']
if sim.getSimulationState() != sim.simulation_stopped:
    raise RuntimeError('Stop CoppeliaSim first.')
if any(abs(sim.getJointPosition(j)) > 1e-6 for j in joints.values()):
    raise RuntimeError('Return all axes to HOME first.')

def read():
    return -1000 * sim.getJointPosition(z)

def set_z(mm):
    if not 0 <= mm <= 25:
        raise ValueError('Z limit')
    sim.setJointPosition(z, -mm / 1000)

def timed_move(distance, speed, method):
    set_z(0)
    start = read()
    duration = distance / speed
    t0 = time.perf_counter()
    while True:
        elapsed = time.perf_counter() - t0
        ratio = min(1, elapsed / duration)
        set_z(distance * ratio)
        actual = read()
        if ratio >= 1:
            break
        if method == 'original':
            time.sleep(0.05)
        else:
            # Wait no longer than the remaining nominal motion time.
            time.sleep(max(0, min(0.05, duration - (time.perf_counter()-t0))))
    elapsed = time.perf_counter() - t0
    return abs(actual-start), elapsed

out = Path(__file__).resolve().parent / ('KPI_Z_Velocity_Retest_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')
print('Keep other controllers closed. Ctrl+C to abort.', flush=True)
with out.open('w', newline='', encoding='utf-8-sig') as f:
    w = csv.writer(f)
    w.writerow(['method','trial','command_distance_mm','measured_distance_mm','target_mm_s','actual_mm_s','elapsed_s','error_percent','result'])
    try:
        for method, distance, speed in [('original',1,2),('original',10,2),('deadline',10,2)]:
            for trial in range(1,4):
                actual_distance, elapsed = timed_move(distance,speed,method)
                actual = actual_distance / elapsed
                error = 100*(actual/speed-1)
                result = 'PASS' if abs(error)<=10 else 'FAIL'
                w.writerow([method,trial,distance,actual_distance,speed,actual,elapsed,error,result]); f.flush()
                print(f'{method:8} {distance:2} mm | #{trial} | {actual:.4f} mm/s | {error:+.2f}% | {result}',flush=True)
                set_z(0)
    finally:
        set_z(0)
        print('CSV:',out,flush=True)
