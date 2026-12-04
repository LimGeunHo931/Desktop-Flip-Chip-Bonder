
import tkinter as tk
from tkinter import messagebox
import math
import time

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# CoppeliaSim connection
client = RemoteAPIClient()
sim = client.require("sim")

joints = {
    "X": sim.getObject("/X_joint"),
    "Y": sim.getObject("/Y_joint"),
    "Z": sim.getObject("/Z_joint"),
    "Theta": sim.getObject("/Theta_joint"),
}
chip = sim.getObject("/Chip")
chip_parent = sim.getObjectParent(chip)
chip_initial_pose = sim.getObjectPose(
    chip, chip_parent
)

# GUI settings
root = tk.Tk()
root.title("Flip-Chip Bonder Controller")
root.geometry("850x850")
root.configure(bg="#182233")

BG = "#182233"
PANEL = "#29384D"

axes = ["X", "Y", "Z", "Theta"]

limits = {
    "X": (-12.5, 12.5),
    "Y": (-12.5, 12.5),
    "Z": (0, 25),
    "Theta": (-5, 5)
}

positions = {}
labels = {}

stopped = False
busy = False
auto_running = False
job = None

step = tk.DoubleVar(value=1.0)
speed = tk.DoubleVar(value=2.0)
temperature = tk.StringVar(value="300")
current_temp = tk.DoubleVar(value=25.0)
status = tk.StringVar(value="READY")
log = tk.StringVar(value="CoppeliaSim connected.")

# Unit conversion
def to_sim(axis, value):
    if axis == "Theta":
        return math.radians(value)
    if axis == "Z":
        return -value / 1000
    return value / 1000


def from_sim(axis, value):
    if axis == "Theta":
        return math.degrees(value)
    if axis == "Z":
        return -value * 1000
    return value * 1000


# Read initial positions
for axis in axes:
    positions[axis] = from_sim(
        axis, sim.getJointPosition(joints[axis])
    )


def update_label(axis):
    unit = "°" if axis == "Theta" else "mm"

    labels[axis].config(
        text=f"{positions[axis]:.3f} {unit}"
    )


# Send movement command
def set_axis(axis, value):
    sim.setJointPosition(
        joints[axis], to_sim(axis, value)
    )

    positions[axis] = from_sim(
        axis, sim.getJointPosition(joints[axis])
    )

    update_label(axis)


def set_status(text, color):
    status.set(text)
    status_label.config(fg=color)


def schedule(delay, function):
    global job
    job = root.after(delay, function)


# Emergency stop
def emergency_stop():
    global stopped, busy, auto_running, job

    stopped = True
    busy = False
    auto_running = False

    if job is not None:
        root.after_cancel(job)
        job = None

    set_status("EMERGENCY STOP", "#FF5555")
    log.set("All movement commands blocked.")


def fault(error):
    emergency_stop()
    log.set("ERROR: " + str(error))


def reset():
    global stopped

    if busy or auto_running:
        return

    try:
        for axis in axes:
            positions[axis] = from_sim(
                axis, sim.getJointPosition(joints[axis])
            )
            update_label(axis)

        stopped = False
        set_status("READY", "#55DD88")
        log.set("System reset completed.")

    except Exception as error:
        fault(error)


# Smooth movement
def smooth_move(axis, target, callback=None):
    global busy

    if stopped:
        return

    minimum, maximum = limits[axis]

    if not minimum <= target <= maximum:
        log.set(f"ERROR: {axis} limit exceeded.")
        messagebox.showwarning(
            "Limit Error",
            f"Allowed range: {minimum} to {maximum}"
        )
        return

    try:
        start = from_sim(
            axis, sim.getJointPosition(joints[axis])
        )
        velocity = float(speed.get())

        if not 0.1 <= velocity <= 2.0:
            raise ValueError("Speed must be 0.1 to 2.0")

    except Exception as error:
        fault(error)
        return

    busy = True

    duration = abs(target - start) / velocity
    start_time = time.monotonic()

    if not auto_running:
        set_status("MOVING", "#55AAFF")

    log.set(f"{axis} axis moving to {target:.3f}")

    def tick():
        global busy, job

        job = None

        if stopped:
            return

        try:
            elapsed = time.monotonic() - start_time

            if duration == 0:
                ratio = 1
            else:
                ratio = min(elapsed / duration, 1)

            value = start + (target - start) * ratio

            set_axis(axis, value)

            if ratio < 1:
                schedule(50, tick)

            else:
                busy = False

                if not auto_running:
                    set_status("READY", "#55DD88")

                log.set(f"{axis} axis movement completed.")

                if callback:
                    callback()

        except Exception as error:
            fault(error)

    tick()


# Manual movement
def move(axis, direction):
    if stopped or busy or auto_running:
        return

    target = round(
        positions[axis] + direction * step.get(), 4
    )

    smooth_move(axis, target)


# Sequential movements
def sequence(commands, callback=None):
    if stopped:
        return

    if not commands:
        if callback:
            callback()
        return

    axis, target = commands[0]

    smooth_move(
        axis,
        target,
        lambda: sequence(commands[1:], callback)
    )


# Home sequence
def home():
    global auto_running

    if stopped or busy or auto_running:
        return

    auto_running = True

    def done():
        global auto_running
        auto_running = False
        set_status("READY", "#55DD88")
        log.set("All axes returned to home.")

    sequence([
        ("Z", 0),
        ("X", 0),
        ("Y", 0),
        ("Theta", 0)
    ], done)


# Temperature setting
def set_temperature():
    if stopped or auto_running:
        return

    try:
        target = float(temperature.get())

        if not 25 <= target <= 300:
            raise ValueError

        log.set(f"Target temperature: {target} °C")

    except ValueError:
        messagebox.showwarning(
            "Temperature Error",
            "Enter 25 to 300 °C."
        )


# Automatic bonding
def auto_bonding():
    global auto_running

    if stopped or busy or auto_running:
        return

    try:
        target = float(temperature.get())

        if not 25 <= target <= 300:
            raise ValueError

    except ValueError:
        messagebox.showwarning(
            "Temperature Error",
            "Enter 25 to 300 °C."
        )
        return

    auto_running = True
    set_status("AUTO BONDING", "#55AAFF")
    log.set("Initializing bonding process...")

    sequence([
        ("Z", 0),
        ("X", 0),
        ("Y", 0),
        ("Theta", 0)
    ], lambda: heating(target))


def heating(target):
    if stopped or not auto_running:
        return

    now = current_temp.get()
    log.set("Simulated heating...")

    if now < target:
        current_temp.set(min(now + 5, target))
        schedule(100, lambda: heating(target))

    elif now > target:
        current_temp.set(max(now - 5, target))
        schedule(100, lambda: heating(target))

    else:
        alignment()


def alignment():
    if stopped or not auto_running:
        return

    log.set("Alignment demonstration...")

    sequence([
        ("X", 5),
        ("Y", -3),
        ("Theta", 2),
        ("X", 0),
        ("Y", 0),
        ("Theta", 0)
    ], approach)


def approach():
    if stopped or not auto_running:
        return

    log.set("Bonding head descending...")
    smooth_move("Z", 25, bonding)


def bonding():
    if stopped or not auto_running:
        return

    log.set("Bonding dwell: 3 seconds")
    schedule(3000, release_chip)


def release_chip():
    if stopped or not auto_running:
        return

    try:
        chip = sim.getObject("/Chip")
        substrate = sim.getObject("/Substrate")

        sim.setObjectParent(chip, substrate, True)

        log.set("Chip bonded to substrate.")
        schedule(500, retract)

    except Exception as error:
        fault(error)

def reload_chip():
    if stopped or busy or auto_running:
        return

    if abs(sim.getJointPosition(joints["Z"])) > 0.000001:
        log.set("Return Z axis to HOME first.")
        return

    try:
        sim.setObjectParent(chip, chip_parent, True)

        sim.setObjectPose(
            chip,
            chip_initial_pose,
            chip_parent
        )

        current_temp.set(25.0)
        log.set("Chip reloaded. Ready for bonding.")

    except Exception as error:
        fault(error)
def retract():
    if stopped or not auto_running:
        return

    smooth_move("Z", 0, finish_bonding)


def finish_bonding():
    global auto_running

    auto_running = False
    set_status("READY", "#55DD88")
    log.set("Automatic bonding sequence completed.")


# GUI title
tk.Label(
    root,
    text="Flip-Chip Bonder Control System",
    font=("Arial", 23, "bold"),
    bg=BG, fg="white"
).pack(pady=12)

tk.Label(
    root,
    text="● CoppeliaSim Connected",
    bg=BG, fg="#55DD88"
).pack()

status_label = tk.Label(
    root,
    textvariable=status,
    font=("Arial", 14, "bold"),
    bg=BG, fg="#55DD88"
)
status_label.pack(pady=5)

# Step size
step_frame = tk.Frame(root, bg=BG)
step_frame.pack(pady=5)

tk.Label(
    step_frame,
    text="Step Size (mm / degree):",
    bg=BG, fg="white"
).pack(side="left")

for value in [0.005, 0.1, 1.0, 5.0]:
    tk.Radiobutton(
        step_frame,
        text=str(value),
        variable=step,
        value=value,
        bg=BG, fg="white",
        selectcolor=PANEL
    ).pack(side="left", padx=8)

# Movement speed
speed_frame = tk.Frame(root, bg=BG)
speed_frame.pack(pady=5)

tk.Label(
    speed_frame,
    text="Speed (mm/s or deg/s):",
    bg=BG, fg="white"
).pack(side="left")

tk.Scale(
    speed_frame,
    from_=0.1,
    to=2.0,
    resolution=0.1,
    orient="horizontal",
    variable=speed,
    length=250,
    bg=BG, fg="white",
    highlightthickness=0
).pack(side="left")

# Axis control panels
frame = tk.Frame(root, bg=BG)
frame.pack()

for i, axis in enumerate(axes):

    panel = tk.Frame(
        frame, bg=PANEL,
        padx=25, pady=10
    )

    panel.grid(
        row=i//2,
        column=i%2,
        padx=8, pady=6
    )

    tk.Label(
        panel,
        text=axis + " Axis",
        font=("Arial", 14),
        bg=PANEL, fg="white"
    ).pack()

    labels[axis] = tk.Label(
        panel,
        font=("Arial", 21, "bold"),
        bg=PANEL, fg="white"
    )
    labels[axis].pack(pady=4)

    update_label(axis)

    tk.Button(
        panel, text="-", width=10,
        command=lambda a=axis: move(a, -1)
    ).pack(side="left", padx=3)

    tk.Button(
        panel, text="+", width=10,
        command=lambda a=axis: move(a, 1)
    ).pack(side="right", padx=3)

# Heater settings
temp_frame = tk.Frame(root, bg=PANEL)
temp_frame.pack(pady=10, ipadx=10, ipady=8)

tk.Label(
    temp_frame,
    text="Target Temperature (°C)",
    bg=PANEL, fg="white"
).pack(side="left", padx=8)

tk.Entry(
    temp_frame,
    textvariable=temperature,
    width=8
).pack(side="left")

tk.Button(
    temp_frame,
    text="SET",
    command=set_temperature
).pack(side="left", padx=8)

tk.Label(
    root,
    text="Simulated Temperature (°C)",
    bg=BG, fg="white"
).pack()

tk.Label(
    root,
    textvariable=current_temp,
    font=("Arial", 18, "bold"),
    bg=BG, fg="#FFAA55"
).pack()

# Control buttons
controls = tk.Frame(root, bg=BG)
controls.pack(pady=10)

tk.Button(
    controls, text="HOME",
    width=13, command=home
).pack(side="left", padx=5)

tk.Button(
    controls,
    text="EMERGENCY STOP",
    bg="#C0392B", fg="white",
    width=22,
    command=emergency_stop
).pack(side="left", padx=5)

tk.Button(
    controls, text="RESET",
    width=13, command=reset
).pack(side="left", padx=5)

tk.Button(
    root,
    text="AUTO BONDING",
    bg="#2471A3", fg="white",
    font=("Arial", 14, "bold"),
    width=30,
    command=auto_bonding
).pack(pady=8)

# System log
tk.Label(
    root, text="SYSTEM LOG",
    bg=BG, fg="white",
    font=("Arial", 12, "bold")
).pack(pady=5)

tk.Label(
    root,
    textvariable=log,
    bg="#101827", fg="#55DD88",
    font=("Consolas", 11),
    wraplength=750,
    width=80, height=3
).pack()
tk.Button(
    root,
    text="RELOAD CHIP",
    bg="#D5A021",
    fg="white",
    font=("Arial", 12, "bold"),
    width=30,
    command=reload_chip
).pack(pady=8)

root.mainloop()
