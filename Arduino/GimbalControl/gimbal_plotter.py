"""
gimbal_plotter.py -- live plot + step-metric readout for GimbalControl.ino

Setup:   pip install pyserial matplotlib
Run:     python gimbal_plotter.py COM5          (Windows)
         python gimbal_plotter.py /dev/ttyACM0  (Linux/Mac)

Type firmware commands in the box at the bottom (en, sq th 10 2, kp 40, ...).
The script sends "log on" automatically. Close the Arduino Serial Monitor first
(only one program can hold the port).
"""
import re, sys, threading, collections
import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import TextBox

PORT   = sys.argv[1] if len(sys.argv) > 1 else "COM5"
BAUD   = 115200
WINDOW = 5.0          # seconds of history shown
MAXPTS = 20000

ser = serial.Serial(PORT, BAUD, timeout=0.1)
lock = threading.Lock()
cols = ["t", "refA", "yA", "uA", "refB", "yB", "uB"]
buf = {c: collections.deque(maxlen=MAXPTS) for c in cols}
metrics = {"A": "-", "B": "-"}
kv = re.compile(r"(\w+)=(\S+)")

def reader():
    while True:
        try:
            line = ser.readline().decode(errors="ignore").strip()
        except Exception:
            continue
        if not line:
            continue
        if line.startswith("MET "):
            parts = line.split()
            axis = parts[1]
            d = dict(kv.findall(line))
            txt = (f"{axis}: step {d.get('step')}  rise {d.get('rise')}  settle {d.get('settle')}  "
                   f"OS {d.get('os')}  peak {d.get('peak')}  sse {d.get('sse')}  sat {d.get('sat')}")
            with lock:
                metrics[axis] = txt
            print(line)
            continue
        f = line.split(",")
        if len(f) == 7:
            try:
                v = [float(x) for x in f]
            except ValueError:
                continue
            with lock:
                for c, x in zip(cols, v):
                    buf[c].append(x / 1000.0 if c == "t" else x)
        else:
            print(line)   # status / help / errors

threading.Thread(target=reader, daemon=True).start()
ser.write(b"log on\n")

fig, (axA, axB, axU) = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
fig.subplots_adjust(bottom=0.2, hspace=0.25)
lrefA, = axA.plot([], [], "--", label="ref A");  lyA, = axA.plot([], [], label="y A")
lrefB, = axB.plot([], [], "--", label="ref B");  lyB, = axB.plot([], [], label="y B")
luA,   = axU.plot([], [], label="u A");          luB,  = axU.plot([], [], label="u B")
for a, t in ((axA, "Gimbal A [deg]"), (axB, "Gimbal B [deg]"), (axU, "Uq [V]")):
    a.set_ylabel(t);  a.grid(True);  a.legend(loc="upper left")
axU.set_xlabel("time [s]")
mtxt = fig.text(0.02, 0.10, "", family="monospace", fontsize=9, va="top")

def send(text):
    ser.write((text.strip() + "\n").encode())
tb = TextBox(fig.add_axes([0.12, 0.02, 0.8, 0.04]), "cmd: ")
tb.on_submit(lambda s: (send(s), tb.set_val("")))

def update(_):
    with lock:
        d = {c: list(buf[c]) for c in cols}
        mt = dict(metrics)
    if not d["t"]:
        return
    t = d["t"]
    for ln, k in ((lrefA, "refA"), (lyA, "yA"), (lrefB, "refB"), (lyB, "yB"), (luA, "uA"), (luB, "uB")):
        ln.set_data(t, d[k][:len(t)])
    axU.set_xlim(max(t[-1] - WINDOW, t[0]), t[-1] + 0.05)
    for a in (axA, axB, axU):
        a.relim();  a.autoscale_view(scalex=False)
    mtxt.set_text(mt["A"] + "\n" + mt["B"])

ani = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
try:
    plt.show()
finally:
    ser.write(b"log off\n");  ser.close()
