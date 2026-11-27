#!/usr/bin/env python3
"""Live MPU6050 sensor plot and scenario-labelled CSV recorder for the GPS anti-theft tracker."""
import argparse, csv, math, queue, threading, time, sys
from collections import deque
from datetime import datetime
from pathlib import Path
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, RadioButtons, TextBox
import serial

COLS = ["ms","ax_g","ay_g","az_g","gx_dps","gy_dps","gz_dps","accel_dev_g","gyro_dev_dps","accel_threshold_g","gyro_threshold_dps","suspicious","state"]
SCENARIOS = ["Idle - quiet","Idle - nearby vibration","Normal handling","Door opening","Door closing","Light bump","Normal combined use","Simulated theft - gentle","Simulated theft - strong","Simulated theft - relocation","Other / custom"]
STATES = {0:"UNKNOWN",1:"CALIBRATING",2:"ARMED",3:"ALARM_LATCHED",4:"FAULT",5:"RECALIBRATING"}

def parse_line(raw):
    s = raw.decode("utf-8", errors="ignore").strip()
    if not s or s.startswith("ms,"): return None
    try:
        r = next(csv.reader([s]))
        if len(r) != 13: return None
        v = [float(x.strip()) for x in r[:11]]
        a, st = int(r[11]), int(r[12])
        if not all(math.isfinite(x) for x in v) or a not in (0,1): return None
        return v + [a,st]
    except (ValueError, csv.Error, StopIteration): return None

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--window", type=float, default=20)
    p.add_argument("--outdir", default="recordings")
    args = p.parse_args()
    outdir = Path(args.outdir).expanduser()
    outdir.mkdir(parents=True, exist_ok=True)
    q, stop = queue.Queue(10000), threading.Event()
    reader_state = {"error":None}

    def serial_worker():
        try:
            with serial.Serial(args.port, args.baud, timeout=.2) as ser:
                time.sleep(.3)
                ser.reset_input_buffer()
                while not stop.is_set():
                    raw = ser.readline()
                    if not raw: continue
                    row = parse_line(raw)
                    if row is not None:
                        try: q.put_nowait((time.time(), row))
                        except queue.Full:
                            try: q.get_nowait(); q.put_nowait((time.time(), row))
                            except queue.Empty: pass
        except Exception as e: reader_state["error"] = str(e)
    th = threading.Thread(target=serial_worker, daemon=True)
    th.start()

    buffers = {c:deque(maxlen=6000) for c in COLS}
    ts = deque(maxlen=6000)
    first_ms, total, last_rx = None, 0, time.monotonic()
    rec = {"file":None,"writer":None,"path":None,"scenario":None,"count":0}
    fig = plt.figure(figsize=(14,10))
    fig.canvas.manager.set_window_title("Sensor Lab")
    fig.suptitle(f"Sensor Lab — {args.port} @ {args.baud} baud")
    ax1=fig.add_axes([.08,.69,.65,.20]); ax2=fig.add_axes([.08,.42,.65,.20]); ax3=fig.add_axes([.08,.14,.65,.20])
    def make_lines(ax,title,ylabel,labels):
        ax.set_title(title,loc="left",fontsize=10); ax.set_ylabel(ylabel); ax.grid(True,alpha=.3)
        lines=[ax.plot([],[],label=x,lw=1.1)[0] for x in labels]
        ax.legend(loc="upper left",ncol=4,fontsize=8); return lines
    l1=make_lines(ax1,"Accelerometer","g",["Ax","Ay","Az"])
    l2=make_lines(ax2,"Gyroscope","°/s",["Gx","Gy","Gz"])
    l3=make_lines(ax3,"Deviation and thresholds","value (units differ)",["Accel dev (g)","Accel threshold (g)","Gyro dev (°/s)","Gyro threshold (°/s)"])
    ax3.set_xlabel("Seconds since first sample")
    rax=fig.add_axes([.77,.48,.21,.40]); radio=RadioButtons(rax,SCENARIOS,active=0); rax.set_title("Choose scenario",fontsize=10)
    tax=fig.add_axes([.77,.42,.21,.04]); custom=TextBox(tax,"Custom label ",initial="")
    bax1=fig.add_axes([.77,.34,.095,.055]); bax2=fig.add_axes([.88,.34,.10,.055])
    bstart=Button(bax1,"Start REC",color="#d9f2d9"); bstop=Button(bax2,"Stop REC",color="#f5d6d6")
    status=fig.text(.08,.075,"Waiting for valid CSV samples...",fontsize=9)
    rect=fig.text(.77,.25,"Recording: OFF",fontsize=10,weight="bold")
    filetxt=fig.text(.77,.19,"CSV: not created",fontsize=8,wrap=True)
    fig.text(.77,.08,"Select a scenario → Start REC.\nPerform one activity → Stop REC.\nA separate CSV is saved each time.",fontsize=8)
    fig.text(.08,.035,f"Output folder: {outdir.resolve()}",fontsize=8)
    def scenario():
        s=radio.value_selected
        return custom.text.strip() if s=="Other / custom" and custom.text.strip() else s
    def start(_):
        if rec["file"] is not None:
            status.set_text("Already recording; stop the current recording first."); return
        label=scenario()
        safe="".join(c.lower() if c.isalnum() else "_" for c in label).strip("_")
        safe="_".join(x for x in safe.split("_") if x) or "scenario"
        path=outdir/(datetime.now().strftime("%Y%m%d_%H%M%S")+"_"+safe+".csv")
        try:
            f=open(path,"w",newline="",encoding="utf-8"); w=csv.writer(f)
            w.writerow(["host_timestamp_iso","scenario"]+COLS); f.flush()
            rec.update(file=f,writer=w,path=path,scenario=label,count=0)
            rect.set_text("Recording: ON\\n"+label); filetxt.set_text("CSV: "+path.name)
            status.set_text("Recording started: "+label)
        except OSError as e: status.set_text("Cannot create CSV: "+str(e))
    def stoprec(_):
        if rec["file"] is None: status.set_text("No active recording."); return
        path,n=rec["path"],rec["count"]
        rec["file"].flush(); rec["file"].close()
        rec.update(file=None,writer=None,path=None,scenario=None,count=0)
        rect.set_text("Recording: OFF"); filetxt.set_text(f"Saved: {path.name}\\nRows: {n}")
        status.set_text(f"Saved {n} samples to {path}")
    bstart.on_clicked(start); bstop.on_clicked(stoprec)

    def update(_):
        nonlocal first_ms,total,last_rx
        while True:
            try: host,row=q.get_nowait()
            except queue.Empty: break
            v=row[:11]; suspicious,state=row[11],row[12]
            if first_ms is None: first_ms=v[0]
            t=(v[0]-first_ms)/1000
            if t<0:
                first_ms=v[0]; t=0
                for d in buffers.values(): d.clear()
                ts.clear()
            for k,x in zip(COLS,row): buffers[k].append(x)
            ts.append(t); total+=1; last_rx=time.monotonic()
            if rec["file"] is not None:
                iso=datetime.fromtimestamp(host).astimezone().isoformat(timespec="milliseconds")
                rec["writer"].writerow([iso,rec["scenario"]]+row); rec["count"]+=1
                if rec["count"]%50==0: rec["file"].flush()
            status.set_text(f"Valid samples: {total} | State: {STATES.get(state,'STATE_'+str(state))} ({state}) | suspicious={suspicious} | Accel {v[7]:.4f}/{v[9]:.4f} g | Gyro {v[8]:.3f}/{v[10]:.3f} °/s")
        if ts:
            x=list(ts); i=0
            while i<len(x) and x[i]<x[-1]-args.window: i+=1
            for lines,keys in [(l1,["ax_g","ay_g","az_g"]),(l2,["gx_dps","gy_dps","gz_dps"]),(l3,["accel_dev_g","accel_threshold_g","gyro_dev_dps","gyro_threshold_dps"])]:
                for line,key in zip(lines,keys): line.set_data(x[i:],list(buffers[key])[i:])
            for ax in (ax1,ax2,ax3): ax.relim(); ax.autoscale_view(scalex=False,scaley=True)
            # These axes are independent, so update the time window on every plot.
            xmin = max(0, x[-1] - args.window)
            xmax = max(args.window, x[-1])
            for ax in (ax1, ax2, ax3):
                ax.set_xlim(xmin, xmax)
        if rec["file"] is not None: rect.set_text(f"Recording: ON\\n{rec['scenario']}\\nRows: {rec['count']}")
        if reader_state["error"]: status.set_text("Serial error: "+reader_state["error"])
        elif time.monotonic()-last_rx>2: status.set_text(status.get_text()+" | No valid CSV samples for >2 s")
        return l1+l2+l3+[status,rect,filetxt]
    ani=FuncAnimation(fig,update,interval=100,blit=False,cache_frame_data=False)
    def close(_):
        stop.set()
        if rec["file"] is not None:
            try: rec["file"].flush(); rec["file"].close()
            except Exception: pass
    fig.canvas.mpl_connect("close_event",close)
    try: plt.show()
    finally:
        stop.set()
        if th.is_alive(): th.join(timeout=1)
        if rec["file"] is not None: rec["file"].close()

if __name__=="__main__": main()
