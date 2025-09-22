import serial
import threading
import time
import csv
import os
import matplotlib.pyplot as plt
import re
import numpy as np
# main... pretty good script, must test with different feedrates and heights (bigger dataset)
#no print statements tho lol
# =================== USER CONFIGURABLE VALUES ====================
PRINTER_PORT = '/dev/tty.usbserial-130'
PRINTER_BAUD = 115200
SENSOR_PORT  = '/dev/tty.usbmodemECDA3B60B0842'
SENSOR_BAUD  = 115200

# Printer positions
Y_START, Y_END = 150, 200
X_START, X_END = 50, 100

# Feedrate program
F_START    = 1000     # mm/min
F_STEP     = 1000        # mm/min increment
NUM_STEPS  = 8      # number of speeds

# Timing knobs (defaults for slow/medium)
SLEEP_TIME        = 15
PRE_CAPTURE_DELAY = 2.0
CAPTURE_TIME      = 1.5
FRAME_PERIOD      = 0.1
NUM_REPEATS       = 5
USE_COMPUTED_RETURN = True
RETURN_BUFFER     = 0.5

# Heights
HEIGHTS = [25.5]

# Output
CSV_FOLDER = r"/Users/lildefonso/Downloads"
# ================================================================

latest_sensor_value = None
sensor_lock = threading.Lock()
current_axis = 'y'
all_results = {}

def send_gcode(ser, command: str):
    ser.write(f"{command}\n".encode())
    print(f">> Sent: {command}")
    time.sleep(0.2)

def read_from_serial(port, baud):
    global latest_sensor_value
    pattern = re.compile(r'Delta X \(counts\): (-?\d+)\s*\|\s*Delta Y \(counts\): (-?\d+)')
    try:
        with serial.Serial(port, baud, timeout=1) as ser:
            print(f"Connected to sensor {port} @ {baud} baud.")
            while True:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue
                m = pattern.search(line)
                if m:
                    x_val = int(m.group(1))
                    y_val = int(m.group(2))
                    with sensor_lock:
                        latest_sensor_value = x_val if current_axis == 'x' else y_val
    except Exception as e:
        print(f"⚠️ Sensor thread ended: {e}")

def save_results(flow_axis: str, z_height: float, results):
    os.makedirs(CSV_FOLDER, exist_ok=True)
    fname = f"data_{flow_axis}_Z{z_height:.2f}.csv"
    save_path = os.path.join(CSV_FOLDER, fname)
    with open(save_path, 'w', newline='') as file:
        w = csv.writer(file)
        w.writerow(['F_mm_per_min', 'mm_per_sec',
                    f'{flow_axis}_avg_pix_per_sec',
                    f'{flow_axis}_std_pix_per_sec'])
        for f, avg, std in results:
            if avg is None: continue
            mm_per_sec = f / 60.0
            pix_per_sec = avg * 10.0
            pix_std_ps  = (std or 0.0) * 10.0
            w.writerow([f, mm_per_sec, pix_per_sec, pix_std_ps])
    print(f"✅ Data saved to {save_path}")

def run_experiment(flow_axis: str, start_pos: float, end_pos: float,
                   z_height: float,
                   num_repeats=NUM_REPEATS,
                   pre_capture_delay=PRE_CAPTURE_DELAY,
                   capture_time=CAPTURE_TIME,
                   use_computed_return=USE_COMPUTED_RETURN,
                   return_buffer=RETURN_BUFFER):

    results = []
    try:
        with serial.Serial(PRINTER_PORT, PRINTER_BAUD, timeout=2) as ser:
            time.sleep(2)
            axis = 'Y' if flow_axis == 'y' else 'X'

            # Move to initial
            send_gcode(ser, f"G0 Z{z_height} {axis}{start_pos}")
            print(f"[SETUP] At Z={z_height:.2f} mm, {axis}{start_pos}. Settling {SLEEP_TIME}s…")
            time.sleep(SLEEP_TIME)

            base_distance_mm = abs(end_pos - start_pos)

            for i in range(NUM_STEPS):
                current_f = F_START + i * F_STEP
                v_mm_s = current_f / 60.0
                distance_mm = base_distance_mm
                move_start, move_end = start_pos, end_pos

                # 🔑 Dynamic threshold for high-speed mode
                if current_f >= 4000:
                    FRAME = 0.01
                    CAPTURE = 0.5
                    guard_frac = 0.05
                    if distance_mm < 150:
                        distance_mm = 150
                        move_end = move_start + (150 if end_pos > start_pos else -150)
                else:
                    FRAME = 0.1
                    CAPTURE = 2.0
                    guard_frac = 0.20

                print(f"\n=== SPEED STEP {i+1}/{NUM_STEPS} | F{current_f} mm/min | Axis {axis} | Z={z_height:.2f} mm ===")

                repeat_means = []
                for rep in range(num_repeats):
                    print(f"  [REP {rep+1}/{num_repeats}] FORWARD → {axis}{move_end} @F{current_f}")
                    send_gcode(ser, f"G1 {axis}{move_end} F{current_f}")
                    t_start = time.time()

                    travel_time = distance_mm / max(1e-6, v_mm_s)
                    guard = max(0.15, min(0.40, guard_frac * travel_time))
                    cap_time = max(0.20, min(CAPTURE, travel_time - 2*guard))

                    collected = []
                    if cap_time < 0.15:
                        send_gcode(ser, "M400")
                        if pre_capture_delay > 0:
                            print(f"  [REP {rep+1}] Settling {pre_capture_delay:.2f}s (fallback)…")
                            time.sleep(pre_capture_delay)
                        print("  📡 SENSOR LOGGING (fallback, post-move)")
                        t0 = time.time()
                        while time.time() - t0 < CAPTURE:
                            with sensor_lock:
                                if latest_sensor_value is not None:
                                    collected.append(abs(latest_sensor_value))
                            time.sleep(FRAME)
                        print("  📡 SENSOR LOGGING END")
                    else:
                        while time.time() < t_start + guard:
                            time.sleep(0.001)
                        print("  📡 SENSOR LOGGING (moving)")
                        t_end_capture = t_start + guard + cap_time
                        while time.time() < t_end_capture:
                            with sensor_lock:
                                if latest_sensor_value is not None:
                                    collected.append(abs(latest_sensor_value))
                            time.sleep(FRAME)
                        print("  📡 SENSOR LOGGING END")
                        remaining = (t_start + travel_time) - time.time()
                        if remaining > 0: time.sleep(remaining)
                        send_gcode(ser, "M400")

                    if collected:
                        rep_mean = float(np.mean(collected))
                        rep_std  = float(np.std(collected, ddof=1)) if len(collected) > 1 else 0.0
                        repeat_means.append(rep_mean)
                        print(f"  [REP {rep+1}] n={len(collected)} | mean={rep_mean:.2f} | std={rep_std:.2f}")
                    else:
                        print(f"  ⚠️ [REP {rep+1}] No sensor frames captured")

                    print(f"  [REP {rep+1}] RETURN → {axis}{move_start} @F{current_f}")
                    send_gcode(ser, f"G1 {axis}{move_start} F{current_f}")
                    send_gcode(ser, "M400")
                    wait_s = (distance_mm / v_mm_s) + return_buffer if use_computed_return else SLEEP_TIME
                    print(f"  [REP {rep+1}] Post-return settle: {wait_s:.2f}s")
                    time.sleep(wait_s)

                if repeat_means:
                    mean_across = float(np.mean(repeat_means))
                    std_across  = float(np.std(repeat_means, ddof=1)) if len(repeat_means) > 1 else 0.0
                    results.append((current_f, mean_across, std_across))
                    print(f"⇒ F{current_f}: mean={mean_across:.2f}, std={std_across:.2f}")
                else:
                    results.append((current_f, None, None))
                    print(f"⇒ F{current_f}: no usable repeats")

            print(f"[DONE] Sequence complete on axis {axis} at Z={z_height:.2f} mm.")
            save_results(flow_axis, z_height, results)
            all_results[(flow_axis, z_height)] = results

    except Exception as e:
        print(f"❌ Error: {e}")

# ---------- Plotting ----------
def _fit_through_origin(x, y):
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    m = np.isfinite(x) & np.isfinite(y)
    x, y = x[m], y[m]
    if x.size < 2: return np.nan, np.nan
    a = np.dot(x, y) / np.dot(x, x)
    yhat = a * x
    r2 = 1.0 - np.sum((y - yhat)**2) / np.sum(y**2) if np.sum(y**2) > 0 else np.nan
    return a, r2

def plot_three_heights(axis_select='y', heights=HEIGHTS):
    plt.figure(figsize=(7,5))
    for z in heights:
        key = (axis_select, z)
        if key not in all_results: continue
        data = all_results[key]
        y_mm_s = [f/60.0 for f,v,s in data if v is not None]
        x_pix_s = [abs(v)*10.0 for f,v,s in data if v is not None]
        x_err   = [(s or 0.0)*10.0 for f,v,s in data if v is not None]
        if len(x_pix_s) < 2: continue
        a, r2 = _fit_through_origin(x_pix_s, y_mm_s)
        xfit = np.linspace(min(x_pix_s), max(x_pix_s), 100)
        yfit = a * xfit
        plt.errorbar(x_pix_s, y_mm_s, xerr=x_err, fmt='o', capsize=3, label=f"Z={z}mm data")
        plt.plot(xfit, yfit, '--', label=f"Z={z}mm fit: y={a:.4f}x, R²={r2:.3f}")
    plt.xlabel('Pixels/sec (sensor)')
    plt.ylabel('mm/sec (printer)')
    plt.title(f'Calibration ({axis_select.upper()} axis)')
    plt.legend()
    plt.grid(True)
    plt.show()

def _fit_origin_stats(x, y):
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    m = np.isfinite(x) & np.isfinite(y)
    x, y = x[m], y[m]
    n = x.size
    if n < 2: return np.nan, np.nan, np.nan
    Sxx = np.dot(x, x)
    Sxy = np.dot(x, y)
    a = Sxy / Sxx
    yhat = a * x
    resid = y - yhat
    SSR = np.sum(resid**2)
    SST = np.sum(y**2)
    R2 = 1 - (SSR / SST) if SST > 0 else np.nan
    dof = n - 1
    SE_a = np.sqrt((SSR / dof) / Sxx) if (dof > 0 and Sxx > 0) else np.nan
    return a, R2, SE_a

def slope_table(axis_select='y', heights=None):
    if heights is None:
        heights = sorted({z for (ax,z) in all_results.keys() if ax==axis_select})
    rows = []
    for z in heights:
        key = (axis_select, z)
        if key not in all_results: continue
        data = all_results[key]
        y_mm_s  = [f/60.0 for f,v,s in data if v is not None]
        x_pix_s = [abs(v)*10.0 for f,v,s in data if v is not None]
        if len(x_pix_s) < 2: continue
        a, r2, se = _fit_origin_stats(x_pix_s, y_mm_s)
        rows.append((z,a,r2,se))
    rows.sort(key=lambda r:r[0])
    return rows

def plot_slope_vs_height(axis_select='y', heights=None, show_se=True, annotate=True):
    rows = slope_table(axis_select, heights)
    if not rows: return
    zs = np.array([r[0] for r in rows])
    a  = np.array([r[1] for r in rows])
    r2 = np.array([r[2] for r in rows])
    se = np.array([r[3] for r in rows])
    plt.figure(figsize=(7,5))
    plt.errorbar(zs, a, yerr=(se if show_se else None), fmt='o-', capsize=3)
    if annotate:
        for zi, ai, r2i in zip(zs, a, r2):
            plt.text(zi, ai, f"{ai:.4f}\nR²={r2i:.3f}", ha='center', va='bottom', fontsize=8)
    plt.xlabel('Z Height (mm)')
    plt.ylabel('Slope a (mm/px)')
    plt.title(f'Slope vs Height ({axis_select.upper()} axis)')
    plt.grid(True, linestyle='--', alpha=0.6)
    plt.show()

def fit_global_slope_vs_height(axis_select='y', heights=None):
    """
    Fit a(Z) = k*Z through origin using slopes from slope_table.
    """
    rows = slope_table(axis_select, heights)
    if not rows:
        print("⚠️ No slope data available.")
        return
    zs = np.array([r[0] for r in rows], dtype=float)
    a  = np.array([r[1] for r in rows], dtype=float)
    k = np.dot(zs, a) / np.dot(zs, zs) if np.dot(zs, zs) > 0 else np.nan
    a_hat = k * zs
    ss_res = np.sum((a - a_hat)**2)
    ss_tot = np.sum(a**2)
    r2 = 1 - ss_res/ss_tot if ss_tot > 0 else np.nan
    print(f"🌐 Global fit (through origin): a(Z) ≈ {k:.6f} * Z   (R²={r2:.3f})")
    plt.figure(figsize=(7,5))
    plt.errorbar(zs, a, fmt='o', capsize=3, label="Per-height slopes")
    z_fit = np.linspace(0, max(zs)*1.1, 100)
    plt.plot(z_fit, k*z_fit, 'r--', label=f"Global fit: a(Z)={k:.4f}*Z, R²={r2:.3f}")
    plt.xlabel('Z Height (mm)')
    plt.ylabel('Slope a (mm/px)')
    plt.title(f'Global Slope vs Height Fit ({axis_select.upper()} axis)')
    plt.grid(True, linestyle='--', alpha=0.6)
    plt.legend()
    plt.show()

# ---------- Main ----------
if __name__ == "__main__":
    sensor_thread = threading.Thread(target=read_from_serial, args=(SENSOR_PORT, SENSOR_BAUD), daemon=True)
    sensor_thread.start()

    # Run Y-axis
    current_axis = 'y'
    for z in HEIGHTS:
        run_experiment('y', Y_START, Y_END, z_height=z)
    plot_three_heights(axis_select='y', heights=HEIGHTS)
    plot_slope_vs_height(axis_select='y', heights=HEIGHTS)
    fit_global_slope_vs_height(axis_select='y', heights=HEIGHTS)

    # Run X-axis
    #current_axis = 'x'
  #  for z in HEIGHTS:
   #     run_experiment('x', X_START, X_END, z_height=z)
  #  plot_three_heights(axis_select='x', heights=HEIGHTS)
  #  plot_slope_vs_height(axis_select='x', heights=HEIGHTS)
   # fit_global_slope_vs_height(axis_select='x', heights=HEIGHTS)

    # Park
    try:
        with serial.Serial(PRINTER_PORT, PRINTER_BAUD, timeout=2) as ser:
            send_gcode(ser, "G0 X0 Y0 Z50")
            print("✅ Printer parked safely at X0 Y0 Z50")
    except:
        print("⚠️ Could not send park command.")

