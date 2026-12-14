"""
Capture the balancing robot's serial output to files, and plot it afterwards.

  Record:  python tools/capture_log.py                 (auto-picks the port if only one)
           python tools/capture_log.py --port COM5
  Plot:    python tools/capture_log.py --plot logs/run_20261207_153000.csv
           python tools/capture_log.py --plot logs/run_20261207_153000_crash1.csv

Close the Arduino Serial Monitor first: only one program can hold the port.
Opening the port RESETS the Uno, so start this script, then hold the robot upright
for calibration as usual. Ctrl+C stops recording.

Each run writes, in logs/ next to the sketch:
  run_<time>.txt         every line exactly as received (cfg:, csv:, crash dumps, ...)
  run_<time>.csv         the 50 Hz data stream (balancing_robot.ino with LOG_MODE 1)
  run_<time>_crashN.csv  one file per crash-recorder dump (the last 0.8 s at 100 Hz)
"""
import argparse
import csv
import datetime as dt
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
LOG_DIR = ROOT / "logs"

STREAM_SCALE = {"deg_x10": 10, "dps_x10": 10, "tgt_x10": 10, "spd_x100": 100, "pos_cm": 100,
                "cmd_x100": 100}


def pick_port(requested):
    from serial.tools import list_ports
    if requested:
        return requested
    ports = list(list_ports.comports())
    if len(ports) == 1:
        return ports[0].device
    names = ", ".join(f"{p.device} ({p.description})" for p in ports) or "none found"
    sys.exit(f"Pass --port. Serial ports: {names}")


def record(port, baud):
    import serial
    LOG_DIR.mkdir(exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    raw_path = LOG_DIR / f"run_{stamp}.txt"
    csv_path = LOG_DIR / f"run_{stamp}.csv"
    print(f"Opening {port} at {baud}. The board resets now: hold the robot upright.")
    print(f"Saving to {raw_path.name}, {csv_path.name}. Ctrl+C to stop.")

    crash_n, crash_rows, crash_header = 0, None, None
    stream_rows = 0
    with serial.Serial(port, baud, timeout=1) as ser, \
            open(raw_path, "w", newline="") as raw, open(csv_path, "w", newline="") as cf:
        stream = csv.writer(cf)
        header_written = False
        try:
            while True:
                line = ser.readline().decode("ascii", errors="replace").strip()
                if not line:
                    continue
                raw.write(line + "\n")

                if line.startswith("csv:"):
                    cols = [c for c in line[4:].split(",") if "=" not in c]
                    if not header_written:
                        stream.writerow(cols)
                        header_written = True
                    print(line)
                elif line.startswith("crash_begin"):
                    crash_rows, crash_header = [], None
                    print(f"\n*** crash dump started ({line})")
                elif line.startswith("c,") and crash_rows is not None:
                    parts = line.split(",")[1:]
                    if crash_header is None and parts[0] == "i":
                        crash_header = parts
                    else:
                        crash_rows.append(parts)
                elif line.startswith("crash_end") and crash_rows is not None:
                    crash_n += 1
                    path = LOG_DIR / f"run_{stamp}_crash{crash_n}.csv"
                    with open(path, "w", newline="") as f:
                        w = csv.writer(f)
                        w.writerow(crash_header or ["i", "deg_x10", "dps_x10", "demand", "tgt_x10", "spd_x100"])
                        w.writerows(crash_rows)
                    print(f"*** saved {path.name} ({len(crash_rows)} samples)\n")
                    crash_rows = None
                elif line[0].isdigit() and "," in line:
                    stream.writerow(line.split(","))
                    stream_rows += 1
                    if stream_rows % 50 == 0:   # about once a second at 50 Hz
                        print("  " + line)
                else:
                    print(line)                  # cfg:, Ready, readable-mode lines, errors
        except KeyboardInterrupt:
            print(f"\nStopped. {stream_rows} data lines, {crash_n} crash dump(s).")


def plot(path):
    import matplotlib.pyplot as plt
    import pandas as pd
    path = pathlib.Path(path)
    df = pd.read_csv(path)
    crash = "t_ms" not in df.columns
    if crash:
        df = df[df["deg_x10"].astype(str) != "GLITCH"].apply(pd.to_numeric)
        x, xlabel = df["i"] * 10, "ms before trip (0 = passed 30 deg)"
    else:
        df = df.apply(pd.to_numeric, errors="coerce").dropna()
        x, xlabel = (df["t_ms"] - df["t_ms"].iloc[0]) / 1000.0, "seconds"
    for col, k in STREAM_SCALE.items():
        if col in df:
            df[col] = df[col] / k

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    ax[0].plot(x, df["deg_x10"], label="deg (estimated tilt)")
    ax[0].plot(x, df["tgt_x10"], label="tgt (target lean)")
    ax[0].axhline(0, color="gray", lw=0.5)
    ax[0].set_ylabel("degrees"); ax[0].legend(loc="upper left")
    ax[1].plot(x, df["demand"], label="demand")
    if "pwmR" in df:
        ax[1].plot(x, df["pwmR"], label="pwmR (A)", alpha=0.6)
        ax[1].plot(x, df["pwmL"], label="pwmL (B)", alpha=0.6)
    ax[1].set_ylabel("PWM units"); ax[1].legend(loc="upper left")
    # Logs from before the encoders: spd was an estimate (1 = full drive), no pos column.
    encoders = "pos_cm" in df
    ax[2].plot(x, df["spd_x100"], label="spd (wheel speed, m/s)" if encoders else "spd (estimated speed, 1 = max)")
    if encoders:
        ax[2].plot(x, df["pos_cm"], label="pos (m from home)")
    if "cmd_x100" in df:
        ax[2].plot(x, df["cmd_x100"], "--", label="cmd (commanded speed, m/s)")
    ax2 = ax[2].twinx()
    ax2.plot(x, df["dps_x10"], color="tab:red", alpha=0.4, label="dps (tilt rate)")
    ax[2].set_ylabel("m/s, m" if encoders else "speed"); ax2.set_ylabel("deg/s")
    ax[2].legend(loc="upper left"); ax2.legend(loc="upper right")
    ax[2].set_xlabel(xlabel)
    fig.suptitle(path.name)
    fig.tight_layout()
    plt.show()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="e.g. COM5 (default: the only port present)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--plot", metavar="CSV", help="plot a saved run or crash file instead of recording")
    a = ap.parse_args()
    if a.plot:
        plot(a.plot)
    else:
        record(pick_port(a.port), a.baud)
