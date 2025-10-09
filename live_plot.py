import matplotlib
matplotlib.use('Qt5Agg')

import serial
import re
import time
import argparse
from collections import deque
import matplotlib.pyplot as plt

def main():
    parser = argparse.ArgumentParser(
        description="Real-time plot of position, speed, and acceleration "
                    "with independent ±k window smoothing and data logging."
    )
    parser.add_argument('--port', default='COM11',
                        help='Serial port (e.g. COM11 or /dev/ttyUSB0)')
    parser.add_argument('--baud', type=int, default=115200,
                        help='Baud rate (default: 115200)')
    parser.add_argument('--win-pos', type=int, default=1,
                        help='Position smoothing window k (centered ±k)')
    parser.add_argument('--win-speed', type=int, default=1,
                        help='Speed smoothing window k (centered ±k)')
    parser.add_argument('--win-accel', type=int, default=1,
                        help='Acceleration smoothing window k (centered ±k)')
    parser.add_argument('--output', default='averages.txt',
                        help='Output text file for time, position, speed, accel')
    args = parser.parse_args()

    # Calculate window sizes
    k_pos = args.win_pos
    k_spd = args.win_speed
    k_acc = args.win_accel
    pos_win = 2 * k_pos + 1
    spd_win = 2 * k_spd + 1
    acc_win = 2 * k_acc + 1

    print(f"Listening on {args.port} @ {args.baud} baud")
    print(f"Windows → Position: k={k_pos} (size={pos_win}), "
          f"Speed: k={k_spd} (size={spd_win}), "
          f"Accel: k={k_acc} (size={acc_win})"
          )
    print(f"Logging to: {args.output}")

    # Regex to extract the "<number> cm" field
    value_pattern = re.compile(r':\s*([0-9]+)\s*cm')

    # Open serial port with a timeout
    ser = serial.Serial(args.port, args.baud, timeout=1)

    # Deques for smoothing
    pos_buf = deque(maxlen=pos_win)
    spd_buf = deque(maxlen=spd_win)
    acc_buf = deque(maxlen=acc_win)

    # Data lists
    times, positions, speeds, accels = [], [], [], []

    start_time = time.time()
    last_pos = None
    last_spd = None
    last_time = None

    # Open output file
    f = open(args.output, 'w')
    # Write header
    f.write("Time(s)\tPosition(cm)\tSpeed(cm/s)\tAccel(cm/s^2)\n")
    f.flush()

    # Set up interactive plot
    plt.ion()
    fig, ax = plt.subplots()
    line_pos, = ax.plot([], [], label='Position (cm)', color='blue')
    line_spd, = ax.plot([], [], label='Speed (cm/s)', color='red')
    line_acc, = ax.plot([], [], label='Acceleration (cm/s²)', color='green')
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Value')
    ax.set_title('Real-time Kinematics')
    ax.legend()
    ax.grid(True)
    plt.show(block=False)

    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue

            line = raw.decode('utf-8', errors='ignore').strip()
            m = value_pattern.search(line)
            if not m:
                continue

            raw_val = float(m.group(1))
            t = time.time() - start_time

            # 1) Smooth position
            pos_buf.append(raw_val)
            if len(pos_buf) < pos_win:
                continue
            pos_sm = sum(pos_buf) / pos_win

            # 2) Instantaneous speed from smoothed position
            if last_pos is None or last_time is None:
                spd_inst = 0.0
            else:
                dt = t - last_time
                spd_inst = (pos_sm - last_pos) / dt if dt > 0 else 0.0

            # 3) Smooth speed
            spd_buf.append(spd_inst)
            if len(spd_buf) < spd_win:
                last_pos = pos_sm
                last_time = t
                continue
            spd_sm = sum(spd_buf) / spd_win

            # 4) Instantaneous acceleration from smoothed speed
            if last_spd is None:
                acc_inst = 0.0
            else:
                dt = t - last_time
                acc_inst = (spd_sm - last_spd) / dt if dt > 0 else 0.0

            # 5) Smooth acceleration
            acc_buf.append(acc_inst)
            if len(acc_buf) < acc_win:
                 last_spd = spd_sm
                 last_time = t
                 continue
            acc_sm = sum(acc_buf) / acc_win

            # Record values
            last_pos = pos_sm
            last_spd = spd_sm
            last_time = t

            times.append(t)
            positions.append(pos_sm)
            speeds.append(spd_sm)
            accels.append(acc_sm)

            # Log to file
            f.write(f"{t:.3f}\t{pos_sm:.3f}\t{spd_sm:.3f}\t{acc_sm:.3f}\n")
            f.flush()

            # Update plot
            line_pos.set_data(times, positions)
            line_spd.set_data(times, speeds)
            line_acc.set_data(times, accels)

            ax.relim()
            ax.autoscale_view()
            fig.canvas.draw()
            plt.pause(0.01)
    finally:
        f.close()

if __name__ == '__main__':
    main()
