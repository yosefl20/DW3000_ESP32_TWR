import serial
import argparse
import re
import time
from collections import deque

def main():
    parser = argparse.ArgumentParser(
        description="Read distances from serial port, compute neighbor‐based average, timestamp each, and write to text file."
    )
    parser.add_argument('--port', default='COM10',
                        help='Serial port (e.g. COM11 or /dev/ttyUSB0)')
    parser.add_argument('--baud', type=int, default=115200,
                        help='Baud rate (default: 115200)')
    parser.add_argument('--window', type=int, default=1,
                        help='Neighbor window size k (averages 2k+1 samples)')
    parser.add_argument('--output', default='averages.txt',
                        help='Output text file')
    args = parser.parse_args()

    k = args.window
    window_size = 2 * k + 1
    print(f"Listening on {args.port} at {args.baud} baud; neighbor window k={k} → window size={window_size}")

    # Regex to match "<number> cm"
    value_pattern = re.compile(r':\s*([0-9]+)\s*cm')

    ser = serial.Serial(args.port, args.baud, timeout=1)
    buffer = deque(maxlen=window_size)

    start_time = time.time()

    with open(args.output, 'w') as f:
        while True:
            raw = ser.readline()
            if not raw:
                # heartbeat
                print('.', end='', flush=True)
                continue

            line = raw.decode('utf-8', errors='ignore').strip()
            print(f"RAW > {line}")

            m = value_pattern.search(line)
            if not m:
                continue

            try:
                value = float(m.group(1))
            except ValueError:
                continue

            buffer.append(value)
            if len(buffer) == window_size:
                avg = sum(buffer) / window_size
                elapsed = time.time() - start_time  # seconds since start
                # Write timestamp (s) and average, separated by tab
                f.write(f"{elapsed:.3f}\t{avg}\n")
                f.flush()
                print(f"Averaged (k={k}) at {elapsed:.3f}s: {avg}")

if __name__ == '__main__':
    main()
