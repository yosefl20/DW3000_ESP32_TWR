import numpy as np
import matplotlib.pyplot as plt

# Load data: columns = [Time(s), Position(cm), Speed(cm/s), Accel(cm/s^2)]
data = np.loadtxt('averages.txt', skiprows=1)

t   = data[:, 0]
pos = data[:, 1]
spd = data[:, 2]
acc = data[:, 3]

plt.figure()
plt.plot(t, pos, label='Position (cm)', color='blue')
plt.plot(t, spd, label='Speed (cm/s)', color='red')
plt.plot(t, acc, label='Acceleration (cm/s²)', color='green')

plt.xlabel('Time (s)')
plt.ylabel('Value')
plt.title('Position, Speed, and Acceleration vs Time')
plt.legend()
plt.tight_layout()


plt.savefig("kinematics.png")
print("Plot saved to kinematics.png")
