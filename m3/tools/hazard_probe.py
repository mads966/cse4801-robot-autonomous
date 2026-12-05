# ----- [Step 7] hazard_probe.py: count /hazard_detection and /ir_intensity messages for 30 s (robot connection check) -----
# Subscribes to /hazard_detection and /ir_intensity for 30 s and counts messages (IR is the control: it works).
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from irobot_create_msgs.msg import HazardDetectionVector, IrIntensityVector

rclpy.init()
n = Node('m3e_hazard_probe')
c = {'h': 0, 'i': 0, 'types': {}}
NAMES = {0: 'BACKUP_LIMIT', 1: 'BUMP', 2: 'CLIFF', 3: 'STALL', 4: 'WHEEL_DROP', 5: 'OBJECT_PROXIMITY'}

def on_h(m):
    c['h'] += 1
    for d in m.detections:
        k = f"{NAMES.get(d.type, d.type)} {d.header.frame_id}"
        c['types'][k] = c['types'].get(k, 0) + 1

n.create_subscription(HazardDetectionVector, '/hazard_detection', on_h, qos_profile_sensor_data)
n.create_subscription(IrIntensityVector, '/ir_intensity', lambda m: c.__setitem__('i', c['i'] + 1), qos_profile_sensor_data)
t0, last = time.time(), 0.0
while time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() - last >= 5:
        print(f"{time.time() - t0:4.0f} s   hazard messages {c['h']:5d}   ir messages {c['i']:5d}", flush=True)
        last = time.time()
print('hazards seen:', c['types'] or 'none', flush=True)
