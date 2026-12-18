"""Тест: дочекатися, коли дрон іде до P1 по коридору y > 6.5, взяти /mission/active_path,
знайти точку на решті шляху за D м попереду й викликати scripts/add_obstacle.sh."""
import math, subprocess, sys, time
import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.qos import qos_profile_sensor_data
ROOT = sys.argv[1]
rclpy.init(); n = rclpy.create_node('place_on_path_test')
st = {'odom': None, 'path': []}
n.create_subscription(Odometry, '/odometry', lambda m: st.__setitem__('odom', (m.pose.pose.position.x, m.pose.pose.position.y)), qos_profile_sensor_data)
n.create_subscription(Path, '/mission/active_path', lambda m: st.__setitem__('path', [(p.pose.position.x, p.pose.position.y) for p in m.poses]), 10)
end = time.monotonic() + 900
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
    o = st['odom']
    if o and o[1] > 6.5 and o[0] < 0.3 and len(st['path']) >= 2:
        break
print('дрон', st['odom'], 'точок шляху', len(st['path']), flush=True)
path = st['path']; o = st['odom']
i = min(range(len(path)), key=lambda k: math.dist(path[k], o))
rest = [o] + path[i + 1:]
def at(d):
    s = 0.0
    for a, b in zip(rest, rest[1:]):
        L = math.dist(a, b)
        if s + L >= d:
            f = (d - s) / L; return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
        s += L
    return None
n.destroy_node(); rclpy.try_shutdown()
for d in (2.0, 2.5, 3.0, 3.5):
    p = at(d)
    if p is None: break
    print(f'спроба: {d} м попереду -> ({p[0]:.2f}; {p[1]:.2f})', flush=True)
    r = subprocess.run([ROOT + '/scripts/add_obstacle.sh', f'{p[0]:.2f}', f'{p[1]:.2f}'], capture_output=True, text=True)
    print(r.stdout.strip(), r.stderr.strip()[-300:], 'код', r.returncode, flush=True)
    if r.returncode == 0: break
