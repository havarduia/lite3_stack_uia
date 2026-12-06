"""On the Orin during a walk: where is the lidar's data when FAST-LIO2 gets none?
10 Hz samples of every UDP socket's receive queue and drops, each CPU's time by kind, and the
threads of the lidar driver and FAST-LIO2; plus arrival gaps on the ROS topics. argv: seconds, out file."""
import glob, os, struct, subprocess, sys, threading, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry

out = open(sys.argv[2], 'w', buffering=1)
log = lambda kind, *a: out.write('%.3f %s %s\n' % (time.time(), kind, ' '.join(str(x) for x in a)))
pids = {n: subprocess.run(['pgrep', '-f', p], capture_output=True, text=True).stdout.split()
        for n, p in (('livox', 'livox_ros_driver2_node'), ('fastlio', 'fastlio_mapping --ros-args'))}
log('PIDS', pids)

def sample():
    while True:
        for l in open('/proc/net/udp').read().splitlines()[1:]:
            f = l.split()                       # port, bytes waiting in the receive queue, drops
            log('UDP', int(f[1].split(':')[1], 16), int(f[4].split(':')[1], 16), f[-1])
        log('CPU', *[' '.join(l.split()[1:9]) + ' |' for l in open('/proc/stat') if l.startswith('cpu') and l[3] != ' '])
        log('SOFTNET', *[l.split()[1] + '/' + l.split()[2] for l in open('/proc/net/softnet_stat')])     # dropped/time_squeeze, hex
        for n, ps in pids.items():
            for p in ps:
                for t in glob.glob('/proc/%s/task/*/stat' % p):
                    try:
                        s = open(t).read(); r = s[s.rindex(')') + 2:].split()
                        log('THR', n, t.split('/')[4], s[s.index('(') + 1:s.rindex(')')], r[0], int(r[11]) + int(r[12]), r[36])
                    except OSError:
                        pass
        time.sleep(0.1)
threading.Thread(target=sample, daemon=True).start()

rclpy.init(); node = rclpy.create_node('freezewatch'); seen = {}
def gap(name, limit):
    def cb(raw):
        t = time.time(); sec, ns = struct.unpack_from('<iI', raw, 4); p = seen.get(name)
        if p and t - p > limit:
            log('GAP', name, 'nothing for %.2f s, then stamp age %.2f' % (t - p, t - sec - ns * 1e-9))
        seen[name] = t
    return cb
for name, typ, lim in (('/livox/lidar', PointCloud2, 0.3), ('/livox/imu', Imu, 0.1), ('/Odometry', Odometry, 0.3)):
    node.create_subscription(typ, name, gap(name, lim), qos_profile_sensor_data, raw=True)
end = time.time() + float(sys.argv[1])
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)
log('END')
