"""Test fixture. The driver uses a pseudo-terminal and a separate local ROS domain."""
import os, pty, select, struct, signal, subprocess, sys, time, yaml
from pathlib import Path
os.environ.update(ROS_DOMAIN_ID="94", ROS_LOCALHOST_ONLY="1", CHASSIS_TEST="1")
master, slave = pty.openpty()
port = os.ttyname(slave)
assert port.startswith('/dev/pts/')
driver = str(Path.home() / 'chassis_ws/install/chassis_driver/lib/chassis_driver/chassis_node')
params = str(Path.home() / 'chassis_ws/install/chassis_driver/share/chassis_driver/config/chassis.yaml')
modern = os.getenv('SIM_NEW_FW') == '1'
cfg = yaml.safe_load(Path(params).read_text())['chassis_driver']['ros__parameters']
# Never pass the production serial port into the simulator, even as a default.
args = [driver, '--ros-args', '-p', 'serial_port:=' + port]
for k in ('max_linear_speed','max_angular_speed','max_rpm','swap_sides','track_width','wheel_radius'):
    args.extend(['-p', k+':='+str(cfg[k]).lower()])
proc = subprocess.Popen(args)
server = subprocess.Popen([sys.executable, 'bridge.py'])
buf = bytearray()
deadline = time.monotonic()+480
last = None
assert os.environ["ROS_DOMAIN_ID"] != "67"
def end(*args):
    raise KeyboardInterrupt()
signal.signal(signal.SIGTERM,end)
try:
    while time.monotonic() < deadline and proc.poll() is None and server.poll() is None:
        if not select.select([master],[],[],.2)[0]:
            continue
        buf.extend(os.read(master,4096))
        while len(buf)>=13:
            if buf[:2]==b'\xaa\x55':
                if len(buf)<20:break
                del buf[:20]
                continue
            assert buf[:4]==b'\xaa\xc8\x10\x03'
            op,seq,sid,l,r=struct.unpack('<BBHhh',buf[4:12])
            assert max(abs(l),abs(r)) <= (1740 if modern else 100)
            if (op,l,r)!=last:
                print('virtual CAN',op,l,r,flush=True)
                last=(op,l,r)
            cap,mark=(1740,0x4650) if modern else (0,0)
            os.write(master,b'\xaa\xc8\x11\x03'+struct.pack('<BBHhh',int(op!=0),seq,sid,cap,mark)+b'\x55')
            del buf[:13]
except KeyboardInterrupt:
    pass
finally:
    for p in (server,proc):
        if p.poll() is None: p.send_signal(signal.SIGINT)
        p.wait(timeout=6)
