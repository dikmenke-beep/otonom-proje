import sys, types, time
# --- minimal rclpy / msgs stubs
class Param:
    def __init__(s,v): s.value=v
class Logger:
    def info(s,m,**k): print("INFO",m)
    def warn(s,m,**k): print("WARN",m)
    def error(s,m,**k): print("ERR",m)
class Clock:
    def now(s):
        class T:
            def to_msg(s): return 0
        return T()
class Node:
    def __init__(s,name): s._p={}; s.pubs={}
    def declare_parameter(s,n,v): s._p[n]=v
    def get_parameter(s,n): return Param(s._p[n])
    def create_publisher(s,t,n,q):
        lst=[]; s.pubs[n]=lst
        class P:
            def publish(_,m): lst.append(m)
        return P()
    def create_subscription(s,*a): pass
    def create_timer(s,*a): pass
    def get_logger(s): return Logger()
    def get_clock(s): return Clock()
rclpy=types.ModuleType('rclpy'); rnode=types.ModuleType('rclpy.node'); rnode.Node=Node
sys.modules['rclpy']=rclpy; sys.modules['rclpy.node']=rnode
class Hdr: stamp=None; frame_id=''
class Vec: x=0.0;y=0.0;z=0.0
class V3S:
    def __init__(s): s.header=Hdr(); s.vector=Vec()
class Lin: x=0.0
class Twist:
    def __init__(s): s.linear=type('L',(),{'x':0.0})(); s.angular=type('A',(),{'z':0.0})()
gm=types.ModuleType('geometry_msgs'); gmm=types.ModuleType('geometry_msgs.msg'); gmm.Twist=Twist; gmm.Vector3Stamped=V3S
sm=types.ModuleType('std_msgs'); smm=types.ModuleType('std_msgs.msg'); smm.Float64MultiArray=object
for k,v in {'geometry_msgs':gm,'geometry_msgs.msg':gmm,'std_msgs':sm,'std_msgs.msg':smm}.items(): sys.modules[k]=v
# fake serial
class FakeSerial:
    def __init__(s,*a,**k): s.out=[]; s.inb=b"READY\r\n"
    @property
    def in_waiting(s): return len(s.inb)
    def read(s,n):
        d=s.inb[:n] if n else b""; s.inb=s.inb[len(d):]; return d
    def write(s,b):
        s.out.append(b.decode())
        line=b.decode().strip()
        if line=="S": s.inb+=b"OK,0,0,0,0\r\n"; return
        vr,vl,sr,sl=line.split(",")
        pr=round(255*float(vr)/8.06); pl=round(255*float(vl)/8.06)
        s.inb+=f"OK,{pr},{pl},{sr},{sl}\r\n".encode()
    def close(s): pass
ser=types.ModuleType('serial'); ser.Serial=FakeSerial; sys.modules['serial']=ser
sys.path.insert(0,'/home/claude/ros/robot_bridge')
from robot_bridge.motor_bridge_node import MotorBridge
n=MotorBridge()
t=Twist(); t.linear.x=0.3; t.angular.z=1.0
n.on_cmd_vel(t); n.on_timer(); n.on_timer()
print("sent:",n.ser.out)
print("pwm:",[(m.vector.x,m.vector.y) for m in n.pubs['motor_pwm']])
print("volt:",[(round(m.vector.x,2),round(m.vector.y,2)) for m in n.pubs['motor_voltage']])
t.linear.x=0.0; t.angular.z=-4.0; n.on_cmd_vel(t); n.on_timer()
print("spin right:",n.ser.out[-1].strip())
n.target_stamp-=1.0; n.on_timer(); print("after timeout:",n.ser.out[-1].strip())
n.stop(); print("stop:",n.ser.out[-1].strip() if n.ser else 'closed')
