import os,signal,subprocess as sp,time,sys,pathlib,math
import rclpy
from riva_interfaces.msg import NavigationGoal,NavigationStatus,ActuatorCommand,LocalizationStatus,SafetyStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
route=False
out=pathlib.Path.home()/'RIVA_Experiments'/time.strftime('quick_%Y%m%d_%H%M%S')
out.mkdir(parents=True)
print(out)
jobs=[]
def start(name,*args):
 jobs.append(sp.Popen(args,stdout=open(out/(name+'.log'),'w'),stderr=sp.STDOUT,start_new_session=True))
def alive():
 for job in jobs:
  if job.poll()!=None:raise RuntimeError(str(job.args)+' exited. Check logs in '+str(out))
def ready(*args,match):
 for _ in range(35):
  alive()
  try:
   if match in sp.check_output(args,timeout=4,text=True,stderr=sp.DEVNULL):return
  except sp.SubprocessError:pass
  time.sleep(.5)
 raise RuntimeError('Timeout waiting for '+match)
rclpy.init(args=[])
n=rclpy.create_node('riva_sim_check')
D={}; times={}
def sub(key,cls,path):
 def cb(m):
  D[key]=m;times[key]=time.monotonic()
  if key=='nav' and D.get('last')!=m.reason:
   print(m.reason);D['last']=m.reason
 n.create_subscription(cls,path,cb,10)
sub('nav',NavigationStatus,'/riva/navigation/status')
sub('loc',LocalizationStatus,'/riva/localization/status')
sub('safe',SafetyStatus,'/riva/safety/status')
sub('cmd',ActuatorCommand,'/riva/actuators/command')
sub('odom',Odometry,'/riva/sim/ground_truth/odom')
goal=n.create_publisher(NavigationGoal,'/riva/navigation/goal',10)
stop=n.create_publisher(Bool,'/riva/safety/estop',10)
def wait(test,seconds,label):
 print(label)
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  alive();rclpy.spin_once(n,timeout_sec=.1)
  if len(times)==5 and time.monotonic()-min(times.values())<1 and test():return
 raise RuntimeError('Timeout at '+label)
def speed():
 v=D['odom'].twist.twist.linear
 return math.hypot(v.x,v.y)
def neutral():
 c=D['cmd']
 return c.left_norm==c.right_norm==0 and c.left_esc_us==c.right_esc_us==1500
def point():
 p=D['odom'].pose.pose.position
 return p.x,p.y
sent=False
try:
 print('Starting isolated Gazebo server')
 start('server','gz','sim','-s','-r','-v','4',str(pathlib.Path('riva_pond_1ms.sdf').resolve()))
 ready('gz','service','-l',match='/world/pond/create')
 start('spawn','ros2','launch','riva_description','spawn.launch.py')
 ready('gz','model','--list',match='- riva')
 start('heartbeat','ros2','run','riva_control','heartbeat_node','--ros-args','-p','use_sim_time:=true')
 hb=jobs[-1]
 start('stack','ros2','launch',str(pathlib.Path('riva_stack.launch.py').resolve()),'rviz:=false')
 wait(lambda:goal.get_subscription_count()==1 and stop.get_subscription_count()>=1 and D['loc'].state==1 and D['safe'].state==0 and not D['safe'].active_faults and neutral() and n.count_publishers('/riva/actuators/command')==1,60,'Checking sensors and neutral output')
 from geometry_msgs.msg import Point
 g=NavigationGoal();g.header.frame_id='map';g.type=0;g.tolerance_m=.3
 g.waypoints=[Point(x=float(x),y=float(y)) for x,y in ([(9,0),(12,3),(14,3),(16,0)] if route else [(9,0)])]
 goal.publish(g);sent=True
 wait(lambda:D['nav'].state==1 and not neutral() and speed()>.15,25,'Checking motion')
 if D['safe'].state!=1 or D['safe'].heartbeat_lost or n.count_publishers('/riva/heartbeat')!=1:
  raise RuntimeError('Expected AUTO with one healthy heartbeat')
 print('AUTO speed',speed(),'m/s. Stopping only the simulated supervisor heartbeat.')
 jobs.remove(hb)
 try:
  os.killpg(hb.pid,signal.SIGINT)
  def protected():
   a=D['safe']
   return a.heartbeat_lost and a.state==0 and not a.software_estop and not a.hardware_estop and not a.auto_command_stale and 'supervisor heartbeat lost' in a.active_faults and neutral()
  wait(protected,10,'Waiting for heartbeat timeout and neutral ESCs')
  print('Fault',D['safe'].active_faults,'ESCs',D['cmd'].left_esc_us,D['cmd'].right_esc_us)
  def stamp():
   t=D['cmd'].header.stamp
   return t.sec+t.nanosec*1e-9
  begin=stamp(); deadline=time.monotonic()+10
  while stamp()-begin<2:
   alive();rclpy.spin_once(n,timeout_sec=.1)
   if not protected() or time.monotonic()>deadline or time.monotonic()-min(times.values())>1: raise RuntimeError('Lost neutral or fresh feedback')
  print('PASS heartbeat lost during AUTO, both ESCs neutral for 2 simulated seconds')
 finally:
  jobs.append(hb)

finally:
 if sent and rclpy.ok():
  stop.publish(Bool(data=True));goal.publish(NavigationGoal(type=3));time.sleep(.3)
 for sig in [signal.SIGINT,signal.SIGTERM,signal.SIGKILL]:
  for job in reversed(jobs):
   try:os.killpg(job.pid,sig)
   except ProcessLookupError:pass
  time.sleep(1)
 n.destroy_node();rclpy.try_shutdown()
