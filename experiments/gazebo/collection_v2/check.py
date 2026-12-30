import os,signal,subprocess as sp,time,sys,pathlib,math
import rclpy
from riva_interfaces.msg import NavigationGoal,NavigationStatus,ActuatorCommand,LocalizationStatus,SafetyStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
route=sys.argv[1]=='route'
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
 print('Status',D.get('last'),'count',getattr(D.get('count'),'data',None),'feedback ages',{k:round(time.monotonic()-v,2) for k,v in times.items()})
 if 'channels' in globals():print('Target',target,'subscribers',[c.get_subscription_count() for c in channels],'wings',wings(),'roller',roller())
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
  if all(time.monotonic()-times.get(k,-10)<1 for k in ('nav','safe','cmd','loc','odom')) and test():return
 print('Status',D.get('last'),'count',getattr(D.get('count'),'data',None),'feedback ages',{k:round(time.monotonic()-v,2) for k,v in times.items()})
 if 'channels' in globals():print('Target',target,'subscribers',[c.get_subscription_count() for c in channels],'wings',wings(),'roller',roller())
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
 start('stack','ros2','launch',str(pathlib.Path('riva_stack.launch.py').resolve()),'rviz:=false')
 wait(lambda:goal.get_subscription_count()==1 and stop.get_subscription_count()>=1 and D['loc'].state==1 and D['safe'].state==0 and not D['safe'].active_faults and neutral() and n.count_publishers('/riva/actuators/command')==1,60,'Checking sensors and neutral output')
 from geometry_msgs.msg import Point
 from std_msgs.msg import Float64,Int32
 from sensor_msgs.msg import JointState
 from tf2_msgs.msg import TFMessage
 start('counter',sys.executable,'-u','counter.py','--ros-args','-r','/riva/odom:=/riva/sim/ground_truth/odom')
 sub('count',Int32,'/riva/bin/count')
 joints={}
 def feedback(m):
  for name,pos,vel in zip(m.name,m.position,m.velocity):
   joints[name.split('::')[-1]]=(pos,vel,time.monotonic())
 n.create_subscription(JointState,'/joint_states',feedback,5)
 target=[]
 def detect(msg):
  target[:]=[msg.x,msg.y,time.monotonic()]
 n.create_subscription(Point,'/riva/mock/foam',detect,5)
 start('target',sys.executable,'-u','target.py')
 channels=[n.create_publisher(Float64,'/riva/'+topic,10) for topic in ['wing_port/cmd_pos','wing_stbd/cmd_pos','conveyor/cmd_vel']]
 lastdrive=[0.]
 def drive(w,b):
  if w and time.monotonic()-lastdrive[0]<.05:return
  lastdrive[0]=time.monotonic()
  for pub,val in zip(channels,[w,w,b]):pub.publish(Float64(data=float(val)))
 def joint(k,i):
  x=joints.get(k,(0,0,-1))
  return x[i] if time.monotonic()-x[2]<.5 else math.nan
 def wings():return [joint('wing_'+k+'_joint',0) for k in ['port','stbd']]
 def roller():return joint('conveyor_drive_joint',1)
 wait(lambda:target and time.monotonic()-target[2]<1 and 'count' in D and D['count'].data==0 and all(c.get_subscription_count() for c in channels),25,'SEARCH for mock foam target and empty bin')
 print('Mock detection',target[:2])
 def tick():
  a=D['safe']
  if a.heartbeat_lost or a.software_estop or a.hardware_estop or a.manual_active or a.active_faults:raise RuntimeError('Safety interlock')
  drive(.5,2)
 def deployed():
  tick()
  return all(v>.25 for v in wings()) and roller()>.5
 wait(deployed,15,'Checking both wing positions and roller velocity')
 print('Wings rad',wings(),'roller rad/s',roller())
 if time.monotonic()-target[2]>1:raise RuntimeError('Stale target')
 g=NavigationGoal();g.header.frame_id='map';g.type=0;g.tolerance_m=.15;g.speed_m_s=.25
 g.waypoints=[Point(x=target[0],y=target[1])]
 goal.publish(g);sent=True
 wait(lambda:deployed() and D['nav'].state==1 and speed()>.05,15,'APPROACH using mock position')
 wait(lambda:deployed() and D['count'].data==1,50,'COLLECT awaiting measured roller motion and intake crossing')
 print('Bin count 0 -> 1',point())
 goal.publish(NavigationGoal(type=3))
 def stowed():
  drive(0,0)
  return neutral() and all(abs(v)<.15 for v in wings()) and abs(roller())<.1
 wait(stowed,15,'Checking neutral, wing closure and stopped conveyor')
 print('PASS mock collection, count 1, wings',wings(),'roller',roller())
finally:
 if rclpy.ok() and "drive" in globals():drive(0,0)
 if sent and rclpy.ok():
  stop.publish(Bool(data=True));goal.publish(NavigationGoal(type=3));time.sleep(.3)
 for sig in [signal.SIGINT,signal.SIGTERM,signal.SIGKILL]:
  for job in reversed(jobs):
   try:os.killpg(job.pid,sig)
   except ProcessLookupError:pass
  time.sleep(1)
 n.destroy_node();rclpy.try_shutdown()
