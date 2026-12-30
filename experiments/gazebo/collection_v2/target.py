import re,math
def positions(lines):
 name=None
 for line in lines:
  s=line.strip()
  if s=='pose {':name=None
  if s.startswith('name:'):name=s.split(':',1)[1].strip(' "')
  if s=='position {' and name and name.split('::')[-1]=='debris_foam_03':
   xyz={}
   for line in lines:
    if line.strip()=='}':break
    k,_,v=line.strip().partition(':')
    if k in ('x','y','z'):xyz[k]=float(v)
   if 'x' in xyz and all(map(math.isfinite,xyz.values())):
    yield xyz['x'],xyz.get('y',0.),xyz.get('z',0.)
   name=None
if __name__=='__main__':
 import subprocess,rclpy,time
 from geometry_msgs.msg import Point
 rclpy.init()
 n=rclpy.create_node('foam_mock')
 pub=n.create_publisher(Point,'/riva/mock/foam',10)
 import threading
 def fallback():
  while rclpy.ok():
   time.sleep(.25)
   if time.monotonic()-last<.4:continue
   try:
    raw=subprocess.check_output(["gz","model","-m","debris_foam_03","-p"],timeout=3,text=True)
    xyz=re.search(r"(?m)^\s*\[([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\]",raw)
    if xyz:
     x,y,z=map(float,xyz.groups());pub.publish(Point(x=x,y=y,z=z))
   except subprocess.SubprocessError:pass
 last=0.
 threading.Thread(target=fallback,daemon=True).start()
 proc=subprocess.Popen(['gz','topic','-e','-t','/world/pond/pose/info'],stdout=subprocess.PIPE,text=True)
 last=0.
 for x,y,z in positions(proc.stdout):
  if time.monotonic()-last<.04:continue
  if last==0:print('Found foam',x,y,z,flush=True)
  last=time.monotonic()
  pub.publish(Point(x=x,y=y,z=z))
