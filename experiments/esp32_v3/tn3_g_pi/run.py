import argparse,csv,json,math,os,signal,subprocess,time
from pathlib import Path
import serial,rclpy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
root=Path('/trial');stamp=time.strftime('%Y%m%d_%H%M%S');run=root/stamp;run.mkdir();rclpy.init();node=rclpy.create_node('pi_section43')
pubs={k:node.create_publisher(String,'/experiment/'+k,100) for k in ('serial_rx','serial_tx','events')}
scan_at=odom_at=0.;nearest=0.;front=0.;pose=None;odom_w=0.;origin=None
phase='startup';case='startup';phase_start=time.monotonic();kp=ki=0.;cmd_w=cmd_pwm=0.;seq=100;last_send=last_ack=sensor_at=0.;sensor=None;buf=b'';sent=set();cfg=None;ffack=None;ready=False;lastR=None;start=time.monotonic();cases=[];scale=2300 if os.environ.get("PI_AB_CASE","A")=="A" else 2150
odom_out=(run/'odom.csv').open('w');ow=csv.writer(odom_out);ow.writerow(['monotonic','case','phase','stamp_s','x','y','yaw','vx','vy','wz'])
out=(run/'serial.csv').open('w');writer=csv.writer(out,escapechar='\\');writer.writerow(['wall_ns','monotonic','phase_elapsed','case','phase','direction','line','nearest_m','x','y','yaw','odom_wz','cmd_wz','cmd_pwm','kp','ki','scan_age','odom_age'])
def emit(d,line):
 now=time.monotonic();writer.writerow([time.time_ns(),now,now-phase_start,case,phase,d,line,nearest,*(pose or (None,None,None)),odom_w,cmd_w,cmd_pwm,kp,ki,now-scan_at,now-odom_at]);pubs['serial_rx' if d=='RX' else 'serial_tx'].publish(String(data=line))
def event(line):
 node.get_logger().info(line);pubs['events'].publish(String(data=json.dumps({'wall_ns':time.time_ns(),'monotonic':time.monotonic(),'case':case,'phase':phase,'text':line})));emit('EVENT',line)
def on_scan(m):
 global scan_at,nearest,front
 values=[];forward=[]
 for i,d in enumerate(m.ranges):
  if not(math.isfinite(d) and m.range_min<=d<=m.range_max):continue
  a=m.angle_min+i*m.angle_increment;x=.06-d*math.cos(a);y=-d*math.sin(a)
  if abs(x)<=.16 and abs(y)<=.18:continue
  values.append(math.hypot(x,y))
  if x>.16 and abs(y)<.23:forward.append(x)
 front=min(forward) if forward else 0
 nearest=min(values) if len(values)>30 else 0;scan_at=time.monotonic()
def on_odom(m):
 global odom_at,pose,odom_w
 q=m.pose.pose.orientation;pose=(m.pose.pose.position.x,m.pose.pose.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)));odom_at=time.monotonic();odom_w=m.twist.twist.angular.z;ow.writerow([odom_at,case,phase,m.header.stamp.sec+m.header.stamp.nanosec/1e9,*pose,m.twist.twist.linear.x,m.twist.twist.linear.y,odom_w])
sub=node.create_subscription(LaserScan,'/scan',on_scan,qos_profile_sensor_data);osub=node.create_subscription(Odometry,'/odom_lidar',on_odom,qos_profile_sensor_data)
baglog=(run/'bag_record.log').open('w');bag=subprocess.Popen(['ros2','bag','record','-a','--include-hidden-topics','-o',str(run/'bag')],stdin=subprocess.DEVNULL,stdout=baglog,stderr=baglog,start_new_session=True)
s=serial.Serial(port=None,baudrate=230400,timeout=0,write_timeout=.1,exclusive=True);s.dtr=False;s.rts=False;s.port='/dev/esp32';s.open()
raw_out=(run/'serial_rx.bin').open('wb')
def send(mode='V',value=0):
 global seq,last_send,cmd_w,cmd_pwm
 seq+=1;cmd_w=value if mode=='V' else 0;cmd_pwm=value if mode=='F' else 0
 line=('V,%d,0,0,%d'%(seq,round(value*1000))) if mode=='V' else ('F,%d,%d'%(seq,round(value)))
 s.write((line+'\n').encode());sent.add(seq);last_send=time.monotonic();emit('TX',line)
def pump():
 global buf,last_ack,sensor,sensor_at,cfg,ffack,ready,lastR
 for _ in range(6):rclpy.spin_once(node,timeout_sec=0)
 chunk=s.read(16384);raw_out.write(chunk);buf+=chunk
 while b'\n' in buf:
  raw,buf=buf.split(b'\n',1);line=raw.decode(errors='replace').strip().replace('\x00',r'\x00');emit('RX',line)
  f=line.split(',')
  if f[0]=='READY':
   if phase!='startup' and ready:raise RuntimeError('ESP32 reboot')
   ready=True
  elif f[0]=='S':sensor={'flags':int(f[2]),'wz':int(f[3])/1000,'bus_mv':int(f[5]),'fault':int(f[11])};sensor_at=time.monotonic()
  elif f[0]=='T' and int(f[2]) in sent:last_ack=time.monotonic()
  elif f[0]=='FF':ffack=int(f[1])
  elif f[0]=='CFG':cfg=(int(f[1]),int(f[2]))
  elif f[0]=='R':lastR=f
  elif f[0]=='ERROR':raise RuntimeError(line)
 time.sleep(.002)
def rel(p):
 dx=p[0]-origin[0];dy=p[1]-origin[1];c=math.cos(origin[2]);ss=math.sin(origin[2]);return (c*dx+ss*dy,-ss*dx+c*dy)
def health(moving=False):
 now=time.monotonic()
 if sensor is None or now-sensor_at>.25 or sensor['flags']!=7 or sensor['fault']:raise RuntimeError('Sensor invalid/stale: '+str(sensor))
 if now-last_ack>.3:raise RuntimeError('ACK stale')
 if now-scan_at>.35 or now-odom_at>.4 or pose is None:raise RuntimeError('Scan/odom stale')
 if bag.poll() is not None:raise RuntimeError('Bag recorder exited')
 if moving:
  if front<.47:raise RuntimeError('Forward obstacle at %.3fm'%front)
  if nearest<.35:raise RuntimeError('Obstacle clearance %.3fm'%nearest)
  if abs(sensor['wz'])>1.6:raise RuntimeError('Angular rate exceeds 1.6rad/s')
  if origin is not None and math.hypot(pose[0]-origin[0],pose[1]-origin[1])>1.1:raise RuntimeError('Travel exceeds 1.1m')

def hold(name,duration,mode='V',value=0,distance=None):
 global phase,phase_start
 phase=name;phase_start=time.monotonic();initial=pose;event('phase_start')
 while time.monotonic()-phase_start<duration:
  pump();health(bool(value))
  if distance and initial and math.hypot(pose[0]-initial[0],pose[1]-initial[1])>=distance:break
  if time.monotonic()-last_send>=.05:send(mode,value)
 return time.monotonic()-phase_start
status='ok';error=None
try:
 while time.monotonic()-start<15:
  pump()
  if time.monotonic()-last_send>=.05:send()
  if ready and sensor and sensor['flags']==7 and last_ack and pose and time.monotonic()-start>4:break
 health();origin=pose
 if nearest<.5:raise RuntimeError('Initial clearance <0.5m')
 if front<1.7:raise RuntimeError('Need clear corridor, forward clearance %.3fm'%front)
 event('preflight '+json.dumps({'nearest':nearest,'forward_clearance_m':front,'sensor':sensor,'origin':origin,'serial_baud':230400}))
 if os.environ.get('PI43_PREFLIGHT_ONLY')=='1':raise SystemExit(0)
 name=os.environ.get('TN3_RUN','GPI1');scale=2150
 for name,p,i,mode,value,duration,distance in [(name,1.2,1.5,'F',50,3.0,None)]:
  case=name;kp=p;ki=i;hold('pre_stop',3)
  ffack=None;line='M,%d'%scale;s.write((line+'\n').encode());emit('TX',line);deadline=time.monotonic()+1
  while ffack is None and time.monotonic()<deadline:pump()
  if ffack!=scale:raise RuntimeError('Missing FF ACK')
  cfg=None;line='C,%d,%d'%(round(kp*1000),round(ki*1000));s.write((line+'\n').encode());emit('TX',line);deadline=time.monotonic()+1
  while cfg is None and time.monotonic()<deadline:pump()
  if cfg!=(round(kp*1000),round(ki*1000)):raise RuntimeError('Missing configuration ACK')
  before=pose;begin=time.monotonic();elapsed=hold('step',duration,mode,value,distance);send();after=pose;stop_time=time.monotonic();hold('post_stop',5)
  item={'name':name,'kp':kp,'ki':ki,'mode':mode,'setpoint':value,'duration_s':elapsed,'step_start_monotonic':begin,'stop_monotonic':stop_time,'pose_start':before,'pose_step_end':after,'pose_after_stop':pose,'settled_yaw_delta':math.remainder(pose[2]-before[2],2*math.pi),'center_displacement_m':math.hypot(pose[0]-before[0],pose[1]-before[1])};cases.append(item);event('case_finished '+json.dumps(item));out.flush()
except Exception as e:status='aborted';error=str(e);event('ABORT '+error)
finally:
 phase='final_stop'
 for _ in range(8):
  try:send();time.sleep(.025)
  except Exception:pass
 s.close();raw_out.close();out.flush();out.close();odom_out.close()
 try:os.killpg(bag.pid,signal.SIGINT);bag.wait(timeout=15)
 except Exception:bag.terminate();bag.wait(timeout=5)
 baglog.close();(run/'summary.json').write_text(json.dumps({'status':status,'error':error,'origin':origin,'cases':cases,'ramp_pwm_per_s':500,'correction_limit_radps':.1,'pwm_limit':160,'yaw_feedforward_multiplier':scale/1000,'gyro_feedback_lowpass_tau_s':.080,'raw_wz_in_Y_field':10,'experiment':'TN3 G+PI','travel_guard_m':1.1,'pose_average_window_s':2},indent=2));print('RESULT',run,status,error,flush=True);node.destroy_node();rclpy.shutdown()
if status!='ok':raise SystemExit(1)
