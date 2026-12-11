#!/usr/bin/env python3
"""ROS2 sidecar: receive original tracker poses, independent of motor control."""
import argparse,collections,datetime,json,math,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,TwistStamped,AccelStamped

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);ap.add_argument('--tracker',default='go2_2');ap.add_argument('--server',default='192.168.1.60');ap.add_argument('--port',default='3883');ap.add_argument('--duration',type=float,default=0);ap.add_argument('--no-launch',action='store_true');a=ap.parse_args()
 a.output.mkdir(parents=True,exist_ok=True);topic='/vrpn_mocap/'+a.tracker+'/pose';counts=collections.Counter();last_valid=None;last_pose=None;last_frame=None;gaps=[];invalid=0;owned=None;stop=False;io_ok=True;latest_valid_pose=None
 def finish(*_):
  nonlocal stop
  stop=True
 signal.signal(signal.SIGINT,finish);signal.signal(signal.SIGTERM,finish)
 rclpy.init(args=[]);signal.signal(signal.SIGINT,finish);signal.signal(signal.SIGTERM,finish);node=rclpy.create_node('go2_mocap_recorder_'+str(os.getpid()));qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
 stream=(a.output/'mocap.jsonl').open('w',buffering=65536);launch_log=(a.output/'client.log').open('w');created=time.monotonic();last_flush=created
 meta={'tracker':a.tracker,'pose_topic':topic,'server':a.server,'port':a.port,'started_at':datetime.datetime.now().astimezone().isoformat(),'receive_clock':str(time.get_clock_info('monotonic')),'ros_domain_id':os.getenv('ROS_DOMAIN_ID','0'),'rmw_implementation':os.getenv('RMW_IMPLEMENTATION','ROS2 default'),'quaternion_order':'wxyz','position_units':'m (raw VRPN tracker coordinates)','frame_note':'Raw tracker/world axes and rigid-body origin; not calibrated to Go2 IMU/base frame.','stamp_note':'Header timestamps preserved exactly. vrpn_mocap defaults use_vrpn_timestamps=false, so headers normally reflect client ROS time rather than camera exposure/server time. Receive monotonic_s shares the host CLOCK_MONOTONIC basis with controller telemetry.'}
 (a.output/'metadata.json').write_text(json.dumps(meta,indent=2)+'\n')
 config=Path.home()/'Projects/Locomotion/ros2_ws/src/vrpn_mocap/config/client.yaml'
 if config.exists():(a.output/'client_config_reference.yaml').write_text(config.read_text())
 def callback(kind,msg):
  nonlocal last_valid,last_pose,last_frame,invalid,io_ok,latest_valid_pose
  t=time.monotonic();row={'type':'mocap_'+kind,'monotonic_s':t,'unix_s':time.time(),'ros_receive_ns':node.get_clock().now().nanoseconds,'stamp_sec':msg.header.stamp.sec,'stamp_nanosec':msg.header.stamp.nanosec,'frame_id':msg.header.frame_id,'tracker':a.tracker}
  if kind=='pose':
   p=msg.pose.position;q=msg.pose.orientation;values=[p.x,p.y,p.z,q.w,q.x,q.y,q.z];norm=sum(x*x for x in values[3:]);valid=all(math.isfinite(x) for x in values) and abs(norm-1)<.1
   row.update(position_xyz=values[:3],quaternion_wxyz=values[3:],valid_pose=valid)
   if last_pose is not None:gaps.append(t-last_pose)
   last_pose=t;last_frame=msg.header.frame_id
   if valid:
    last_valid=t;latest_valid_pose=dict(row)
   else:invalid+=1
  else:
   v=msg.twist if kind=='twist' else msg.accel
   row.update(linear_xyz=[v.linear.x,v.linear.y,v.linear.z],angular_xyz=[v.angular.x,v.angular.y,v.angular.z])
  for k,v in row.items():
   if isinstance(v,list):row[k]=[x if math.isfinite(x) else None for x in v]
  try:stream.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n');counts[kind]+=1
  except OSError:io_ok=False;stop_recording()
 def stop_recording():
  nonlocal stop
  stop=True
 subscriptions=[node.create_subscription(cls,'/vrpn_mocap/'+a.tracker+'/'+kind,lambda msg,k=kind:callback(k,msg),qos) for kind,cls in [('pose',PoseStamped),('twist',TwistStamped),('accel',AccelStamped)]]
 def status(final=False):
  now=time.monotonic();data={'latest_valid_pose':latest_valid_pose,'pose_count':counts['pose'],'counts':dict(counts),'last_valid_monotonic_s':last_valid,'last_pose_monotonic_s':last_pose,'last_frame_id':last_frame,'invalid_poses':invalid,'io_ok':io_ok,'updated_monotonic_s':now,'finished':final,'client_owned':owned is not None,'max_receive_gap_s':max(gaps,default=0),'pose_receive_rate_hz':(len(gaps)/sum(gaps)) if gaps and sum(gaps)>0 else None}
  tmp=a.output/'status.tmp';tmp.write_text(json.dumps(data,indent=2)+'\n');tmp.replace(a.output/'status.json')
 try:
  while not stop and rclpy.ok():
   rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
   if now-created>1 and not a.no_launch and owned is None and node.count_publishers(topic)==0:
    owned=subprocess.Popen(['ros2','launch','vrpn_mocap','client.launch.yaml','server:='+a.server,'port:='+a.port],stdout=launch_log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True);meta['owned_client_pid']=owned.pid;(a.output/'metadata.json').write_text(json.dumps(meta,indent=2)+'\n')
   if now-last_flush>.05:stream.flush();status();last_flush=now
   if a.duration and now-created>=a.duration:break
 finally:
  if owned is not None and owned.poll() is None:
   owned.send_signal(signal.SIGINT)
   try:owned.wait(timeout=5)
   except subprocess.TimeoutExpired:os.killpg(owned.pid,signal.SIGTERM);owned.wait(timeout=5)
  stream.flush();stream.close();status(True);launch_log.close();node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
