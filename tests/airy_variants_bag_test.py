#!/usr/bin/env python3
"""Replay a local Airy bag independently against each voxel-map estimator."""
import argparse,os,subprocess,sys,time,signal,json,math
from pathlib import Path
parser=argparse.ArgumentParser();parser.add_argument('--bag',default='/mnt/d/dataset/SLAM/robosense/mapping_v2');parser.add_argument('--duration',type=float,default=30);parser.add_argument('--rate',type=float,default=1);parser.add_argument('--check-planes',action='store_true');parser.add_argument('--package',choices=['c3p_voxelmap','rvoxelmap','voxel_map_plus']);parser.add_argument('--output',default='/tmp/airy_variants_validation');args=parser.parse_args()
if not args.package:
 for pkg in ['c3p_voxelmap','rvoxelmap','voxel_map_plus']:
  subprocess.run([sys.executable,__file__,'--package',pkg,'--bag',args.bag,'--duration',str(args.duration),'--rate',str(args.rate),'--output',args.output]+(['--check-planes'] if args.check_planes and pkg=='rvoxelmap' else []),check=True)
 sys.exit(0)
os.environ['ROS_DOMAIN_ID']=str(101+['c3p_voxelmap','rvoxelmap','voxel_map_plus'].index(args.package));os.environ['RMW_IMPLEMENTATION']='rmw_cyclonedds_cpp';os.environ.pop('ROS_LOCALHOST_ONLY',None)
import rclpy,rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray
from rclpy.qos import qos_profile_sensor_data
reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=args.bag,storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''));reader.set_filter(rosbag2_py.StorageFilter(topics=['/rslidar_points']));_,raw,_=reader.read_next();first=deserialize_message(raw,PointCloud2);first_time=first.header.stamp.sec+first.header.stamp.nanosec*1e-9
out=Path(args.output);out.mkdir(parents=True,exist_ok=True);(out/'first_cloud.cdr').write_bytes(raw);del reader
rclpy.init();node=rclpy.create_node('airy_variant_bag_test');poses=[];clouds=[];planes=[]
def plane_callback(message):
 visible=[m for m in message.markers if m.action==m.ADD and m.color.a>0]
 for marker in visible:
  q=marker.pose.orientation;p=marker.pose.position
  assert all(math.isfinite(x) for x in [p.x,p.y,p.z,q.x,q.y,q.z,q.w,marker.scale.x,marker.scale.y,marker.scale.z])
  assert abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<1e-5
  assert min(marker.scale.x,marker.scale.y,marker.scale.z)>0
 assert len(visible)<=5000
 planes.append(len(visible))
if args.check_planes:node.create_subscription(MarkerArray,"/planes",plane_callback,qos_profile_sensor_data)
node.create_subscription(Odometry,'/aft_mapped_to_init',poses.append,1000)
topic='/cloud_registered_surf' if args.package=='voxel_map_plus' else '/cloud_registered'
node.create_subscription(PointCloud2,topic,lambda m:clouds.append(m.width*m.height),qos_profile_sensor_data)
processes=[];handles=[]
try:
 for name,cmd in [('node',['ros2','launch',args.package,'mapping_robosenseairy.launch.py','rviz:=false','use_sim_time:=true']),('bag',['ros2','bag','play',args.bag,'--clock','--rate',str(args.rate),'--delay','3','--read-ahead-queue-size','200','--disable-keyboard-controls','--topics','/rslidar_points','/rslidar_imu_data'])]:
  handle=(out/(args.package+'_'+name+'.log')).open('w');handles.append(handle);processes.append(subprocess.Popen(cmd,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True))
  if name=='node':time.sleep(2)
 deadline=time.monotonic()+max(90,args.duration/args.rate*3)
 while time.monotonic()<deadline:
  rclpy.spin_once(node,timeout_sec=.02)
  if poses and poses[-1].header.stamp.sec+poses[-1].header.stamp.nanosec*1e-9>=first_time+args.duration:break
  if processes[0].poll() is not None:raise RuntimeError('launch exited')
 assert poses and clouds,(args.package,len(poses),len(clouds))
 if args.check_planes:
  assert planes and max(planes)>0,'No visible planes'
  # Late RViz connection must receive a cached snapshot after bag input stops.
  bag=processes[-1];os.killpg(bag.pid,signal.SIGINT)
  try:bag.wait(timeout=5)
  except subprocess.TimeoutExpired:os.killpg(bag.pid,signal.SIGKILL);bag.wait()
  late=[];sub=node.create_subscription(MarkerArray,'/planes',late.append,qos_profile_sensor_data)
  deadline=time.monotonic()+4
  while not late and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
  assert late,'No snapshot for late subscriber';node.destroy_subscription(sub)
 elapsed=poses[-1].header.stamp.sec+poses[-1].header.stamp.nanosec*1e-9-first_time
 assert elapsed>=args.duration-.2,elapsed
 norms=[];positions=[]
 for msg in poses:
  p=msg.pose.pose.position;q=msg.pose.pose.orientation;v=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
  assert all(math.isfinite(x) for x in v),'nonfinite pose'
  assert abs(sum(x*x for x in v[3:])-1)<1e-3,'nonunit orientation'
  norms.append(math.sqrt(p.x*p.x+p.y*p.y+p.z*p.z));positions.append([p.x,p.y,p.z])
 jumps=[math.dist(a,b) for a,b in zip(positions,positions[1:])]
 assert max(norms)<1000 and max(jumps,default=0)<5,'implausible trajectory jump'
 result={'package':args.package,'bag':args.bag,'processed_seconds':elapsed,'odometry_messages':len(poses),'cloud_messages':len(clouds),'max_cloud_points':max(clouds),'plane_messages':len(planes),'max_visible_planes':max(planes,default=0),'max_position_norm':max(norms),'max_step_m':max(jumps,default=0),'last_position':positions[-1]}
 print(json.dumps(result),flush=True);(out/(args.package+'.json')).write_text(json.dumps(result,indent=2))
finally:
 for proc in reversed(processes):
  if proc.poll() is None:
   os.killpg(proc.pid,signal.SIGINT)
   try:proc.wait(timeout=5)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
 for handle in handles:handle.close()
 node.destroy_node();rclpy.shutdown()
