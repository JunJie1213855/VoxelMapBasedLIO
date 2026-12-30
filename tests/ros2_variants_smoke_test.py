#!/usr/bin/env python3
"""Headless ROS2 pipeline checks for the three separately preserved voxel variants."""
import os, math, signal, subprocess, tempfile, time, sys
from pathlib import Path
os.environ['ROS_DOMAIN_ID']='98'
os.environ['RMW_IMPLEMENTATION']='rmw_cyclonedds_cpp'
os.environ.pop('ROS_LOCALHOST_ONLY',None)
import rclpy,yaml
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import PointCloud2,PointField,Imu
from livox_ros_driver2.msg import CustomMsg,CustomPoint
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Empty
rclpy.init();node=rclpy.create_node('variants_smoke')
try:
 for package,sensor in [('c3p_voxelmap','velodyne'),('rvoxelmap','kitti'),('voxel_map_plus','velodyne')]:
  if len(sys.argv)>1 and package not in sys.argv[1:]:continue
  share=Path(get_package_share_directory(package));params=yaml.safe_load((share/'config'/f'{sensor}.yaml').read_text());v=params['/**']['ros__parameters']
  v['common']['lid_topic']='/port_test/points';v['common']['imu_topic']='/port_test/imu';v['imu']['imu_en']=(package=='voxel_map_plus')
  v['preprocess']['lidar_type']=1 if package=='voxel_map_plus' else 2;v['preprocess']['calib_laser']=False;v['preprocess']['blind']=.1
  v['mapping']['down_sample_size']=.1;v['mapping']['voxel_size']=2.
  v['visualization']['pub_point_cloud']=True
  for key in list(v):
   if key.startswith('save_') or key.startswith('pub_all_'):v[key]=False
  v.setdefault('Result',{})['write_kitti_log']=False
  odom=[];clouds=[]
  sub=node.create_subscription(Odometry,'/aft_mapped_to_init',odom.append,100)
  cloud_topic='/cloud_registered_surf' if package=='voxel_map_plus' else '/cloud_registered'
  cloud_sub=node.create_subscription(PointCloud2,cloud_topic,lambda m:clouds.append(m.width*m.height),qos_profile_sensor_data)
  pub=node.create_publisher(CustomMsg if package=='voxel_map_plus' else PointCloud2,'/port_test/points',qos_profile_sensor_data)
  imu_pub=node.create_publisher(Imu,'/port_test/imu',qos_profile_sensor_data)
  clock=node.create_publisher(Clock,'/clock',10)
  fields=[PointField(name=n,offset=o,datatype=d,count=1) for n,o,d in [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('ring',16,4),('time',18,7)]]
  points=[]
  for i in range(8):
   for j in range(8):
    jitter=.001*math.sin(i*7+j)
    points.extend([(4.1+i*.4,-.9+j*.3,-1.1+jitter,30.,i%16,.01), (7.1+jitter,-.9+j*.3,-.2-i*.4,30.,i%16,.02),(4.1+j*.3,3.1+jitter,-.2-i*.4,30.,i%16,.03)])
  with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml') as config, open('/tmp/'+package+'_ros2_smoke.log','w') as log:
   yaml.safe_dump(params,config);config.flush()
   proc=subprocess.Popen(['ros2','launch',package,f'mapping_{sensor}.launch.py','rviz:=false','use_sim_time:=true','params_file:='+config.name],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   try:
    deadline=time.monotonic()+15
    while pub.get_subscription_count()==0 and time.monotonic()<deadline:
     rclpy.spin_once(node,timeout_sec=.05)
    assert pub.get_subscription_count()>0,package+' did not subscribe'
    for frame in range(45):
     stamp=Time(sec=1000+frame//10,nanosec=(frame%10)*100000000)
     clock.publish(Clock(clock=stamp))
     if package=='voxel_map_plus':
      for k in range(20):
       ns=round((1000+frame*.1+k*.005)*1e9);im=Imu(header=Header(stamp=Time(sec=ns//1000000000,nanosec=ns%1000000000)))
       im.linear_acceleration.z=9.81;imu_pub.publish(im)
      cloud=CustomMsg(header=Header(stamp=stamp,frame_id='lidar'),point_num=len(points))
      for i,p in enumerate(points):
       point=CustomPoint();point.x=p[0];point.y=p[1];point.z=p[2];point.reflectivity=30;point.line=i%6;point.tag=0x10;point.offset_time=round(i*.09/(len(points)-1)*1e9);cloud.points.append(point)
      pub.publish(cloud)
     else:pub.publish(point_cloud2.create_cloud(Header(stamp=stamp,frame_id='lidar'),fields,points))
     deadline=time.monotonic()+.12
     while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
    deadline=time.monotonic()+5
    while (len(odom)<3 or not clouds) and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
    assert len(odom)>=3 and clouds,(package,len(odom),len(clouds))
    for m in odom:
     p=m.pose.pose.position;q=m.pose.pose.orientation
     assert all(math.isfinite(x) for x in [p.x,p.y,p.z,q.x,q.y,q.z,q.w]),package+' nonfinite pose'
    if package=='rvoxelmap':
     service=node.create_client(Empty,'/publish_all');assert service.wait_for_service(timeout_sec=3)
     future=service.call_async(Empty.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=5);assert future.done();node.destroy_client(service)
    print(package,'PASS',len(odom),'odometry,',len(clouds),'cloud messages',flush=True)
   finally:
    if proc.poll() is None:
     proc.send_signal(signal.SIGINT)
     try:proc.wait(timeout=5)
     except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
  node.destroy_subscription(sub);node.destroy_subscription(cloud_sub);node.destroy_publisher(pub);node.destroy_publisher(clock);node.destroy_publisher(imu_pub)
finally:
 node.destroy_node();rclpy.shutdown()
