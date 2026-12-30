#!/usr/bin/env python3
import os,subprocess,signal,time,tempfile
from pathlib import Path
os.environ['ROS_DOMAIN_ID']='99';os.environ['RMW_IMPLEMENTATION']='rmw_cyclonedds_cpp';os.environ.pop('ROS_LOCALHOST_ONLY',None)
import rclpy
from rcl_interfaces.srv import GetParameters
from ament_index_python.packages import get_package_share_directory
rclpy.init();node=rclpy.create_node('variant_launch_checks')
try:
 for package,name in [('c3p_voxelmap','c3p_voxelmap'),('rvoxelmap','voxel_mapping_odom'),('voxel_map_plus','voxel_mapping_plus_odom')]:
  share=Path(get_package_share_directory(package))
  for launch in sorted((share/'launch').glob('mapping_*.launch.py')):
   if not launch.is_file():continue
   with tempfile.TemporaryFile(mode='w+') as log:
    proc=subprocess.Popen(['ros2','launch',package,launch.name,'rviz:=false','use_sim_time:=true'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    client=node.create_client(GetParameters,'/'+name+'/get_parameters')
    try:
     assert client.wait_for_service(timeout_sec=10),package+' no parameter service'
     request=GetParameters.Request(names=['use_sim_time','common.lid_topic']);future=client.call_async(request)
     rclpy.spin_until_future_complete(node,future,timeout_sec=10)
     assert future.done() and future.result().values[0].bool_value and future.result().values[1].string_value,(package,launch.name)
     assert proc.poll() is None
     print(package,launch.name,'PASS',flush=True)
    except Exception:
     log.seek(0);print(log.read()[-6000:],flush=True);raise
    finally:
     node.destroy_client(client)
     if proc.poll() is None:
      proc.send_signal(signal.SIGINT)
      try:proc.wait(timeout=5)
      except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
finally:node.destroy_node();rclpy.shutdown()
