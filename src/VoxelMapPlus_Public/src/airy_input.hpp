#pragma once
#include "preprocess.h"
namespace airy_adapter {
class Input {
 struct Scan {PointCloudXYZI::Ptr cloud;double start,end;};
 std::deque<Scan> scans;
 std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imus;
 double last_cloud=-1,last_imu=-1;
 public:
 double offset=0;
 void cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,Preprocess &pre,bool use_imu) {
  auto output=PointCloudXYZI::Ptr(new PointCloudXYZI);pre.process(msg,output);
  if(output->empty() || (use_imu && !pre.given_offset_time)) return;
  if(pre.scan_start_time<last_cloud){scans.clear();imus.clear();}
  last_cloud=pre.scan_start_time;scans.push_back({output,pre.scan_start_time,pre.scan_end_time});
 }
 void imu(const sensor_msgs::msg::Imu::ConstSharedPtr &input) {
  const auto&a=input->linear_acceleration;const auto&w=input->angular_velocity;
  if(!std::isfinite(a.x)||!std::isfinite(a.y)||!std::isfinite(a.z)||!std::isfinite(w.x)||!std::isfinite(w.y)||!std::isfinite(w.z))return;
  auto msg=std::make_shared<sensor_msgs::msg::Imu>(*input);
  double time=ros2_port::seconds(input->header.stamp)-offset;msg->header.stamp=ros2_port::Time(time);
  if(last_imu>=0 && time<last_imu) imus.clear();
  if(last_imu>=0 && time-last_imu>.05) RCLCPP_WARN(rclcpp::get_logger("airy"),"IMU timestamp gap %.1f ms",(time-last_imu)*1000);
  last_imu=time;imus.push_back(msg);
 }
 bool sync(MeasureGroup &out,bool use_imu) {
  if(scans.empty())return false;
  auto &scan=scans.front();
  if(use_imu && (imus.empty()||last_imu<scan.end-1e-8))return false;
  out.surf_lidar=scan.cloud;out.lidar_beg_time=scan.start;out.lidar_end_time=scan.end;out.imu.clear();
  if(use_imu){while(!imus.empty()&&ros2_port::seconds(imus.front()->header.stamp)<=scan.end){out.imu.push_back(imus.front());imus.pop_front();}if(!imus.empty())out.imu.push_back(imus.front());}
  scans.pop_front();return !use_imu||!out.imu.empty();
 }
};
}
