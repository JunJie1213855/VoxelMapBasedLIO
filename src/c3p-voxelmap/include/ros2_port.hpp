#pragma once
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <sensor_msgs/msg/imu.hpp>
#include <cmath>
#include <cassert>
#include <deque>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <std_srvs/srv/empty.hpp>
#include <type_traits>
#include <algorithm>
namespace ros2_port {
inline bool airy_mode=false;
inline Eigen::Matrix3d airy_rotation=Eigen::Matrix3d::Identity();
inline Eigen::Vector3d airy_translation=Eigen::Vector3d::Zero();
inline rclcpp::Node::SharedPtr node;
inline std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
inline void init(int argc,char **argv,const std::string &name,int=0) {rclcpp::init(argc,argv);node=std::make_shared<rclcpp::Node>(name);executor=std::make_shared<rclcpp::executors::SingleThreadedExecutor>();executor->add_node(node);}
namespace init_options {constexpr int NoSigintHandler=0;}
inline bool ok(){return rclcpp::ok();}
inline void spinOnce(){executor->spin_some();}
inline void spin(){executor->spin();}
inline void shutdown(){rclcpp::shutdown();}
using Rate=rclcpp::WallRate;
struct Time: builtin_interfaces::msg::Time {
 Time()=default;Time(const builtin_interfaces::msg::Time &t){sec=t.sec;nanosec=t.nanosec;}
 explicit Time(double t){fromSec(t);}
 Time &fromSec(double t){auto v=static_cast<builtin_interfaces::msg::Time>(rclcpp::Time(static_cast<int64_t>(std::llround(t*1e9))));sec=v.sec;nanosec=v.nanosec;return *this;}
 double toSec()const{return sec+nanosec*1e-9;}
 static Time now(){return Time(node?static_cast<builtin_interfaces::msg::Time>(node->now()):static_cast<builtin_interfaces::msg::Time>(rclcpp::Clock().now()));}
};
inline double seconds(const builtin_interfaces::msg::Time &t){return rclcpp::Time(t).seconds();}
struct Duration: builtin_interfaces::msg::Duration {void sleep()const{rclcpp::sleep_for(std::chrono::nanoseconds(static_cast<int64_t>(sec)*1000000000+nanosec));}Duration()=default;explicit Duration(double t){sec=static_cast<int32_t>(t);nanosec=static_cast<uint32_t>((t-sec)*1e9);}};
struct Publisher {
 std::shared_ptr<void> handle;
 template<class T>void publish(const T &message)const{if(handle)std::static_pointer_cast<rclcpp::Publisher<T>>(handle)->publish(message);}
 explicit operator bool()const{return bool(handle);}
};
struct Subscriber {std::shared_ptr<void> handle;};
using ServiceServer=rclcpp::Service<std_srvs::srv::Empty>::SharedPtr;
struct NodeHandle {
 NodeHandle(const std::string & = ""){}
 template<class T>void param(std::string key,T &value,const T &fallback){
 std::replace(key.begin(),key.end(),'/','.');
 if constexpr(std::is_same_v<T,std::vector<int>>){std::vector<int64_t> d(fallback.begin(),fallback.end());auto v=node->has_parameter(key)?node->get_parameter(key).as_integer_array():node->declare_parameter(key,d);value.assign(v.begin(),v.end());}
 else if constexpr(std::is_same_v<T,float>){value=node->has_parameter(key)?node->get_parameter(key).as_double():node->declare_parameter<double>(key,fallback);}
 else {value=node->has_parameter(key)?node->get_parameter(key).get_value<T>():node->declare_parameter<T>(key,fallback);}}
 template<class T>bool getParam(const std::string &key,T &value){param(key,value,T{});return true;}
 template<class T>Publisher advertise(const std::string &topic,int depth,bool=false){return {node->create_publisher<T>(topic,rclcpp::QoS(std::max(1,std::min(depth,100))))};}
 template<class T>Subscriber subscribe(const std::string &topic,int,void(*callback)(const std::shared_ptr<const T>&)){return {node->create_subscription<T>(topic,rclcpp::SensorDataQoS().keep_last(std::is_same_v<T,sensor_msgs::msg::Imu>?4000:100),callback)};}
 template<class F>ServiceServer advertiseService(const std::string &name,F callback){return node->create_service<std_srvs::srv::Empty>(name,[callback](const std::shared_ptr<std_srvs::srv::Empty::Request> req,std::shared_ptr<std_srvs::srv::Empty::Response> res){callback(*req,*res);});}
};
}
namespace ros2_tf {
using Quaternion=tf2::Quaternion;using Vector3=tf2::Vector3;using Transform=tf2::Transform;
inline geometry_msgs::msg::Quaternion createQuaternionMsgFromRollPitchYaw(double r,double p,double y){tf2::Quaternion q;q.setRPY(r,p,y);geometry_msgs::msg::Quaternion m;m.x=q.x();m.y=q.y();m.z=q.z();m.w=q.w();return m;}
struct StampedTransform:geometry_msgs::msg::TransformStamped{
 StampedTransform(const tf2::Transform&t,const builtin_interfaces::msg::Time&stamp,const std::string&parent,const std::string&child){header.stamp=stamp;header.frame_id=parent;child_frame_id=child;transform.translation.x=t.getOrigin().x();transform.translation.y=t.getOrigin().y();transform.translation.z=t.getOrigin().z();auto q=t.getRotation();transform.rotation.x=q.x();transform.rotation.y=q.y();transform.rotation.z=q.z();transform.rotation.w=q.w();}
};
struct TransformBroadcaster {tf2_ros::TransformBroadcaster broadcaster{ros2_port::node};void sendTransform(const geometry_msgs::msg::TransformStamped &t){broadcaster.sendTransform(t);}};
}
#define ROS_INFO(...) RCLCPP_INFO(rclcpp::get_logger("mapping"),__VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(rclcpp::get_logger("mapping"),__VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(rclcpp::get_logger("mapping"),__VA_ARGS__)
#define ROS_DEBUG(...) RCLCPP_DEBUG(rclcpp::get_logger("mapping"),__VA_ARGS__)
#define ROS_INFO_STREAM(x) RCLCPP_INFO_STREAM(rclcpp::get_logger("mapping"),x)
#define ROS_WARN_STREAM(x) RCLCPP_WARN_STREAM(rclcpp::get_logger("mapping"),x)
#define ROS_ERROR_STREAM(x) RCLCPP_ERROR_STREAM(rclcpp::get_logger("mapping"),x)

#ifndef ROS_ASSERT
#define ROS_ASSERT(x) assert(x)
#endif
