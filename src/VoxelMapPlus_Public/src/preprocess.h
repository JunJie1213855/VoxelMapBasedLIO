#pragma once
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include "ros2_port.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>

using namespace std;

typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;

enum LID_TYPE { ROBOSENSE_AIRY = 6,
    AVIA = 1, VELO16, L515
}; //{1, 2, 3}

namespace velodyne_ros {
    struct EIGEN_ALIGN16 Point {
        PCL_ADD_POINT4D;
        float intensity;
        float time;
        uint16_t ring;

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };
} // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(
                                          float, intensity,
                                          intensity)(float, time, time)(uint16_t,
                                                                        ring, ring))

class Preprocess {
public:
    Preprocess();

    ~Preprocess();

    void process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, PointCloudXYZI::Ptr &pcl_surf_out);

    void process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, PointCloudXYZI::Ptr &pcl_out);

    PointCloudXYZI pl_full, pl_corn, pl_surf;
    PointCloudXYZI pl_buff[128]; //maximum 128 line lidar
    int lidar_type, point_filter_num, N_SCANS;;
    double blind;
    double scan_start_time=0,scan_end_time=0,max_range=150,scan_rate=10;
    int timestamp_unit=0;bool timestamp_is_absolute=true,given_offset_time=false;
    ros2_port::Publisher pub_full, pub_surf, pub_corn;

public:
 void robosense_airy_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
private:
    void avia_handler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg);

    void l515_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);

    void velodyne_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
};
