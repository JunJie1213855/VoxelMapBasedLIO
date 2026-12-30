#include "pointcloud_fields.hpp"
#include <limits>
#include <algorithm>
#include <thread>
#include "preprocess.h"
#include <cmath>

Preprocess::Preprocess()
        : lidar_type(AVIA), blind(0.01), point_filter_num(1) {
    N_SCANS = 6;
}

Preprocess::~Preprocess() {}

// Avia input
void Preprocess::process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg,
                         PointCloudXYZI::Ptr &pcl_surf_out) {
    avia_handler(msg);
    *pcl_surf_out = pl_surf;
}

// Other input
void Preprocess::process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                         PointCloudXYZI::Ptr &pcl_out) {
    scan_start_time=rclcpp::Time(msg->header.stamp).seconds();scan_end_time=scan_start_time;
    if(lidar_type==ROBOSENSE_AIRY){pl_surf.clear();given_offset_time=false;robosense_airy_handler(msg);*pcl_out=pl_surf;return;}
    switch (lidar_type) {
        case L515:
            l515_handler(msg);
            break;
        case VELO16:
            velodyne_handler(msg);
            break;
        default:
            printf("Error LiDAR Type");
            break;
    }
    *pcl_out = pl_surf;
}

// 无特征提取，把所有点都当作了面特征
void Preprocess::avia_handler(
        const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg) {
    auto t_feature_start = std::chrono::high_resolution_clock::now();
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();
    int plsize = msg->point_num;
    std::vector<bool> is_valid_pt(plsize, false);

    pl_corn.reserve(plsize);
    pl_surf.reserve(plsize);
    pl_full.resize(plsize);

    for (int i = 0; i < N_SCANS; i++) {
        pl_buff[i].clear();
        pl_buff[i].reserve(plsize);
    }
    uint valid_num = 0;

    for (uint i = 1; i < plsize; i++) {
        if ((msg->points[i].line < N_SCANS) &&
            ((msg->points[i].tag & 0x30) == 0x10 ||
             (msg->points[i].tag & 0x30) == 0x00)) {
            if (i % point_filter_num == 0) {
                pl_full[i].x = msg->points[i].x;
                pl_full[i].y = msg->points[i].y;
                pl_full[i].z = msg->points[i].z;
                pl_full[i].intensity = msg->points[i].reflectivity;
                pl_full[i].curvature =
                        msg->points[i].offset_time /
                        float(1000000); // use curvature as time of each laser points

                if (pl_full[i].x * pl_full[i].x + pl_full[i].y * pl_full[i].y +
                    pl_full[i].z + pl_full[i].z < blind * blind) {
                    continue;
                }
                if(isinf(pl_full[i].x) || isinf(pl_full[i].y) || isinf(pl_full[i].z)){
                    continue;
                }

                if ((abs(pl_full[i].x - pl_full[i - 1].x) > 1e-7) ||
                    (abs(pl_full[i].y - pl_full[i - 1].y) > 1e-7) ||
                    (abs(pl_full[i].z - pl_full[i - 1].z) > 1e-7)) {
                    is_valid_pt[i] = true;
                    valid_num++;
                }
            }
        }
    }

    for (uint i = 1; i < plsize; i++) {
        if (is_valid_pt[i]) {
            pl_surf.points.push_back(pl_full[i]);
        }
    }
}

void Preprocess::l515_handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) {
    pl_surf.clear();
    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();
    for (int i = 0; i < plsize; i++) {
        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        if (i % point_filter_num == 0) {
            pl_surf.push_back(added_pt);
        }
    }
}

#define MAX_LINE_NUM 64

void Preprocess::velodyne_handler(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) {
    pl_surf.clear();
    pl_corn.clear();
    pl_full.clear();

    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    int plsize = pl_orig.points.size();

    float startOri = -atan2(pl_orig.points[0].y, pl_orig.points[0].x);
    float endOri = -atan2(pl_orig.points[plsize - 1].y,
                          pl_orig.points[plsize - 1].x) +
                   2 * M_PI;
    //激光间距收束到1pi到3pi
    if (endOri - startOri > 3 * M_PI) {
        endOri -= 2 * M_PI;
    } else if (endOri - startOri < M_PI) {
        endOri += 2 * M_PI;
    }
    //过半记录标志
    bool halfPassed = false;
    for (int i = 0; i < pl_orig.size(); i++) {
        PointType added_pt;
        added_pt.x = pl_orig.points[i].x;
        added_pt.y = pl_orig.points[i].y;
        added_pt.z = pl_orig.points[i].z;
        added_pt.intensity = pl_orig.points[i].intensity;
        float angle = atan(added_pt.z / sqrt(added_pt.x * added_pt.x +
                                             added_pt.y * added_pt.y)) *
                      180 / M_PI;
        int scanID = 0;
        if (angle >= -8.83)
            scanID = int((2 - angle) * 3.0 + 0.5);
        else
            scanID = N_SCANS / 2 + int((-8.83 - angle) * 2.0 + 0.5);

        // use [0 50]  > 50 remove outlies
        if (angle > 2 || angle < -24.33 || scanID > 50 || scanID < 0) {
            continue;
        }
        float ori = -atan2(added_pt.y, added_pt.x);
        //根据扫描线是否旋转过半选择与起始位置还是终止位置进行差值计算，从而进行补偿
        if (!halfPassed) {
            //确保-pi/2 < ori - startOri < 3*pi/2
            if (ori < startOri - M_PI / 2) {
                ori += 2 * M_PI;
            } else if (ori > startOri + M_PI * 3 / 2) {
                ori -= 2 * M_PI;
            }

            if (ori - startOri > M_PI) {
                halfPassed = true;
            }
        }
            //确保-3*pi/2 < ori - endOri < pi/2
        else {
            ori += 2 * M_PI;
            if (ori < endOri - M_PI * 3 / 2) {
                ori += 2 * M_PI;
            } else if (ori > endOri + M_PI / 2) {
                ori -= 2 * M_PI;
            }
        }
        //看看旋转多少了，记录比例relTime
        // float relTime = (ori - startOri) / (endOri - startOri);
        added_pt.curvature = (ori - startOri) / (endOri - startOri) * 100.00;
        pl_surf.push_back(added_pt);
    }
}

void Preprocess::robosense_airy_handler(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) {
  if (msg->width == 0 || msg->height == 0) return;
  try {
    const voxelmap_input::CloudFields fields(*msg);
    const auto &x = fields.require("x"), &y = fields.require("y"), &z = fields.require("z");
    const auto &intensity = fields.require("intensity");
    const auto *ring = fields.find("ring");
    const auto *time = fields.find("timestamp");
    bool absolute = timestamp_is_absolute;
    if (!time) { time = fields.find("time"); absolute = false; }
    const double scales[] = {1.0, 1e-3, 1e-6, 1e-9};
    if (timestamp_unit < 0 || timestamp_unit > 3 || !std::isfinite(scan_rate) || scan_rate <= 0)
      throw std::invalid_argument("invalid RoboSense timestamp unit or scan rate");
    const double scale = scales[timestamp_unit];
    const double header_time = scan_start_time;
    // Like FAST_LIO_ROBOAIRY, missing ring OR time means an XYZI fallback.
    if (!ring) time = nullptr;
    const double window = 2.0 / scan_rate;
    const size_t count = size_t(msg->width)*msg->height;
    double first_time = std::numeric_limits<double>::infinity();
    double last_time = -std::numeric_limits<double>::infinity();
    bool nonzero_time = false;
    const auto valid_ring = [&](size_t i) {
      if (!ring) return true;
      const double line = fields.read(i, *ring);
      return std::isfinite(line) && line >= 0 && line < N_SCANS && std::floor(line) == line;
    };
    double anchor_time = header_time;
    if (time && absolute) {
      for (size_t i=0; i<count; ++i) {
        const double t=fields.read(i,*time)*scale;
        if (valid_ring(i) && std::isfinite(t) && t>0) { anchor_time=t; break; }
      }
    }
    const auto valid_time = [&](double t) {
      return std::isfinite(t) && t >= 0 &&
          (absolute ? std::abs(t-anchor_time) <= window : t <= window);
    };
    if (time) {
      // Use all channels before range filtering/decimation. The driver's header
      // may denote either end of a scan; absolute point times define its start.
      for (size_t i = 0; i < count; ++i) {
        if (!valid_ring(i)) continue;
        const double t = fields.read(i, *time)*scale;
        nonzero_time |= std::isfinite(t) && t != 0;
        if (!valid_time(t)) continue;
        first_time = std::min(first_time, t);
        last_time = std::max(last_time, t);
      }
      if (nonzero_time && !std::isfinite(first_time))
        throw std::invalid_argument("RoboSense point timestamps are invalid; check timestamp_unit and scan_rate");
    }
    const bool timed = time && nonzero_time && std::isfinite(first_time);
    given_offset_time = timed && last_time-first_time > 1e-9;
    if (timed && absolute) scan_start_time = first_time;
    scan_end_time = timed ? (absolute ? last_time : header_time+last_time) : scan_start_time;
    if (!given_offset_time) {
      RCLCPP_WARN_ONCE(rclcpp::get_logger("voxel_map"),
          "RoboSense has no varying point timestamps; using LiDAR-only zero offsets. Enable XYZIRT in the driver for per-point timing.");
    }
    const size_t step = size_t(std::max(1, point_filter_num));
    pl_surf.reserve(count/step+1);
    std::vector<size_t> channel_counts(static_cast<size_t>(N_SCANS),0);
    for (size_t i = 0; i < count; ++i) {
      if (!valid_ring(i)) continue;
      // rs_driver organized Airy data: width=96 channels, height=time columns.
      // Also accept the transposed layout and unorganized per-ring streams.
      size_t sample_index=i;
      if (msg->height>1 && msg->width==static_cast<uint32_t>(N_SCANS)) sample_index=i/msg->width;
      else if (msg->height==static_cast<uint32_t>(N_SCANS)) sample_index=i%msg->width;
      else if (ring) sample_index=channel_counts[static_cast<size_t>(fields.read(i,*ring))]++;
      if (sample_index%step) continue;
      const double px=fields.read(i,x), py=fields.read(i,y), pz=fields.read(i,z);
      const double reflectivity = fields.read(i,intensity);
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) ||
          !std::isfinite(reflectivity) || px*px+py*py+pz*pz <= blind*blind ||
          px*px+py*py+pz*pz >= max_range*max_range) continue;
      double offset_ms = 0;
      if (timed) {
        const double t = fields.read(i,*time)*scale;
        if (!valid_time(t)) continue;
        offset_ms = (t - (absolute ? first_time : 0.0))*1000.0;
      } else if (time && !std::isfinite(fields.read(i,*time))) continue;
      PointType point{};
      point.x=px; point.y=py; point.z=pz; point.intensity=reflectivity;
      point.normal_x=point.normal_y=point.normal_z=0;
      point.curvature=std::max(0.0,offset_ms);
      pl_surf.push_back(point);
    }
    std::stable_sort(pl_surf.begin(),pl_surf.end(),
        [](const PointType &a,const PointType &b) { return a.curvature < b.curvature; });
  } catch (const std::exception &error) {
    pl_surf.clear();
    given_offset_time = false;
    RCLCPP_ERROR_ONCE(rclcpp::get_logger("voxel_map"), "Invalid RoboSense cloud: %s",error.what());
  }
}
