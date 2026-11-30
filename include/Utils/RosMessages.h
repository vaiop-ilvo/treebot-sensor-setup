#pragma once

// Conversions to ROS 2 messages, shared by the rosbag recording (BagWriter) and the live topics (RosPublisher).
// Only with ROS 2 (WITH_ROSBAG).
#ifdef WITH_ROSBAG

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include <Eigen/Geometry>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <Lidar/QtPoint.h>

#include <Utils/GroundPlane.h>
#include <Utils/MetaData.hpp>
#include <Utils/OccupancyMap.h>

namespace rosmsg {
    inline constexpr const char* LIDAR_FRAME = "lidar";
    inline constexpr const char* GROUND_FRAME = "ground";

    inline builtin_interfaces::msg::Time toStamp(uint64_t us)
    {
        builtin_interfaces::msg::Time t;
        t.sec = static_cast<int32_t>(us / 1000000);
        t.nanosec = static_cast<uint32_t>((us % 1000000) * 1000);
        return t;
    }

    inline geometry_msgs::msg::Quaternion toQuaternion(const Eigen::Quaterniond& q)
    {
        geometry_msgs::msg::Quaternion m;
        m.x = q.x();
        m.y = q.y();
        m.z = q.z();
        m.w = q.w();
        return m;
    }

    // ground -> lidar: the rows of the rotation are the ground axes (forward, left, up) in the lidar frame
    inline geometry_msgs::msg::TransformStamped groundTransform(uint64_t stampUs, const GroundPlane& plane)
    {
        Eigen::Vector3d up = plane.normal.cast<double>().normalized();
        Eigen::Vector3d forward = Eigen::Vector3d::UnitX() - up.x() * up;
        if (forward.norm() < 1e-3) {
            forward = Eigen::Vector3d::UnitY() - up.y() * up;
        }
        forward.normalize();
        const Eigen::Vector3d left = up.cross(forward);
        Eigen::Matrix3d groundFromLidar;
        groundFromLidar << forward.transpose(), left.transpose(), up.transpose();

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = toStamp(stampUs);
        t.header.frame_id = GROUND_FRAME;
        t.child_frame_id = LIDAR_FRAME;
        t.transform.translation.z = plane.sensorHeight();
        t.transform.rotation = toQuaternion(Eigen::Quaterniond(groundFromLidar));
        return t;
    }

    inline nav_msgs::msg::OccupancyGrid toOccupancyGrid(uint64_t stampUs, const OccupancyMap& map)
    {
        nav_msgs::msg::OccupancyGrid grid;
        grid.header.stamp = toStamp(stampUs);
        grid.header.frame_id = GROUND_FRAME;
        grid.info.map_load_time = grid.header.stamp;
        grid.info.resolution = map.cellSize;
        grid.info.width = static_cast<uint32_t>(map.cellsX);
        grid.info.height = static_cast<uint32_t>(map.cellsY);
        grid.info.origin.position.x = map.originX;
        grid.info.origin.position.y = map.originY;
        grid.info.origin.orientation.w = 1.0;
        grid.data = map.occupancy;
        return grid;
    }

    // odom -> base_link from the robot state (Redis). The angles of gps.ref.state are in degrees.
    inline nav_msgs::msg::Odometry toOdometry(uint64_t stampUs, const RobotMetaData& robot)
    {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = toStamp(stampUs);
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = robot.x;
        odom.pose.pose.position.y = robot.y;
        odom.pose.pose.position.z = robot.z;
        constexpr double DEG = M_PI / 180.0;
        // Roll, pitch, yaw (ZYX)
        const Eigen::Quaterniond q = Eigen::AngleAxisd(robot.yaw * DEG, Eigen::Vector3d::UnitZ())
                                   * Eigen::AngleAxisd(robot.pitch * DEG, Eigen::Vector3d::UnitY())
                                   * Eigen::AngleAxisd(robot.roll * DEG, Eigen::Vector3d::UnitX());
        odom.pose.pose.orientation = toQuaternion(q);
        odom.twist.twist.linear.x = robot.odomLngSpeed;     // [m/s]
        odom.twist.twist.angular.z = robot.odomAngSpeed;    // [rad/s]
        return odom;
    }

    inline sensor_msgs::msg::PointField pointField(const char* name, uint32_t offset, uint8_t datatype)
    {
        sensor_msgs::msg::PointField f;
        f.name = name;
        f.offset = offset;
        f.datatype = datatype;
        f.count = 1;
        return f;
    }

    // /lidar/points: x, y, z (float32) in the lidar frame
    inline sensor_msgs::msg::PointCloud2 toPointCloud(uint64_t stampUs, const std::vector<vaiop::QtPoint>& cloud)
    {
        using sensor_msgs::msg::PointField;
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp = toStamp(stampUs);
        msg.header.frame_id = LIDAR_FRAME;
        msg.height = 1;
        msg.width = static_cast<uint32_t>(cloud.size());
        msg.fields = {pointField("x", 0, PointField::FLOAT32), pointField("y", 4, PointField::FLOAT32),
                      pointField("z", 8, PointField::FLOAT32)};
        msg.is_bigendian = false;
        msg.point_step = 12;
        msg.row_step = msg.point_step * msg.width;
        msg.is_dense = true;
        msg.data.resize(static_cast<size_t>(msg.row_step));
        for (size_t i = 0; i < cloud.size(); ++i) {
            const float xyz[3] = {cloud[i].position.x(), cloud[i].position.y(), cloud[i].position.z()};
            std::memcpy(msg.data.data() + i * msg.point_step, xyz, sizeof(xyz));
        }
        return msg;
    }

    // /lidar/points_segmented: x, y, z, rgb (class colour, packed 0x00RRGGBB in a float as PCL and RViz expect),
    // label (uint8 class id, 255 = no class). labels.size() must equal cloud.size().
    inline sensor_msgs::msg::PointCloud2 toSegmentedCloud(uint64_t stampUs, const std::vector<vaiop::QtPoint>& cloud,
                                                          const std::vector<uint8_t>& labels)
    {
        using sensor_msgs::msg::PointField;
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp = toStamp(stampUs);
        msg.header.frame_id = LIDAR_FRAME;
        msg.height = 1;
        msg.width = static_cast<uint32_t>(cloud.size());
        msg.fields = {pointField("x", 0, PointField::FLOAT32), pointField("y", 4, PointField::FLOAT32),
                      pointField("z", 8, PointField::FLOAT32), pointField("rgb", 12, PointField::FLOAT32),
                      pointField("label", 16, PointField::UINT8)};
        msg.is_bigendian = false;
        msg.point_step = 20;
        msg.row_step = msg.point_step * msg.width;
        msg.is_dense = true;
        msg.data.assign(static_cast<size_t>(msg.row_step), 0);
        auto channel = [](float c) { return static_cast<uint32_t>(std::clamp(c, 0.0f, 1.0f) * 255.0f + 0.5f); };
        for (size_t i = 0; i < cloud.size(); ++i) {
            const vaiop::QtPoint& p = cloud[i];
            const float xyz[3] = {p.position.x(), p.position.y(), p.position.z()};
            const uint32_t rgb = (channel(p.color.x()) << 16) | (channel(p.color.y()) << 8) | channel(p.color.z());
            uint8_t* out = msg.data.data() + i * msg.point_step;
            std::memcpy(out, xyz, sizeof(xyz));
            std::memcpy(out + 12, &rgb, sizeof(rgb));
            out[16] = labels[i];
        }
        return msg;
    }
}

#endif
