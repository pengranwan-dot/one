#ifndef CONTROL_VIZ_MW_TF_HPP
#define CONTROL_VIZ_MW_TF_HPP

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include "mw_api.hpp"

inline auto quaternion_to_rpy(const double &x, const double &y, const double &z, const double &w) {
    tf2::Quaternion q{x, y, z, w};
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    return std::make_tuple(roll, pitch, yaw);
}

inline auto get_tf_broadcaster(const mw_nh_type & nh) {
    tf2_ros::TransformBroadcaster tf_broadcaster{nh};
    return tf_broadcaster;
}

inline auto get_static_tf_broadcaster(const mw_nh_type & nh) {
    tf2_ros::StaticTransformBroadcaster static_tf_broadcaster{nh};
    return static_tf_broadcaster;
}

inline auto get_geometry_pose(const double &x = 0, const double &y = 0, const double &z = 0,
                              const double &roll = 0, const double &pitch = 0, const double &yaw = 0) {
    geometry_msgs::msg::Pose pose{};
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    tf2::Quaternion q{};
    q.setRPY(roll, pitch, yaw);
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    return pose;
}

template <typename BroadcasterT>
inline void tf_broadcast(BroadcasterT &tf_broadcaster,
                         const int64_t &stamp_ns,
                         const std::string &frame_id,
                         const std::string &child_frame_id,
                         const GeometryMsgsPoseT &pose,
                         const GeometryMsgsPoseT &child_pose) {
    geometry_msgs::msg::TransformStamped transform{};
    transform.header.stamp = rclcpp::Time(stamp_ns);
    transform.header.frame_id = frame_id;
    transform.child_frame_id = child_frame_id;
    transform.transform.translation.x = child_pose.position.x - pose.position.x;
    transform.transform.translation.y = child_pose.position.y - pose.position.y;
    transform.transform.translation.z = child_pose.position.z - pose.position.z;
    tf2::Quaternion q{pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w};
    tf2::Quaternion q_child{child_pose.orientation.x, child_pose.orientation.y, child_pose.orientation.z, child_pose.orientation.w};
    q_child *= q.inverse();
    transform.transform.rotation.x = q_child.x();
    transform.transform.rotation.y = q_child.y();
    transform.transform.rotation.z = q_child.z();
    transform.transform.rotation.w = q_child.w();
    tf_broadcaster.sendTransform(transform);
}

inline void test_quaternion() {
    auto test_set_rpy = []() {
        // test result:
        // X - roll
        // Y - pitch
        // Z - yaw
        std::cout << "test set rpy start." << std::endl;
        tf2::Quaternion q;
        q.setRPY(0.1 * M_PI, 0, 0);
        std::cout << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
        q.setRPY(0, 0.1 * M_PI, 0);
        std::cout << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
        q.setRPY(0, 0, 0.1 * M_PI);
        std::cout << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
        std::cout << "test set rpy end." << std::endl;
        std::cout << std::endl;
    };

    auto test_set_euler = []() {
        // test result
        // Y - yaw
        // X - pitch
        // Z - roll
        std::cout << "test set euler start." << std::endl;
        tf2::Quaternion q;
        q.setEuler(0.1 * M_PI, 0, 0);
        std::cout << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
        q.setEuler(0, 0.1 * M_PI, 0);
        std::cout << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
        q.setEuler(0, 0, 0.1 * M_PI);
        std::cout << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
        std::cout << "test set euler end." << std::endl;
        std::cout << std::endl;
    };

    auto test_rpy_order = []() {
        std::cout << "test rpy order start." << std::endl;
        tf2::Quaternion q;
        q.setRPY(0.1 * M_PI, 0.1 * M_PI, 0.1 * M_PI);
        std::cout << "origin quaternion as: " << std::endl;
        std::cout << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
        tf2::Quaternion q1, q2, q3;
        q1.setRPY(0.1 * M_PI, 0, 0);
        q2.setRPY(0, 0.1 * M_PI, 0);
        q3.setRPY(0, 0, 0.1 * M_PI);
        std::cout << "q1: " << std::endl;
        std::cout << q1.x() << " " << q1.y() << " " << q1.z() << " " << q1.w() << std::endl;
        std::cout << "q2: " << std::endl;
        std::cout << q2.x() << " " << q2.y() << " " << q2.z() << " " << q2.w() << std::endl;
        std::cout << "q3: " << std::endl;
        std::cout << q3.x() << " " << q3.y() << " " << q3.z() << " " << q3.w() << std::endl;
        tf2::Quaternion r1, r2, r3, r4, r5, r6;
        r1 = q1 * q2 * q3;
        r2 = q3 * q2 * q1;  // correct order
        r3 = q1 * q3 * q2;
        r4 = q2 * q1 * q3;
        r5 = q3 * q1 * q2;
        r6 = q2 * q3 * q1;
        std::cout << "r1: " << std::endl;
        std::cout << r1.x() << " " << r1.y() << " " << r1.z() << " " << r1.w() << std::endl;
        std::cout << "r2: " << std::endl;
        std::cout << r2.x() << " " << r2.y() << " " << r2.z() << " " << r2.w() << std::endl;
        std::cout << "r3: " << std::endl;
        std::cout << r3.x() << " " << r3.y() << " " << r3.z() << " " << r3.w() << std::endl;
        std::cout << "r4: " << std::endl;
        std::cout << r4.x() << " " << r4.y() << " " << r4.z() << " " << r4.w() << std::endl;
        std::cout << "r5: " << std::endl;
        std::cout << r5.x() << " " << r5.y() << " " << r5.z() << " " << r5.w() << std::endl;
        std::cout << "r6: " << std::endl;
        std::cout << r6.x() << " " << r6.y() << " " << r6.z() << " " << r6.w() << std::endl;
        std::cout << "test rpy order end." << std::endl;
        std::cout << std::endl;
    };

    test_set_rpy();
    test_set_euler();
    test_rpy_order();
}

#endif //CONTROL_VIZ_MW_TF_HPP
