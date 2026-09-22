#ifndef MW_API_MW_API_HPP
#define MW_API_MW_API_HPP

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using EmptyT = std_msgs::msg::Empty;
using EmptyConstPtrT = std_msgs::msg::Empty::ConstSharedPtr;
using UInt8MultiArrayT = std_msgs::msg::UInt8MultiArray;
using UInt8MultiArrayConstPtrT = std_msgs::msg::UInt8MultiArray::ConstSharedPtr;
using Int64MultiArrayT = std_msgs::msg::Int64MultiArray;
using Int64MultiArrayConstPtrT = std_msgs::msg::Int64MultiArray::ConstSharedPtr;
using UInt64MultiArrayT = std_msgs::msg::UInt64MultiArray;
using UInt64MultiArrayConstPtrT = std_msgs::msg::UInt64MultiArray::ConstSharedPtr;
using Float64MultiArrayT = std_msgs::msg::Float64MultiArray;
using Float64MultiArrayConstPtrT = std_msgs::msg::Float64MultiArray::ConstSharedPtr;
using StringT = std_msgs::msg::String;
using StringConstPtrT = std_msgs::msg::String::ConstSharedPtr;
using Int64T = std_msgs::msg::Int64;
using Int64ConstPtrT = std_msgs::msg::Int64::ConstSharedPtr;
using Float64T = std_msgs::msg::Float64;
using Float64ConstPtrT = std_msgs::msg::Float64::ConstSharedPtr;

using MarkerT = visualization_msgs::msg::Marker;
using MarkerConstPtrT = visualization_msgs::msg::Marker::ConstSharedPtr;
using MarkerArrayT = visualization_msgs::msg::MarkerArray;
using MarkerArrayConstPtrT = visualization_msgs::msg::MarkerArray::ConstSharedPtr;
using GeometryMsgsPointT = geometry_msgs::msg::Point;
using GeometryMsgsPointConstPtrT = geometry_msgs::msg::Point::ConstSharedPtr;
using GeometryMsgsPoseT = geometry_msgs::msg::Pose;
using GeometryMsgsPoseConstPtrT = geometry_msgs::msg::Pose::ConstSharedPtr;
using ColorRGBAT = std_msgs::msg::ColorRGBA;
using ColorRGBAConstPtrT = std_msgs::msg::ColorRGBA::ConstSharedPtr;
using GeometryMsgsVector3T = geometry_msgs::msg::Vector3;
using GeometryMsgsVector3ConstPtrT = geometry_msgs::msg::Vector3::ConstSharedPtr;

using ImageT = sensor_msgs::msg::Image;
using ImageConstPtrT = sensor_msgs::msg::Image::ConstSharedPtr;
using PointCloud2T = sensor_msgs::msg::PointCloud2;
using PointCloud2ConstPtrT = sensor_msgs::msg::PointCloud2::ConstSharedPtr;

static constexpr rmw_qos_profile_t autonomous_qos = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,
    RMW_QOS_POLICY_DURABILITY_VOLATILE,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false
};

#define mw_nh_type std::shared_ptr<rclcpp::Node>
#define mw_pub_type(MessageT) std::shared_ptr<rclcpp::Publisher<MessageT>>
#define mw_sub_type(MessageT) std::shared_ptr<rclcpp::Subscription<MessageT>>
#define mw_timer_type std::shared_ptr<rclcpp::TimerBase>

#define mw_init(node, domain_id) \
    if (domain_id) { \
        rclcpp::InitOptions init_options{}; \
        init_options.set_domain_id(domain_id.value()); \
        rclcpp::init(0, nullptr, init_options); \
    } else { \
        rclcpp::init(0, nullptr); \
    }

#define mw_master_check

#define mw_nh(node) std::make_shared<rclcpp::Node>(node)

#define mw_create_timer(seconds, callback) \
    nh->create_wall_timer(std::chrono::milliseconds(int64_t((seconds) * 1000)), (callback))

#define mw_subscribe(MessageT, topic, callback) \
    nh->template create_subscription<MessageT>((topic), rclcpp::QoS{rclcpp::QoSInitialization::from_rmw(autonomous_qos), autonomous_qos}, (callback))

#define mw_advertise(MessageT, topic) \
    nh->template create_publisher<MessageT>((topic), rclcpp::QoS{rclcpp::QoSInitialization::from_rmw(autonomous_qos), autonomous_qos})

#define mw_spin rclcpp::spin(nh)

#define mw_multi_spin \
    rclcpp::executors::MultiThreadedExecutor executor; \
    executor.add_node(nh); \
    executor.spin()

#define mw_shutdown rclcpp::shutdown()

#define mw_ok rclcpp::ok()

#define sub_shutdown(sub) sub.reset()

#define timer_stop(timer) timer.reset()

#endif //MW_API_MW_API_HPP
