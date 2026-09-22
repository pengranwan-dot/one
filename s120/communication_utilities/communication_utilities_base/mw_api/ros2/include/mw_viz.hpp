/**
 * @brief inspired by and inherited from https://github.com/Magic-wei/ros_viz_tools
 */

#ifndef MW_API_MW_VIZ_HPP
#define MW_API_MW_VIZ_HPP

#include "mw_api.hpp"

class VizColor {
public:
    static ColorRGBAT FromRGBA(const float &r, const float &g, const float &b, const float &a = 1.0) {
        ColorRGBAT color{};
        color.r = r;
        color.g = g;
        color.b = b;
        color.a = a;
        return color;
    }

    static ColorRGBAT FromString(const std::string &color) {
        static std::unordered_map<std::string, std::function<ColorRGBAT()>> color_map = {
                {"red", &VizColor::Red},
                {"green", &VizColor::Green},
                {"orange", &VizColor::Orange},
                {"blue", &VizColor::Blue},
                {"yellow", &VizColor::Yellow},
                {"cyan", &VizColor::Cyan},
                {"magenta", &VizColor::Magenta},
                {"black", &VizColor::Black},
                {"white", &VizColor::White},
                {"gray", &VizColor::Gray},
                {"transparent", &VizColor::Transparent}
        };
        auto it = color_map.find(color);
        if (it != color_map.end()) {
            return it->second();
        }
        return VizColor::Transparent();
    }

    static ColorRGBAT Red() {
        static auto color = FromRGBA(1.0, 0.0, 0.0);
        return color;
    }

    static ColorRGBAT Green() {
        static auto color = FromRGBA(0.0, 1.0, 0.0);
        return color;
    }

    static ColorRGBAT Orange() {
        static auto color = FromRGBA(1.0, 0.647, 0.0);
        return color;
    }

    static ColorRGBAT Blue() {
        static auto color = FromRGBA(0.0, 0.0, 1.0);
        return color;
    }

    static ColorRGBAT Yellow() {
        static auto color = FromRGBA(1.0, 1.0, 0.0);
        return color;
    }

    static ColorRGBAT Cyan() {
        static auto color = FromRGBA(0.0, 1.0, 1.0);
        return color;
    }

    static ColorRGBAT Magenta() {
        static auto color = FromRGBA(1.0, 0.0, 1.0);
        return color;
    }

    static ColorRGBAT Black() {
        static auto color = FromRGBA(0.0, 0.0, 0.0);
        return color;
    }

    static ColorRGBAT White() {
        static auto color = FromRGBA(1.0, 1.0, 1.0);
        return color;
    }

    static ColorRGBAT Gray() {
        static auto color = FromRGBA(0.5, 0.5, 0.5);
        return color;
    }

    static ColorRGBAT Transparent() {
        static auto color = FromRGBA(0.0, 0.0, 0.0, 0.0);
        return color;
    }
};

class RosVizTools {
public:
    template<typename T>
    static auto SetStamp(T &target, const int64_t &stamp_ns) {
        target = rclcpp::Time(stamp_ns);
    }
    template<typename T>
    static auto SetLifetime(T &target, const double &lifetime) {
        target = rclcpp::Duration::from_seconds(lifetime);
    }
    template<typename T>
    static auto toNSec(const T &stamp) {
        return rclcpp::Time(stamp).nanoseconds();
    }
    static GeometryMsgsPoseT GeometryMsgsPose(const double &x = 0, const double &y = 0, const double &z = 0) {
        GeometryMsgsPoseT pose{};
        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = z;
        pose.orientation.w = 1.0;
        return pose;
    }

    MarkerArrayT marker_array{};
    mw_nh_type nh{nullptr};
    mw_pub_type(MarkerArrayT) pub{nullptr};

    void Init(const mw_nh_type &in_nh, const std::string &topic) {
        nh = in_nh;
        pub = mw_advertise(MarkerArrayT, topic);
    }

    void Publish() {
        pub->publish(marker_array);
    }

    void Clear() {
        marker_array.markers.clear();
    }

    void AddMarker(const MarkerT &marker) {
        for (auto &m : marker_array.markers) {
            if (m.ns == marker.ns and m.id == marker.id) {
                m = marker;
                return;
            }
        }
        marker_array.markers.emplace_back(marker);
    }
    void AddMarker(const MarkerT &marker, const int64_t &stamp_ns) {
        auto marker_copy = marker;
        SetStamp(marker_copy.header.stamp, stamp_ns);
        AddMarker(marker_copy);
    }

    void AddMarkers(const MarkerArrayT &markers) {
        for (const auto &m : markers.markers) {
            AddMarker(m);
        }
    }
    void AddMarkers(const MarkerArrayT &markers, const int64_t &stamp_ns) {
        for (const auto &m : markers.markers) {
            AddMarker(m, stamp_ns);
        }
    }

    MarkerT default_line_strip{};
    auto InitDefaultLineStrip(const std::string &frame_id,
                              const std::string &ns = "",
                              const GeometryMsgsPoseT &pose = GeometryMsgsPose(),
                              const double &width = 0.1,
                              const ColorRGBAT &color = VizColor::Red(),
                              const double &lifetime = 0,
                              const bool &frame_locked = false) {
        default_line_strip.header.frame_id = frame_id;
        default_line_strip.ns = ns;
        default_line_strip.id = 0;
        default_line_strip.type = MarkerT::LINE_STRIP;
        default_line_strip.action = MarkerT::ADD;
        default_line_strip.pose = pose;
        default_line_strip.scale.x = width;
        default_line_strip.color = color;
        SetLifetime(default_line_strip.lifetime, lifetime);
        default_line_strip.frame_locked = frame_locked;
        return default_line_strip;
    }
    static auto SetLineStrip(MarkerT &in_line_strip,
                             const int64_t &stamp_ns,
                             const std::vector<GeometryMsgsPointT> &points,
                             const int32_t &id = 0) {
        SetStamp(in_line_strip.header.stamp, stamp_ns);
        in_line_strip.id = id;
        in_line_strip.points = points;
    }
    void AddLineStrip(const int64_t &stamp_ns,
                      const std::vector<GeometryMsgsPointT> &points,
                      const int32_t &id = 0) {
        SetLineStrip(default_line_strip, stamp_ns, points, id);
        AddMarker(default_line_strip);
    }

    MarkerT default_line_list{};
    auto InitDefaultLineList(const std::string &frame_id,
                             const std::string &ns = "",
                             const GeometryMsgsPoseT &pose = GeometryMsgsPose(),
                             const double &width = 0.1,
                             const ColorRGBAT &color = VizColor::Red(),
                             const double &lifetime = 0,
                             const bool &frame_locked = false) {
        default_line_list.header.frame_id = frame_id;
        default_line_list.ns = ns;
        default_line_list.id = 0;
        default_line_list.type = MarkerT::LINE_LIST;
        default_line_list.action = MarkerT::ADD;
        default_line_list.pose = pose;
        default_line_list.scale.x = width;
        default_line_list.color = color;
        SetLifetime(default_line_list.lifetime, lifetime);
        default_line_list.frame_locked = frame_locked;
        return default_line_list;
    }
    static auto SetLineList(MarkerT &in_line_list,
                            const int64_t &stamp_ns,
                            const std::vector<GeometryMsgsPointT> &points,
                            const int32_t &id = 0) {
        SetStamp(in_line_list.header.stamp, stamp_ns);
        in_line_list.id = id;
        in_line_list.points = points;
    }
    void AddLineList(const int64_t &stamp_ns,
                     const std::vector<GeometryMsgsPointT> &points,
                     const int32_t &id = 0) {
        SetLineList(default_line_list, stamp_ns, points, id);
        AddMarker(default_line_strip);
    }

    MarkerT default_arrow{};
    auto InitDefaultArrow(const std::string &frame_id,
                          const std::string &ns = "",
                          const GeometryMsgsPoseT &pose = GeometryMsgsPose(),
                          const double &diameter = 0.5,
                          const ColorRGBAT &color = VizColor::Red(),
                          const double &lifetime = 0,
                          const bool &frame_locked = false) {
        default_arrow.header.frame_id = frame_id;
        default_arrow.ns = ns;
        default_arrow.id = 0;
        default_arrow.type = MarkerT::ARROW;
        default_arrow.action = MarkerT::ADD;
        default_arrow.pose = pose;
        default_arrow.scale.x = diameter;
        default_arrow.scale.y = diameter;
        default_arrow.color = color;
        SetLifetime(default_arrow.lifetime, lifetime);
        default_arrow.frame_locked = frame_locked;
        return default_arrow;
    }
    static auto SetArrow(MarkerT &in_arrow,
                         const int64_t &stamp_ns,
                         const GeometryMsgsPointT &start,
                         const GeometryMsgsPointT &end,
                         const int32_t &id = 0) {
        SetStamp(in_arrow.header.stamp, stamp_ns);
        in_arrow.id = id;
        in_arrow.points.clear();
        in_arrow.points.emplace_back(start);
        in_arrow.points.emplace_back(end);
    }
    void AddArrow(const int64_t &stamp_ns,
                  const GeometryMsgsPointT &start,
                  const GeometryMsgsPointT &end,
                  const int32_t &id = 0) {
        SetArrow(default_arrow, stamp_ns, start, end, id);
        AddMarker(default_arrow);
    }
};

class AccumulateViz {
public:
    class Param {
    public:
        double history_interval_seconds{0.2};
        std::string history_ns{};
        double history_scale_factor{0.6};
        double history_alpha_factor{0.6};
        std::vector<ColorRGBAT> history_colors{};
        double history_keep_seconds{0};

        Param& set_history_interval_seconds(const double &in_history_interval_seconds) {
            history_interval_seconds = in_history_interval_seconds;
            return *this;
        }
        Param& set_history_ns(const std::string &in_history_ns) {
            history_ns = in_history_ns;
            return *this;
        }
        Param& set_history_scale_factor(const double &in_history_scale_factor) {
            history_scale_factor = in_history_scale_factor;
            return *this;
        }
        Param& set_history_alpha_factor(const double &in_history_alpha_factor) {
            history_alpha_factor = in_history_alpha_factor;
            return *this;
        }
        Param& set_history_colors(const std::vector<ColorRGBAT> &in_history_colors) {
            history_colors = in_history_colors;
            return *this;
        }
        Param& set_history_keep_seconds(const double &in_history_keep_seconds) {
            history_keep_seconds = in_history_keep_seconds;
            return *this;
        }
    } param{};

    RosVizTools current_viz{};
    RosVizTools history_viz{};

    void Init(const mw_nh_type &in_nh, const std::string &topic, const std::string &history_topic) {
        current_viz.Init(in_nh, topic);
        history_viz.Init(in_nh, history_topic);
        history_viz.marker_array.markers.emplace_back();
    }

    void Update() {
        static int64_t update_count{0};
        if (current_viz.marker_array.markers.empty()) { return; }
        const auto interval_ns = int64_t(RosVizTools::toNSec(current_viz.marker_array.markers.front().header.stamp) - RosVizTools::toNSec(history_viz.marker_array.markers.back().header.stamp));
        static const auto min_interval_ns = int64_t(param.history_interval_seconds * 1e9);
        if (interval_ns < min_interval_ns) { return; }
        auto last_id = history_viz.marker_array.markers.back().id;
        history_viz.Clear();
        history_viz.AddMarkers(current_viz.marker_array);
        for (auto &marker : history_viz.marker_array.markers) {
            if (not param.history_ns.empty()) {
                marker.ns = param.history_ns;
            }
            marker.id = ++last_id;
            marker.scale.x *= param.history_scale_factor;
            marker.scale.y *= param.history_scale_factor;
            marker.scale.z *= param.history_scale_factor;
            const auto history_color_alpha = marker.color.a * param.history_alpha_factor;
            if (not param.history_colors.empty()) {
                marker.color = param.history_colors[update_count++ % param.history_colors.size()];
            }
            marker.color.a = (float)history_color_alpha;
            RosVizTools::SetLifetime(marker.lifetime, param.history_keep_seconds);
        }
    }

    void Publish(bool publish_history = true) {
        current_viz.Publish();
        if (publish_history) {
            history_viz.Publish();
        }
    }
};

#endif //MW_API_MW_VIZ_HPP
