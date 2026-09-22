#ifndef AUTONOMOUS_UTILITIES_PROJECTED_DISTANCE_HPP
#define AUTONOMOUS_UTILITIES_PROJECTED_DISTANCE_HPP

#include <Eigen/Eigen>

class ProjectDistance {
public:
    static auto Cross2d(const Eigen::Vector2d &A, const Eigen::Vector2d &B) {
        return A.x() * B.y() - A.y() * B.x();
    }

    static auto PointProject(const Eigen::Vector2d &O,
                             const Eigen::Vector2d &A,
                             const Eigen::Vector2d &B,
                             const double &t_offset = 0) {
        const auto AO = O - A;
        const auto AB = B - A;
        double t = AO.dot(AB) / AB.squaredNorm();
        const Eigen::Vector2d P = (A + t * AB).eval();
        double d = (P - O).norm();
        if (Cross2d(AB, AO) < 0) {
            d = -d;
        }
        const auto in_range = std::clamp(t, 0.0, 1.0) == t;
        t += t_offset;
        return std::make_tuple(t, P, d, in_range);
    }

    static auto PointProject(const Eigen::Vector2d &O,
                             const Eigen::Vector2d &A,
                             const Eigen::Vector2d &B,
                             const Eigen::Vector2d &C) {
        return (A - O).squaredNorm() > (C - O).squaredNorm() ?
               PointProject(O, B, C) : PointProject(O, A, B, -1);
    }

    static int64_t cache_index;
    static double squared_norm_bound;

    static auto FindNearestNormal(const Eigen::Vector2d &O, const std::vector<Eigen::Vector2d> &ref) {
        double min_squared_norm = std::numeric_limits<double>::infinity();
        int64_t min_index = -1;
        for (int64_t i = 0; i < ref.size(); ++i) {
            const auto squared_norm = (ref[i] - O).squaredNorm();
            if (squared_norm >= min_squared_norm) {
                continue;
            }
            min_squared_norm = squared_norm;
            min_index = i;
        }
        cache_index = min_index;
        return std::make_pair(min_index, sqrt(min_squared_norm));
    }

    static auto FindNearest(const Eigen::Vector2d &O,
                            const std::vector<Eigen::Vector2d> &ref,
                            const bool &fast_find = true) {
        if (not fast_find) { return FindNearestNormal(O, ref); }
        double min_squared_norm = std::numeric_limits<double>::infinity();
        int64_t min_index = -1;
        if (ref.size() < 2) {
            return std::make_pair(min_index, sqrt(min_squared_norm));
        }
        auto find = [&](const int64_t &start = 0) {
            for (int64_t i = start; i < ref.size(); ++i) {
                const auto squared_norm = (ref[i] - O).squaredNorm();
                if (squared_norm >= min_squared_norm) {
                    break;
                }
                min_squared_norm = squared_norm;
                min_index = i;
            }
        };
        find(cache_index);
        if (min_index < 0 or min_squared_norm >= squared_norm_bound) {
            return FindNearestNormal(O, ref);
        }
        cache_index = min_index;
        return std::make_pair(min_index, sqrt(min_squared_norm));
    }

    static auto Project(const Eigen::Vector2d &O,
                        const std::vector<Eigen::Vector2d> &ref,
                        const bool &fast_find = true) {
        const auto [min_index, min_norm] = FindNearest(O, ref, fast_find);
        if (min_index < 0 or ref.size() < 2) {
            return std::make_pair(false, min_norm);
        }
        if (min_index == 0) {
            const auto [t, P, d, in_range] = PointProject(O, ref[0], ref[1]);
            return std::make_pair(in_range, in_range ? d : min_norm);
        }
        if (min_index == ref.size() - 1) {
            const auto [t, P, d, in_range] = PointProject(O, ref[ref.size() - 2], ref[ref.size() - 1]);
            return std::make_pair(in_range, in_range ? d : min_norm);
        }
        const auto [t, P, d, in_range] = PointProject(O, ref[min_index - 1], ref[min_index], ref[min_index + 1]);
        return std::make_pair(in_range, in_range ? d : copysign(min_norm, d));
    }

    static auto Project(const std::vector<Eigen::Vector2d> &path,
                        const std::vector<Eigen::Vector2d> &ref,
                        const bool &fast_find = true) {
        std::vector<std::pair<bool, double>> distances{};
        distances.reserve(path.size());
        if (ref.size() < 2) {
            if (not ref.empty()) {
                for (const auto &point : path) {
                    distances.emplace_back(false, (point - ref.front()).norm());
                }
            }
            return distances;
        }
        for (const auto &O : path) {
            distances.emplace_back(Project(O, ref, fast_find));
        }
        return distances;
    }
};

int64_t ProjectDistance::cache_index{0};
double ProjectDistance::squared_norm_bound{1.};

#endif //AUTONOMOUS_UTILITIES_PROJECTED_DISTANCE_HPP
