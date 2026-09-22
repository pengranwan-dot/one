#ifndef AUTONOMOUS_PROTO_SPHERE_HPP
#define AUTONOMOUS_PROTO_SPHERE_HPP

#include "autonomous_proto_pb.hpp"

namespace autonomous_proto::sphere {

template<typename T>
inline auto Raw(const std::string &name, const T &data) {
    autonomous_proto::Sphere::Raw raw{};
    if constexpr (std::disjunction_v<std::is_same<T, bool>,
            std::is_same<T, int32_t>,
            std::is_same<T, uint32_t>,
            std::is_same<T, int64_t>,
            std::is_same<T, uint64_t>>) {
        raw.mutable_name()->set_value(name);
        raw.mutable_int64_value()->set_value(data);
    }
    if constexpr (std::disjunction_v<std::is_same<T, float>,
            std::is_same<T, double>>) {
        raw.mutable_name()->set_value(name);
        raw.mutable_float64_value()->set_value(data);
    }
    if constexpr (std::disjunction_v<std::is_same<T, std::vector<int32_t>>,
            std::is_same<T, std::vector<uint32_t>>,
            std::is_same<T, std::vector<int64_t>>,
            std::is_same<T, std::vector<uint64_t>>>) {
        raw.mutable_name()->set_value(name);
        raw.mutable_int64_array()->Add(data.begin(), data.end());
    }
    if constexpr (std::disjunction_v<std::is_same<T, std::vector<float>>,
            std::is_same<T, std::vector<double>>>) {
        raw.mutable_name()->set_value(name);
        raw.mutable_float64_array()->Add(data.begin(), data.end());
    }
    return raw;
}

inline auto Add(autonomous_proto::Sphere &sphere, autonomous_proto::Sphere::Raw &&raw) {
    sphere.mutable_data()->Add(std::move(raw));
}

}

#endif //AUTONOMOUS_PROTO_SPHERE_HPP
