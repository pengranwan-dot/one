#ifndef AUTONOMOUS_EXPECTED_HPP
#define AUTONOMOUS_EXPECTED_HPP

#include <string>
#include "tl/expected.hpp"

using strs = std::vector<std::string>;

template <typename T>
using Result = tl::expected<T, strs>;

#endif //AUTONOMOUS_EXPECTED_HPP
