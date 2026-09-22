#ifndef AUTONOMOUS_UTILITIES_CONSOLE_DISPLAY_HPP
#define AUTONOMOUS_UTILITIES_CONSOLE_DISPLAY_HPP

#include <utility>
#include <fmt/bundled/args.h>
#include <fmt/fmt.h>
#include <typeindex>
#include <variant>
#include <fcntl.h>
#include <unistd.h>
#include <fmt/bundled/chrono.h>

inline void yellow_print(const std::string &str) {
    fmt::print(""
               "\033[0;93m"
               "{}"
               "\033[0m",
               str);
}

inline void set_console_display_nonblock() {
    fcntl(STDOUT_FILENO, F_SETFL, fcntl(STDOUT_FILENO, F_GETFL, 0) | O_NONBLOCK);
}

class ConsoleDisplayLegacy {
public:
    class Param {
    public:
        std::string separator{" | "};
    } param{};

    fmt::memory_buffer buffer{};
    std::vector<std::function<void()>> functions{};
    std::unordered_map<std::string, std::function<void()>> function_map{
            {"localtime", [&]() {
                fmt::format_to(std::back_inserter(buffer), "{:%Y-%m-%d %H:%M:%S}", fmt::localtime(std::time(nullptr)));
            }},
    };

    void Init(const std::vector<std::vector<std::string>> &config) {
        functions.clear();
        bool exist = false;
        bool last_exist = false;
        for (const auto &row : config) {
            last_exist = false;
            for (const auto &c : row) {
                exist = function_map.count(c) > 0;
                if (last_exist) {
                    functions.emplace_back([&]() {
                        fmt::format_to(std::back_inserter(buffer), "{}", param.separator);
                    });
                }
                last_exist = exist;
                if (exist) {
                    functions.emplace_back(function_map[c]);
                } else {
                    functions.emplace_back([&, c_str = c]() {
                        fmt::format_to(std::back_inserter(buffer), "{}", c_str);
                    });
                }
            }
            functions.emplace_back([&]() {
                fmt::format_to(std::back_inserter(buffer), "{}", "\n");
            });
        }
    }

    void Print() {
        buffer.clear();
        for (const auto &f : functions) { f(); }
        fmt::print("{}", fmt::string_view(buffer.data(), buffer.size()));
    }
};

using DisplayVariable = std::variant<const bool*, const int32_t*, const int64_t*, const uint32_t*, const uint64_t*, const float*, const double*, const std::string*>;

#define VARIANT_FORMATTER(T) \
if constexpr (std::is_same_v<std::remove_const_t<std::remove_pointer_t<decltype(ptr)>>, T>) { \
    fmt::formatter<T> f; \
    auto sub_ctx = fmt::format_parse_context(format_spec); \
    f.parse(sub_ctx); \
    return f.format(*ptr, ctx); \
}

template <>
struct fmt::formatter<DisplayVariable> {
    std::string format_spec;

    auto parse(const fmt::format_parse_context& ctx) -> decltype(ctx.begin()) {
        auto it = ctx.begin();
        while (it != ctx.end() && *it != '}') {
            format_spec += *it++;
        }
        return it;
    }

    template <typename FormatContext>
    auto format(const DisplayVariable &v, FormatContext &ctx) const -> decltype(ctx.out()) {
        return std::visit([&ctx, this](auto* ptr) -> decltype(ctx.out()) {
            if (!ptr) {
                return fmt::format_to(ctx.out(), "nullptr");
            }

            VARIANT_FORMATTER(bool) else
            VARIANT_FORMATTER(int32_t) else
            VARIANT_FORMATTER(int64_t) else
            VARIANT_FORMATTER(uint32_t) else
            VARIANT_FORMATTER(uint64_t) else
            VARIANT_FORMATTER(float) else
            VARIANT_FORMATTER(double)

            throw fmt::format_error("Unsupported type in variant.");
        }, v);
    }
};
#undef VARIANT_FORMATTER

class ConsoleDisplayCandidate {
public:
    class MetaData {
    public:
        std::string fmt{};
        std::vector<DisplayVariable> variables{};
        std::function<void()> func{[]() {}};

        MetaData() = default;

        template<typename ...T>
        explicit MetaData(std::string fmt, T&&... args)
        : fmt(std::move(fmt)) { (variables.emplace_back(&args), ...); }
    };
    std::unordered_map<std::string, MetaData> metadata{};

    template <typename... T>
    void Register(const std::string& label, const std::string& fmt, T&&... args) {
        if (metadata.count(label) > 0) {
            metadata[label].fmt = fmt;
            metadata[label].variables.clear();
            (metadata[label].variables.emplace_back(&args), ...);
        } else {
            metadata[label] = MetaData(fmt, std::forward<T>(args)...);
        }
    }
    void Register(const std::string& label, std::function<void()> func) {
        if (metadata.count(label) <= 0) {
            metadata[label] = MetaData{};
        }
        metadata[label].func = std::move(func);
    }

    std::string fmt_str{};
    std::vector<fmt::basic_format_arg<fmt::format_context>> args_group{};
    fmt::format_args format_args{};
    std::vector<std::function<void()>> functions{};
    void Init(const std::vector<std::vector<std::string>> &config) {
        fmt_str.clear();
        args_group.clear();
        functions.clear();
        bool exist = false;
        bool last_exist = false;
        for (const auto &cc : config) {
            last_exist = false;
            for (const auto &c : cc) {
                exist = metadata.count(c) > 0;
                if (last_exist) {
                    fmt_str += " ";
                }
                last_exist = exist;
                if (exist) {
                    fmt_str += metadata[c].fmt;
                    for (const auto &variable : metadata[c].variables) {
                        args_group.emplace_back(fmt::detail::make_arg<fmt::format_context>(variable));
                    }
                    functions.emplace_back(std::move(metadata[c].func));
                } else {
                    fmt_str += c;
                }
            }
            fmt_str += "\n";
        }
        format_args = fmt::format_args(args_group.data(), static_cast<int>(args_group.size()));
    }

    void Print() const {
        for (const auto &f : functions) {
            if (f) { f(); }
        }
        static fmt::memory_buffer buffer{};
        buffer.clear();
        fmt::vformat_to(std::back_inserter(buffer), fmt_str, format_args);
        fwrite(buffer.data(), 1, buffer.size(), stdout);
    }
};

#endif //AUTONOMOUS_UTILITIES_CONSOLE_DISPLAY_HPP
