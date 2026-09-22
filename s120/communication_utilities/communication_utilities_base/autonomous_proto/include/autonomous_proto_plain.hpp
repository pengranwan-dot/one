#ifndef AUTONOMOUS_PROTO_PLAIN_HPP
#define AUTONOMOUS_PROTO_PLAIN_HPP

#include <cmath>
#include <vector>
#include <variant>
#include <google/protobuf/message.h>

namespace autonomous_proto {

struct PlainHeader {
    union {
        uint64_t value{0};
        uint8_t level[8];
    };
    std::string name{};
};

struct Plain {
    PlainHeader header{};
    std::variant<std::vector<int64_t>, std::vector<double>, std::vector<std::string>> data{};

    Plain(PlainHeader in_header, std::vector<int64_t>&& in_data) : header(std::move(in_header)), data(std::move(in_data)) {}
    Plain(PlainHeader in_header, std::vector<double>&& in_data) : header(std::move(in_header)), data(std::move(in_data)) {}
    Plain(PlainHeader in_header, std::vector<std::string>&& in_data) : header(std::move(in_header)), data(std::move(in_data)) {}
};

template<typename T, typename Get, typename RepeatedGet>
void ProcessField(const google::protobuf::Message &msg, const google::protobuf::Reflection *r, const google::protobuf::FieldDescriptor *f, Get get, RepeatedGet repeated_get, std::vector<Plain> &in_plains, const PlainHeader &in_header) {
    static std::vector<T> data;
    data.clear();
    if (f->is_repeated()) {
        for (int i = 0; i < r->FieldSize(msg, f); ++i) {
            data.emplace_back((r->*repeated_get)(msg, f, i));
        }
    } else {
        data.emplace_back((r->*get)(msg, f));
    }
    if (data.empty()) { return; }
    auto it = std::find_if(in_plains.begin(), in_plains.end(), [&](const Plain &in_plain) {
        return in_plain.header.value == in_header.value;
    });
    if (it == in_plains.end()) {
        in_plains.emplace_back(in_header, std::move(data));
    } else {
        auto &vec = std::get<std::vector<T>>(it->data);
        vec.insert(vec.end(), data.begin(), data.end());
    }
}

inline void ParseMessage(std::vector<Plain> &plains, const google::protobuf::Message &msg, const uint8_t in_level = 0, PlainHeader in_header = PlainHeader{}, bool check = true) { //NOLINT(misc-no-recursion)
    using namespace google::protobuf;
    const auto* r = msg.GetReflection();
    const auto* d = msg.GetDescriptor();
    if (in_level == 0) {
        in_header.name = d->name();
    }
    for (int i = 0; i < d->field_count(); ++i) {
        const auto* f = d->field(i);
        if (check && not f->is_repeated() && (f->cpp_type() == FieldDescriptor::CPPTYPE_MESSAGE || f->cpp_type() == FieldDescriptor::CPPTYPE_ENUM) && not r->HasField(msg, f)) { continue; }
        auto header = in_header;
        if (f->name() != "value") {
            header.name += "_" + f->name();
        }
        header.level[in_level] = f->number();
        switch (f->cpp_type()) {
            case FieldDescriptor::CPPTYPE_MESSAGE: {
                if (f->is_repeated()) {
                    for (int j = 0; j < r->FieldSize(msg, f); ++j) {
                        ParseMessage(plains, r->GetRepeatedMessage(msg, f, j), in_level + 1, header, false);
                    }
                    break;
                }
                ParseMessage(plains, r->GetMessage(msg, f), in_level + 1, header, check);
                break;
            }
            case FieldDescriptor::CPPTYPE_INT32: {
                ProcessField<int64_t>(msg, r, f, &Reflection::GetInt32, &Reflection::GetRepeatedInt32, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_INT64: {
                ProcessField<int64_t>(msg, r, f, &Reflection::GetInt64, &Reflection::GetRepeatedInt64, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_UINT32: {
                ProcessField<int64_t>(msg, r, f, &Reflection::GetUInt32, &Reflection::GetRepeatedUInt32, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_UINT64: {
                ProcessField<int64_t>(msg, r, f, &Reflection::GetUInt64, &Reflection::GetRepeatedUInt64, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_DOUBLE: {
                ProcessField<double>(msg, r, f, &Reflection::GetDouble, &Reflection::GetRepeatedDouble, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_FLOAT: {
                ProcessField<double>(msg, r, f, &Reflection::GetFloat, &Reflection::GetRepeatedFloat, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_BOOL: {
                ProcessField<int64_t>(msg, r, f, &Reflection::GetBool, &Reflection::GetRepeatedBool, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_ENUM: {
                ProcessField<int64_t>(msg, r, f, &Reflection::GetEnumValue, &Reflection::GetRepeatedEnumValue, plains, header);
                break;
            }
            case FieldDescriptor::CPPTYPE_STRING: {
                ProcessField<std::string>(msg, r, f, &Reflection::GetString, &Reflection::GetRepeatedString, plains, header);
                break;
            }
        }
    }
}

}

#endif //AUTONOMOUS_PROTO_PLAIN_HPP
