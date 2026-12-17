#pragma once

#include <fmt/base.h>

template <>
struct fmt::formatter<peel::String> : formatter<const char*> {
    template <typename FormatContext>
    auto format(const peel::String& string, FormatContext& ctx) const {
        return formatter<const char*>::format(string.c_str(), ctx);
    }
};

template <typename T>
struct fmt::formatter<peel::RefPtr<T>> : formatter<T> {
    template <typename FormatContext>
    auto format(const peel::RefPtr<T>& ref_ptr, FormatContext& ctx) const {
        if (ref_ptr != nullptr) {
            auto& ref = *ref_ptr;
            return formatter<T>::format(ref, ctx);
        } else {
            return fmt::format_to(ctx.out(), "nullptr");
        }
    }
};
