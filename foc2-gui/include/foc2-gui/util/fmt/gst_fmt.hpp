#pragma once

#include <fmt/base.h>
#include <fmt/ranges.h>
#include <fmt/compile.h>
#include <magic_enum/magic_enum_format.hpp>
#include <peel/Gst/Bin.h>
#include <peel/Gst/Caps.h>
#include <peel/Gst/ElementFactory.h>
#include <peel/Gst/Iterator.h>
#include <peel/Gst/IteratorResult.h>
#include <peel/Gst/Pad.h>
#include <peel/Gst/PadDirection.h>
#include <peel/Gst/State.h>

#include "foc2-gui/util/fmt/peel_fmt.hpp"

// NOLINTBEGIN(*-convert-member-functions-to-static)

template <>
struct fmt::formatter<peel::Gst::Caps> {
    constexpr auto parse(const format_parse_context& ctx) {
        return ctx.begin();
    }

    template <typename FormatContext>
    auto format(const peel::Gst::Caps& caps, FormatContext& ctx) const {
        return fmt::format_to(ctx.out(), "{}"_cf, caps.to_string());
    }
};

template <>
struct fmt::formatter<peel::Gst::Pad> {
    // NOLINTBEGIN(*-non-private-member-variables-in-classes)
    bool verbose = false;
    bool caps = false;
    // NOLINTEND(*-non-private-member-variables-in-classes)

    constexpr auto parse(const format_parse_context& ctx) {
        auto it = ctx.begin();
        const auto end = ctx.end();

        if (it == end || *it == '}')
            return it;

        for (; it != end && *it != '}'; ++it) { // NOLINT(*-pro-bounds-pointer-arithmetic)
            switch (*it) {
            case 'v':
                verbose = true;
                break;
            case 'c':
                caps = true;
                break;
            default:
                throw format_error("Invalid format specifier");
            }
        }

        return it;
    }

    template <typename FormatContext>
    auto format(peel::Gst::Pad& pad, FormatContext& ctx) const {
        using namespace peel;

        auto out = ctx.out();

        out = fmt::format_to(out, "{}(direction={}"_cf, pad.get_name(), pad.get_direction());

        if (verbose) {
            out = fmt::format_to(
                out,
                ", linked={}, active={}, blocked={}, blocking={}"_cf,
                pad.is_linked(),
                pad.is_active(),
                pad.is_blocked(),
                pad.is_blocking()
            );
        }

        if (caps) {
            if (const auto allowed_caps = pad.get_allowed_caps(); allowed_caps != nullptr) {
                out = fmt::format_to(out, ", allowed_caps=\"{}\""_cf, *allowed_caps);
            } else if (verbose) {
                out = fmt::format_to(out, ", allowed_caps=<none>");
            }

            if (const auto current_caps = pad.get_current_caps(); current_caps != nullptr) {
                out = fmt::format_to(out, ", current_caps=\"{}\""_cf, *current_caps);
            } else if (verbose) {
                out = fmt::format_to(out, ", current_caps=<none>");
            }
        }


        return fmt::format_to(out, ")");
    }
};

template <>
struct fmt::formatter<peel::Gst::Element> {
    // NOLINTBEGIN(*-non-private-member-variables-in-classes)
    bool verbose = false;
    bool show_pads = false;
    bool show_locked = false;
    bool show_state = false;
    // NOLINTEND(*-non-private-member-variables-in-classes)

    constexpr auto parse(const format_parse_context& ctx) {
        auto it = ctx.begin();
        const auto end = ctx.end();

        if (it == end || *it == '}')
            return it;

        for (; it != end && *it != '}'; ++it) { // NOLINT(*-pro-bounds-pointer-arithmetic)
            switch (*it) {
            case 'v':
                verbose = true;
                break;
            case 'p':
                show_pads = true;
                break;
            case 'l':
                show_locked = true;
                break;
            case 's':
                show_state = true;
                break;

            default:
                throw format_error("Invalid format specifier");
            }
        }

        return it;
    }

    template <typename FormatContext>
    auto format(peel::Gst::Element& element, FormatContext& ctx) const {
        using namespace peel;

        auto out = ctx.out();

        const auto name = element.get_name();

        const auto factory = element.get_factory();

        auto state = Gst::State::VOID_PENDING;
        auto pending = Gst::State::VOID_PENDING;

        element.get_state(&state, &pending, 0);

        out = fmt::format_to(out, "{}(factory=\"{}\""_cf, name, factory ? factory->get_name() : "unknown");

        if (show_state) {
            out = fmt::format_to(
                out,
                ", state={}, pending={}"_cf,
                Gst::state_get_name(state),
                Gst::state_get_name(pending)
            );
        }

        if (show_locked) {
            out = fmt::format_to(
                out,
                ", locked={}"_cf,
                element.is_locked_state()
            );
        }

        if (show_pads) {
            if (verbose) {
                auto src_pads = std::vector<RefPtr<Gst::Pad>>();
                auto sink_pads = std::vector<RefPtr<Gst::Pad>>();

                const auto iterator = element.iterate_pads();
                auto item = Value();
                while (iterator->next(&item) == Gst::Iterator::Result::OK) {
                    if (auto pad = item.get<Gst::Pad>(); pad->get_direction() == Gst::Pad::Direction::SRC) {
                        src_pads.emplace_back(pad);
                    } else {
                        sink_pads.emplace_back(pad);
                    }

                    item.reset();
                }

                out = fmt::format_to(
                    out,
                    ", src_pads={::c}, sink_pads={::c}"_cf,
                    src_pads,
                    sink_pads
                );
            } else {
                auto src_pads = 0;
                auto sink_pads = 0;

                const auto iterator = element.iterate_pads();
                auto item = Value();
                while (iterator->next(&item) == Gst::Iterator::Result::OK) {
                    if (const auto pad = item.get<Gst::Pad>(); pad->get_direction() == Gst::Pad::Direction::SRC)
                        ++src_pads;
                    else
                        ++sink_pads;

                    item.reset();
                }

                out = fmt::format_to(
                    out,
                    ", src_pads={}, sink_pads={}"_cf,
                    src_pads,
                    sink_pads
                );
            }
        }

        return fmt::format_to(out, ")");
    }
};

// NOLINTEND(*-convert-member-functions-to-static)
