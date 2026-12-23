#pragma once

#include <Eigen/Core>
#include <boost/geometry.hpp>

// NOLINTBEGIN(*-unused-alias-decls)

/**
 * Alias for <tt>boost::geometry</tt>
 */
namespace bg = boost::geometry;

/**
 * Alias for <tt>boost::geometry::index</tt>
 */
namespace bgi = boost::geometry::index;

// NOLINTEND(*-unused-alias-decls)

namespace boost::geometry::traits {
    /*
     * trait implementations to allow using Eigen types with Boost.Geometry
     *
     * Boost.Geometry does a lot of template abuse.
     */

    // NOLINTBEGIN(*-identifier-naming, *-redundant-inline-specifier)

    template <typename Type, int Size>
    struct tag<Eigen::Vector<Type, Size>> {
        using type = point_tag;
    };

    template <typename Type, int Size>
    struct coordinate_type<Eigen::Vector<Type, Size>> {
        using type = Type;
    };

    template <typename Type, int Size>
    struct dimension<Eigen::Vector<Type, Size>> : std::integral_constant<int, Size> {}; // ReSharper disable once CppRedundantQualifier

    template <typename Type, int Size>
    struct coordinate_system<Eigen::Vector<Type, Size>> {
        using type = cs::cartesian;
    };

    template <typename Type, int Size, std::size_t Index>
    struct access<Eigen::Vector<Type, Size>, Index> {
        static_assert(Index < Size, "Out of range");
        using Point = Eigen::Vector<Type, Size>;
        using CoordinateType = coordinate_type<Point>::type;

        static inline CoordinateType get(const Point& point) {
            return point[Index];
        }

        static inline void set(Point& point, const CoordinateType& value) {
            point[Index] = value;
        }
    };

    template <typename Type, int Size>
    struct tag<Eigen::AlignedBox<Type, Size>> {
        using type = box_tag;
    };

    template <typename Type, int Size>
    struct point_type<Eigen::AlignedBox<Type, Size>> {
        using type = Eigen::AlignedBox<Type, Size>::VectorType;
    };

    template <typename Type, int Size, std::size_t Index>
    struct indexed_access<Eigen::AlignedBox<Type, Size>, max_corner, Index> {
        using ct = coordinate_type_t<typename Eigen::AlignedBox<Type, Size>::VectorType>;

        static inline ct get(const Eigen::AlignedBox<Type, Size>& box) {
            return geometry::get < Index > (box.max());
        }

        static inline void set(Eigen::AlignedBox<Type, Size>& box, const ct& value) {
            geometry::set < Index > (box.max(), value);
        }
    };

    template <typename Type, int Size, std::size_t Index>
    struct indexed_access<Eigen::AlignedBox<Type, Size>, min_corner, Index> {
        using ct = coordinate_type_t<typename Eigen::AlignedBox<Type, Size>::VectorType>;

        static inline ct get(const Eigen::AlignedBox<Type, Size>& box) {
            return geometry::get < Index > (box.min());
        }

        static inline void set(Eigen::AlignedBox<Type, Size>& box, const ct& value) {
            geometry::set < Index > (box.min(), value);
        }
    };

    // NOLINTEND(*-identifier-naming, *-redundant-inline-specifier)
}
