#pragma once

#include "spatia/algebra/validation.hpp"
#include "spatia/geometry/line.hpp"
#include "spatia/geometry/plane.hpp"
#include "spatia/transforms/detail/transform_graph_fwd.hpp"
#include "spatia/transforms/inverse.hpp"

namespace spatia {

/// @addtogroup transforms
/// @{

/// A change of origin between frames with equally oriented axes.
///
/// The offset @f$t@f$ is the position of the source origin in the destination frame.
/// Points move by this offset. Displacements and directions keep their components.
/// In homogeneous coordinates, a point has final component 1. A displacement has final component 0,
/// so the offset affects only points.
///
/// @par 2D
/// The last column is the source origin expressed in the destination frame.
/// @f[
/// \begin{pmatrix}x'\\y'\\1\end{pmatrix}=
/// \begin{pmatrix}1&0&t_x\\[2pt]
/// 0&1&t_y\\[2pt]
/// 0&0&1\end{pmatrix}
/// \begin{pmatrix}x\\y\\1\end{pmatrix}.
/// @f]
///
/// @par 3D
/// The same rule applies in three dimensions.
/// @f[
/// \begin{pmatrix}x'\\y'\\z'\\1\end{pmatrix}=
/// \begin{pmatrix}1&0&0&t_x\\[2pt]
/// 0&1&0&t_y\\[2pt]
/// 0&0&1&t_z\\[2pt]
/// 0&0&0&1\end{pmatrix}
/// \begin{pmatrix}x\\y\\z\\1\end{pmatrix}.
/// @f]
///
/// @par Example
/// Place a robot in the world by specifying the world coordinates of its origin.
/// @snippet{trimleft} examples.cpp translation
///
/// @par Related functions
/// - Create with @ref spatia::make_translation "make_translation" or
///   @ref spatia::as_translation "as_translation".
/// - Convert with @ref spatia::to_rigid "to_rigid", @ref spatia::to_similarity "to_similarity",
///   @ref spatia::to_affine "to_affine" and
///   @ref spatia::to_projective "to_projective".
/// - Reverse with @ref spatia::inverse "inverse" and @ref spatia::to_bidirectional "to_bidirectional".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
template <class From, class To>
class Translation {
    static_assert(dimension_v<From> == dimension_v<To>);

   public:
    /// Input frame of the forward mapping.
    using FromSystem = From;
    /// Output frame of the forward mapping.
    using ToSystem = To;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<To>, Point<From>>, TransformSpec<Vector<To>, Vector<From>>,
                      TransformSpec<Dir<To>, Dir<From>>, TransformSpec<Line<To>, Line<From>>,
                      If<dimension_v<From> == 3, TransformSpec<Plane<To>, Plane<From>>>>;

    /// Use a zero offset between aligned frames.
    constexpr Translation() = default;
    /// Low-level, prefer @ref spatia::make_translation "make_translation".
    ///
    /// Stores the offset from the destination origin to the source origin in destination coordinates.
    /// These functions are usually a better choice.
    /// - @ref spatia::make_translation "make_translation" takes the position of the source origin.
    /// - @ref spatia::as_translation "as_translation" converts a rigid or affine transform that keeps the axes.
    /// @throws std::invalid_argument If a displacement component is non-finite.
    constexpr explicit Translation(Vector<To> translation) : translation_(translation) {
        validate(translation_.to_vec());
    }

    /// Return the offset added to point coordinates.
    constexpr const Vector<To>& translation() const noexcept { return translation_; }

    /// Add the offset and express the point in the destination frame.
    constexpr Point<To> operator()(const Point<From>& point, Tag<Point<To>> = {}) const {
        return Point<To>{point.to_vec()} + translation_;
    }
    /// Keep the displacement components unchanged between aligned frames.
    constexpr Vector<To> operator()(const Vector<From>& vector, Tag<Vector<To>> = {}) const {
        return Vector<To>{vector.to_vec()};
    }
    /// Preserve orientation in the destination frame.
    Dir<To> operator()(const Dir<From>& direction, Tag<Dir<To>> = {}) const {
        return dir_of(Vector<To>{to_vector(direction).to_vec()});
    }
    /// Shift the whole line without changing its orientation.
    Line<To> operator()(const Line<From>& line, Tag<Line<To>> = {}) const;
    /// Shift the plane along with the origin, preserving the normal.
    Plane<To> operator()(const Plane<From>& plane, Tag<Plane<To>> = {}) const
        requires(dimension_v<From> == 3 && dimension_v<To> == 3);

    /// Map back by subtracting the offset.
    constexpr Translation<To, From> inverse() const {
        return Translation<To, From>{Vector<From>{-translation_.to_vec()}};
    }

   private:
    Vector<To> translation_;
};

/// @}

/// @addtogroup transforms
/// @{

/// A translation between aligned frames in both directions.
///
/// The last column gives the offset in each direction. The two offsets have opposite signs.
///
/// @par 2D
/// @f[
/// H_{A\to B}=\begin{pmatrix}1&0&t_x\\[2pt]
/// 0&1&t_y\\[2pt]
/// 0&0&1\end{pmatrix},\qquad
/// H_{B\to A}=\begin{pmatrix}1&0&-t_x\\[2pt]
/// 0&1&-t_y\\[2pt]
/// 0&0&1\end{pmatrix}.
/// @f]
///
/// @par 3D
/// @f[
/// H_{A\to B}=\begin{pmatrix}1&0&0&t_x\\[2pt]
/// 0&1&0&t_y\\[2pt]
/// 0&0&1&t_z\\[2pt]
/// 0&0&0&1\end{pmatrix},\qquad
/// H_{B\to A}=\begin{pmatrix}1&0&0&-t_x\\[2pt]
/// 0&1&0&-t_y\\[2pt]
/// 0&0&1&-t_z\\[2pt]
/// 0&0&0&1\end{pmatrix}.
/// @f]
///
/// @par Related functions
/// - Create with @ref spatia::make_translation "make_translation" followed by
///   @ref spatia::to_bidirectional "to_bidirectional".
/// - Swap the frames with @ref spatia::inverse "inverse".
/// - Compose with `*` or `|` and connect into a graph with @ref spatia::combine "combine".
/// @see @ref spatia::Translation for the forward mapping.
template <class A, class B>
class BiTranslation : public Translation<A, B>, public Translation<B, A> {
   public:
    /// Input frame of the forward mapping.
    using FromSystem = A;
    /// Output frame of the forward mapping.
    using ToSystem = B;
    /// Conversion edges available to the transform graph.
    using Transformations =
        TransformList<TransformSpec<Point<B>, Point<A>>, TransformSpec<Point<A>, Point<B>>,
                      TransformSpec<Vector<B>, Vector<A>>, TransformSpec<Vector<A>, Vector<B>>,
                      TransformSpec<Dir<B>, Dir<A>>, TransformSpec<Dir<A>, Dir<B>>, TransformSpec<Line<B>, Line<A>>,
                      TransformSpec<Line<A>, Line<B>>, If<dimension_v<A> == 3, TransformSpec<Plane<B>, Plane<A>>>,
                      If<dimension_v<A> == 3, TransformSpec<Plane<A>, Plane<B>>>>;

    /// Map coincident frames with aligned axes in both directions.
    constexpr BiTranslation() : BiTranslation(Translation<A, B>{}) {}
    /// Low-level, prefer @ref spatia::make_translation "make_translation" with
    /// @ref spatia::to_bidirectional "to_bidirectional".
    ///
    /// Stores an offset from A to B and its negative for the return path.
    constexpr explicit BiTranslation(Vector<B> translation) : BiTranslation(Translation<A, B>{translation}) {}
    /// Make the given mapping available in both directions.
    constexpr BiTranslation(Translation<A, B> forward)
        : Translation<A, B>(forward), Translation<B, A>(forward.inverse()) {}

    using Translation<A, B>::operator();
    using Translation<B, A>::operator();
    using Translation<A, B>::translation;

    /// Exchange the forward and reverse mappings while retaining both directions.
    constexpr BiTranslation<B, A> inverse() const {
        return BiTranslation<B, A>{static_cast<const Translation<B, A>&>(*this)};
    }
};

/// @}

// Implementation ======================================================================================================

template <class From, class To>
Line<To> Translation<From, To>::operator()(const Line<From>& line, Tag<Line<To>>) const {
    return line_through((*this)(closest_point_to_origin(line)), (*this)(dir_of(line)));
}

template <class From, class To>
Plane<To> Translation<From, To>::operator()(const Plane<From>& plane, Tag<Plane<To>>) const
    requires(dimension_v<From> == 3 && dimension_v<To> == 3)
{
    return plane_through((*this)(closest_point_to_origin(plane)), (*this)(plane.normal()));
}

}  // namespace spatia
