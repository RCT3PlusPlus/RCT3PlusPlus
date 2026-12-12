// SPDX-License-Identifier: GPL-3.0-or-later
//
// How bodies (body.hpp) move among what is around them: the ground, what stands on it, and water.
//
// What a body touches is a set of triangles. Each step, the part of each nearby triangle inside the body is cut out
// against the body's faces; the overlaps, weighed by their areas, give the way out and where the body is pressed.
// The body is pushed out along that way by how deep it reaches past the surface, its points the nearest the surface
// most, so a box landing on an edge tips over it and a wreck rolls rather than sliding flat. The push is all the
// bounce there is: a body that comes in fast sinks in deeper and is pushed back out further, but a touch never leaves
// it with more energy of motion than it came in with. Friction slows a point's sliding by as much as the body sinks
// in there, so it holds the harder the body presses.
//
// Everything is done in a fixed order with plain arithmetic and square roots, so a run gives the same bits on
// every machine.
#pragma once

#include "core/types.hpp"
#include "math/glm.hpp"
#include "physics/body.hpp"
#include "units/units.hpp"

#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace rct3::physics
{

    struct Triangle
    {
        glm::vec3 a { };
        glm::vec3 b { };
        glm::vec3 c { };
    };

    /// Adds the triangles that could touch something within the box `low` to `high` to `out`.
    using TriangleSource = std::function<void(glm::vec3 low, glm::vec3 high, std::vector<Triangle>* out)>;

    /// What bodies move among; each part may be missing, and nothing is there.
    struct Surroundings
    {
        TriangleSource ground { };   ///< The land, cliffs and all
        TriangleSource standing { }; ///< What stands on it, which a body still in its grace passes through
        /// The water's surface over a point x, z, where there is water.
        std::function<std::optional<f32>(glm::vec2)> water { };
    };

    /// A point of one body held a fixed distance from a point of another, as a step takes them: each body by its
    /// place in the step's list.
    struct Joint
    {
        u16 body_a = 0;
        u16 point_a = 0;
        u16 body_b = 0;
        u16 point_b = 0;
        units::Distance length { };
    };

    /// Land flat at `height` everywhere, for bodies where the park's own land is not known.
    [[nodiscard]] TriangleSource level_ground(f32 height);

    /// Moves `bodies` on by one step (kStep) through `around`, holding `joints`. Bodies do not touch each other.
    /// `near` is emptied and used for the triangles near each body.
    void step(std::span<Body* const> bodies, std::span<const Joint> joints, const Surroundings* around, std::vector<Triangle>* near);

    /// Moves `body` on alone by `seconds`, in as many whole steps as fit with what it was owed from before, and
    /// keeps where it was before them for drawing.
    void advance(Body* body, units::Seconds seconds, const Surroundings* around);

    /// Throws the points of `bodies` within `reach` of `centre` straight out from it: a body there gains a speed of
    /// `push` over its mass, falling away to nothing at the edge. A light body flies far, a heavy one barely moves.
    void blast(std::span<Body* const> bodies, glm::vec3 centre, units::Distance reach, units::Impulse push);

} // namespace rct3::physics
