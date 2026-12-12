// SPDX-License-Identifier: GPL-3.0-or-later
//
// A little car the player drives over the park: a hull and four wheels, each a body (body.hpp), every wheel's axle
// held to the hull's corners by joints (world.hpp). The front pair steer as their joints change length, and all four
// are driven by turning their rims; only their grip on what they stand on moves the car on.
//
// In its own space it faces +z with +y up, so +x is its right.
#pragma once

#include "core/types.hpp"
#include "math/glm.hpp"
#include "physics/body.hpp"
#include "physics/world.hpp"
#include "units/units.hpp"

#include <array>
#include <vector>

namespace rct3::physics
{

    /// Its parts, in its own space.
    struct RacerShape
    {
        glm::vec3 low { };  ///< Of the hull's model, its corner nearest -x, -y and -z
        glm::vec3 high { }; ///< And the one nearest +x, +y and +z
        /// The middle of each wheel: front left, front right, back left, back right.
        std::array<glm::vec3, 4> wheels { };
        units::Distance wheel_radius { };
        units::Distance wheel_half_width { };
    };

    /// What the player asks of it, each -1 to 1.
    struct RacerControls
    {
        f32 steer = 0;         ///< Right is +1
        f32 throttle = 0;      ///< Forwards is +1, backwards -1; nothing holds it back but its grip and the air
        bool righting = false; ///< Turned over, it rolls back onto its wheels
    };

    struct Racer
    {
        std::array<Body, 5> parts { }; ///< Its hull, then its wheels in RacerShape's order
        std::vector<Joint> joints { }; ///< By wheel, by end of its axle, by corner of the hull
        RacerShape shape { };
        f32 steer = 0;    ///< As far as the wheels have turned toward the controls' steer
        f32 throttle = 0; ///< As far as the drive has come toward the controls' throttle
        std::vector<Triangle> near { };
    };

    /// A racer at rest with its own origin at `at`, turned by `turn`.
    [[nodiscard]] Racer racer(const RacerShape* shape, glm::vec3 at, glm::quat turn);

    /// Moves `racer` on by `seconds` through `around` as `controls` ask, in whole steps; its parts' `before` is where
    /// they were a step before the last, so they are drawn (body.hpp's drawn) a share of the hull's `owed` over a
    /// step on from there.
    void drive(Racer* racer, RacerControls controls, units::Seconds seconds, const Surroundings* around);

} // namespace rct3::physics
