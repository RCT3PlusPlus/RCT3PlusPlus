// SPDX-License-Identifier: GPL-3.0-or-later
//
// Bodies that tumble, slide and roll: the wrecks of crashed cars, people knocked over. A body is a handful of points
// held at fixed distances from each other by links, so it turns as its points move apart and keeps no spin of its
// own. Each step a point goes on as far as it went the step before, less its drag, plus what gravity adds; the links
// then pull the points back to their distances, and what the body touches pushes them out again (world.hpp). A
// point's speed is how far it went in the last step, so nothing else needs keeping.
//
// Positions are the park's world x, y (up) and z, in metres.
#pragma once

#include "core/types.hpp"
#include "math/glm.hpp"
#include "units/units.hpp"

#include <vector>

namespace rct3::physics
{

    /// Steps a second. Bodies move in whole steps whatever the frame rate, so a run gives the same bits on every
    /// machine; 60 keeps a body falling fast from sinking far into the ground in one.
    inline constexpr f32 kStepsPerSecond = 60;
    inline constexpr units::Seconds kStep { 1 / kStepsPerSecond };

    /// A body is moved on at most this many steps at once; the rest of a longer time is let go. Chosen: half a
    /// second, so a long pause in drawing does not stall the next frame.
    inline constexpr i32 kMostSteps = 30;

    /// Points round a wheel's ring. Chosen by eye: it rolls smoothly yet costs little to test.
    inline constexpr usize kWheelRing = 12;

    /// A body counts as still while every point of it is slower than this. Chosen by eye: a wreck rocking where
    /// it lies, or a person rolling to a stop, has come to rest.
    inline constexpr units::Pace kStill { 0.75f };

    struct Point
    {
        glm::vec3 at { };
        glm::vec3 was { }; ///< A step ago: at - was is how far it goes in a step
    };

    /// Two points held `length` apart: of one body, or of two (world.hpp's Joint).
    struct Link
    {
        u16 a = 0;
        u16 b = 0;
        units::Distance length { };
    };

    enum class Shape : u8
    {
        Box,         ///< Its 8 corners
        Tetrahedron, ///< 3 points round its foot and 1 at its head: a person
        Wheel,       ///< A ring round its axle, and the axle's two ends
    };

    /// Where a body is and how it is turned from its own axes: at its middle, or a tetrahedron's at its foot.
    struct Frame
    {
        glm::vec3 at { };
        glm::quat turn { 1, 0, 0, 0 };
    };

    struct Body
    {
        Shape shape = Shape::Box;
        std::vector<Point> points { };
        std::vector<Link> links { }; ///< Every pair of its points
        units::Mass mass { 1 };      ///< Shared out evenly over its points
        /// Its friction: of how deep it sinks into what it touches in a step, the share its sliding there is
        /// slowed by, so the harder it presses, the more it is held.
        f32 grip = 0;
        units::PerSecond drag { };       ///< Of its speed, the share lost a second in the air
        units::PerSecond water_drag { }; ///< And under water
        f32 weight = 1;                  ///< Gravity pulls it this many times as hard as anything else
        units::Seconds grace { };        ///< It passes through what stands in the park this much longer; the ground holds it
        units::Seconds still { };        ///< Since its points were last faster than kStill
        units::Seconds owed { };         ///< Of the time it was last moved on, what was too short for a step
        bool touching = false;           ///< Against something at the end of its last step
        /// The fastest it has come into what it touched, straight at it, since its owner last set this back to 0
        units::Pace hit { };
        bool wet = false; ///< Its middle under water at the end of its last step
        Frame before { }; ///< As it was before it was last moved on (world.hpp's advance), to draw it between
    };

    /// A box at rest, centred on `at` and turned by `turn`, half `half` in size along its own axes.
    [[nodiscard]] Body box(glm::vec3 at, glm::quat turn, glm::vec3 half, units::Mass mass);
    /// A tetrahedron at rest, its foot's middle on `foot` and its head `height` above that along its own y, the
    /// three points round its foot `radius` from the middle, the first along its own x.
    [[nodiscard]] Body tetrahedron(glm::vec3 foot, glm::quat turn, units::Distance radius, units::Distance height, units::Mass mass);
    /// A wheel at rest centred on `at`: its axle along its own x reaching `half_width` either side, its ring `radius`
    /// round it, the first point of the ring along its own y.
    [[nodiscard]] Body wheel(glm::vec3 at, glm::quat turn, units::Distance radius, units::Distance half_width, units::Mass mass);

    /// Sets `body` moving at `velocity` and turning at `spin` (its axis, as long as the radians a second) about its
    /// middle, as if it had been for a while under gravity.
    void set_moving(Body* body, glm::vec3 velocity, glm::vec3 spin);

    /// The middle of its points.
    [[nodiscard]] glm::vec3 middle(const Body* body);
    [[nodiscard]] Frame frame_of(const Body* body);
    /// The mean of its points' velocities.
    [[nodiscard]] glm::vec3 velocity_of(const Body* body);
    /// Its energy of motion, joules.
    [[nodiscard]] f32 energy_of(const Body* body);
    /// Where to draw the body `share` (0 to 1) of the way from `before` to now: its own axes to the park's.
    [[nodiscard]] glm::mat4 drawn(const Body* body, f32 share);

} // namespace rct3::physics
