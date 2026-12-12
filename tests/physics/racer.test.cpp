// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/racer.hpp"

#include "core/types.hpp"
#include "math/portable.hpp"
#include "physics/body.hpp"
#include "physics/world.hpp"
#include "units/units.hpp"

#include <doctest/doctest.h>

using namespace rct3;
using namespace rct3::physics;

namespace
{
    /// A small car shaped like most: 2 m wide, 4 m long, its wheels at its corners under it.
    const RacerShape kShape {
        .low = { -1, -0.8f, -2 },
        .high = { 1, 0.8f, 2 },
        .wheels = { glm::vec3 { -1, -0.8f, 1.2f }, glm::vec3 { 1, -0.8f, 1.2f }, glm::vec3 { -1, -0.8f, -1.2f }, glm::vec3 { 1, -0.8f, -1.2f } },
        .wheel_radius = { 0.6f },
        .wheel_half_width = { 0.3f },
    };

    /// Drives `racer` for `seconds` as `controls` ask, a quarter second at a time as a park's ticks go.
    void drive_for(Racer* racer, RacerControls controls, f32 seconds, const Surroundings* around)
    {
        for (f32 t = 0; t < seconds; t += 0.25f)
            drive(racer, controls, { 0.25f }, around);
    }
} // namespace

TEST_CASE("a racer settles on its wheels, drives ahead, turns the way it is steered and rests once let go")
{
    const Surroundings flat { .ground = level_ground(0) };
    Racer racer = physics::racer(&kShape, { 0, 1.5f, 0 }, { 1, 0, 0, 0 });
    drive_for(&racer, { }, 3, &flat);
    const Frame settled = frame_of(&racer.parts[0]);
    CHECK((settled.turn * glm::vec3(0, 1, 0)).y > 0.99f);
    CHECK(glm::length(glm::vec2(settled.at.x, settled.at.z)) < 0.2f);
    for (usize w = 1; w < racer.parts.size(); ++w)
        CHECK(racer.parts[w].touching);

    // Full drive for 5 seconds: well on along +z, faster than a run, not much off its line.
    drive_for(&racer, { .throttle = 1 }, 5, &flat);
    const Frame driven = frame_of(&racer.parts[0]);
    CHECK(driven.at.z > 30);
    CHECK(std::abs(driven.at.x) < 3);
    CHECK(glm::length(velocity_of(&racer.parts[0])) > 8);

    // Steered right, it turns toward +x: right of the way it faces.
    drive_for(&racer, { .steer = 1, .throttle = 1 }, 2, &flat);
    const glm::vec3 ahead = frame_of(&racer.parts[0]).turn * glm::vec3(0, 0, 1);
    CHECK(ahead.x > 0.5f);
    CHECK(frame_of(&racer.parts[0]).at.x > driven.at.x + 1);

    // Let go, it rolls to a stop and then lies still, even for a long while.
    drive_for(&racer, { }, 20, &flat);
    const Frame stopped = frame_of(&racer.parts[0]);
    drive_for(&racer, { }, 30, &flat);
    const Frame later = frame_of(&racer.parts[0]);
    CHECK(glm::distance(stopped.at, later.at) < 0.01f);
    CHECK(glm::dot(stopped.turn, later.turn) > 0.9999f);
}

TEST_CASE("a racer on its roof rolls back onto its wheels while righting is held, and not before")
{
    const Surroundings flat { .ground = level_ground(0) };
    Racer racer = physics::racer(&kShape, { 0, 2.5f, 0 }, math::angle_axis(3.0f, glm::vec3(0, 0, 1)));
    drive_for(&racer, { }, 3, &flat);
    CHECK((frame_of(&racer.parts[0]).turn * glm::vec3(0, 1, 0)).y < -0.9f);
    drive_for(&racer, { .throttle = 1 }, 2, &flat); // Its wheels spin in the air
    CHECK((frame_of(&racer.parts[0]).turn * glm::vec3(0, 1, 0)).y < -0.9f);

    drive_for(&racer, { .righting = true }, 4, &flat);
    drive_for(&racer, { }, 2, &flat);
    CHECK((frame_of(&racer.parts[0]).turn * glm::vec3(0, 1, 0)).y > 0.95f);
    for (usize w = 1; w < racer.parts.size(); ++w)
        CHECK(racer.parts[w].touching);
}

TEST_CASE("a racer drives the same way every time")
{
    const Surroundings flat { .ground = level_ground(0) };
    const auto run = [&] {
        Racer racer = physics::racer(&kShape, { 0, 1.5f, 0 }, math::angle_axis(0.5f, glm::vec3(0, 1, 0)));
        drive_for(&racer, { .throttle = 1 }, 3, &flat);
        drive_for(&racer, { .steer = -1, .throttle = 0.5f }, 2, &flat);
        return frame_of(&racer.parts[0]).at;
    };
    const glm::vec3 first = run();
    CHECK(first == run());
}
