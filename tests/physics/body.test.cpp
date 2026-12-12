// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/body.hpp"

#include "core/types.hpp"
#include "math/portable.hpp"
#include "physics/world.hpp"
#include "units/units.hpp"

#include <array>
#include <cmath>
#include <doctest/doctest.h>
#include <vector>

using namespace rct3;
using namespace rct3::physics;

namespace
{
    /// Steps `body` on through nothing at all.
    void run(Body* body, i32 steps)
    {
        const Surroundings nothing;
        std::vector<Triangle> near;
        const std::array<Body*, 1> alone { body };
        for (i32 s = 0; s < steps; ++s)
            step(alone, { }, &nothing, &near);
    }

    /// How far its turn is from `turn`: 0 for the same, 1 for a half turn away.
    f32 turned_off(glm::quat a, glm::quat b)
    {
        return 1 - std::abs(glm::dot(a, b));
    }
} // namespace

TEST_CASE("a body falls as anything does")
{
    Body body = box({ 0, 100, 0 }, { 1, 0, 0, 0 }, { 0.5f, 0.5f, 0.5f }, { 1000 });
    set_moving(&body, { }, { });
    run(&body, 60);
    const f32 fallen = 100 - middle(&body).y;
    CHECK(fallen == doctest::Approx(units::kGravity.value / 2).epsilon(0.01));
}

TEST_CASE("drag halves a body's speed in ln 2 over the drag")
{
    Body body = box({ }, { 1, 0, 0, 0 }, { 0.5f, 0.5f, 0.5f }, { 80 });
    body.weight = 0;
    body.drag = { 0.5f };
    set_moving(&body, { 10, 0, 0 }, { });
    run(&body, static_cast<i32>(std::round(std::log(2.0f) / body.drag.value * kStepsPerSecond)));
    CHECK(glm::length(velocity_of(&body)) == doctest::Approx(5).epsilon(0.02));
}

TEST_CASE("a spinning box keeps its shape")
{
    Body body = box({ }, math::angle_axis(0.4f, glm::normalize(glm::vec3(1, 2, 3))), { 1, 0.5f, 2 }, { 1000 });
    body.weight = 0;
    set_moving(&body, { 1, 2, 3 }, { 3, 5, 1 });
    run(&body, 1000);
    for (const Link& link : body.links)
        CHECK(glm::distance(body.points[link.a].at, body.points[link.b].at) == doctest::Approx(link.length.value).epsilon(0.01));
}

TEST_CASE("a body's frame is the turn and place it was made with")
{
    const glm::quat turn = math::angle_axis(1.1f, glm::normalize(glm::vec3(-2, 1, 0.5f)));
    SUBCASE("box")
    {
        const Body body = box({ 1, 2, 3 }, turn, { 1, 0.5f, 2 }, { 1000 });
        CHECK(turned_off(frame_of(&body).turn, turn) < 1e-5f);
        CHECK(glm::distance(frame_of(&body).at, glm::vec3(1, 2, 3)) < 1e-4f);
    }
    SUBCASE("tetrahedron, at its foot")
    {
        const Body body = tetrahedron({ 1, 2, 3 }, turn, { 0.4f }, { 1.8f }, { 80 });
        CHECK(turned_off(frame_of(&body).turn, turn) < 1e-5f);
        CHECK(glm::distance(frame_of(&body).at, glm::vec3(1, 2, 3)) < 1e-4f);
    }
    SUBCASE("wheel")
    {
        const Body body = wheel({ 1, 2, 3 }, turn, { 0.6f }, { 0.3f }, { 100 });
        CHECK(turned_off(frame_of(&body).turn, turn) < 1e-5f);
        CHECK(glm::distance(frame_of(&body).at, glm::vec3(1, 2, 3)) < 1e-4f);
    }
}

TEST_CASE("a body is drawn between where it was and where it is")
{
    Body body = box({ }, { 1, 0, 0, 0 }, { 0.5f, 0.5f, 0.5f }, { 1000 });
    body.weight = 0;
    set_moving(&body, { 4, 0, 0 }, { });
    const Surroundings nothing;
    advance(&body, { 0.25f }, &nothing);
    CHECK(glm::vec3(drawn(&body, 0)[3]).x == doctest::Approx(0));
    CHECK(glm::vec3(drawn(&body, 0.5f)[3]).x == doctest::Approx(0.5f).epsilon(0.01));
    CHECK(glm::vec3(drawn(&body, 1)[3]).x == doctest::Approx(1).epsilon(0.01));
}
