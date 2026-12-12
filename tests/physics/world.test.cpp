// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/world.hpp"

#include "core/types.hpp"
#include "math/portable.hpp"
#include "physics/body.hpp"
#include "random/generator.hpp"
#include "units/units.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <doctest/doctest.h>
#include <vector>

using namespace rct3;
using namespace rct3::physics;

namespace
{
    /// Ground through the origin rising `angle` radians towards +x, far wider than anything dropped on it.
    Surroundings slope(f32 angle)
    {
        const f32 rise = math::sin(angle) / math::cos(angle);
        return { .ground = [rise](glm::vec3, glm::vec3, std::vector<Triangle>* out) {
            constexpr f32 kFar = 1000;
            const glm::vec3 a { -kFar, -kFar * rise, -kFar }, b { kFar, kFar * rise, -kFar }, c { -kFar, -kFar * rise, kFar }, d { kFar, kFar * rise, kFar };
            out->push_back({ .a = a, .b = b, .c = c });
            out->push_back({ .a = d, .b = c, .c = b });
        } };
    }

    /// Runs `body` on for `seconds`, a step at a time, calling `each` after every step.
    template<typename Each> void run(Body* body, const Surroundings* around, f32 seconds, Each each)
    {
        std::vector<Triangle> near;
        const std::array<Body*, 1> alone { body };
        for (i32 s = 0; s < static_cast<i32>(std::round(seconds * kStepsPerSecond)); ++s)
        {
            step(alone, { }, around, &near);
            each();
        }
    }

    struct Slid
    {
        f32 far = 0;
        bool still = false;
    };

    /// A box a metre across, turned a little off level so it lands on an edge.
    Body dropped(f32 height)
    {
        Body body = box({ 0, height, 0 }, math::angle_axis(0.3f, glm::normalize(glm::vec3(1, 0, 1))), { 0.5f, 0.5f, 0.5f }, { 1000 });
        body.grip = 0.5f;
        return body;
    }
} // namespace

TEST_CASE("a dropped box comes to rest on the ground, never rising above where it fell from")
{
    const Surroundings flat = slope(0);
    Body body = dropped(3);
    f32 highest = 0;
    run(&body, &flat, 3, [&] { highest = std::max(highest, middle(&body).y); });
    CHECK(highest <= 3);
    // It came down on its lowest corner from about 2.3 m up: as fast as falling that far makes it.
    CHECK(body.hit.value == doctest::Approx(std::sqrt(2 * units::kGravity.value * 2.3f)).epsilon(0.15));
    CHECK(body.touching);
    CHECK(body.still.value > 0);
    CHECK(middle(&body).y == doctest::Approx(0.5f).epsilon(0.15));
}

TEST_CASE("a box sliding on flat ground is stopped by friction, tumbling over as it goes")
{
    const Surroundings flat = slope(0);
    Body body = box({ 0, 0.45f, 0 }, { 1, 0, 0, 0 }, { 0.5f, 0.5f, 0.5f }, { 1000 });
    body.grip = 0.5f;
    set_moving(&body, { 5, 0, 0 }, { });
    run(&body, &flat, 10, [] { });
    CHECK(body.still.value > 0);
    CHECK(middle(&body).x > 1);
    CHECK(middle(&body).x < 10);
}

TEST_CASE("a box slides down a steep slope and stays on a gentle one")
{
    const auto slid = [](f32 angle) {
        const Surroundings ground = slope(angle);
        const glm::quat lying = math::angle_axis(angle, { 0, 0, 1 });
        Body body = box(lying * glm::vec3(0, 0.45f, 0), lying, { 0.5f, 0.5f, 0.5f }, { 1000 });
        body.grip = 0.3f;
        run(&body, &ground, 3, [] { });
        return Slid { .far = -middle(&body).x, .still = body.still.value > 0 };
    };
    CHECK(slid(0.6f).far > 3);
    CHECK_FALSE(slid(0.6f).still);
    // On the gentle slope it may creep a little, slower than a body counts as moving.
    CHECK(slid(0.1f).far < 0.5f);
    CHECK(slid(0.1f).still);
}

TEST_CASE("a tetrahedron dropped on its head falls over")
{
    const Surroundings flat = slope(0);
    Body body = tetrahedron({ 0, 2.5f, 0 }, math::angle_axis(3.1f, { 1, 0, 0 }), { 0.4f }, { 2 }, { 80 });
    body.grip = 0.1f;
    run(&body, &flat, 4, [] { });
    // Its head below its foot no more: lying on a side.
    const glm::vec3 up = frame_of(&body).turn * glm::vec3(0, 1, 0);
    CHECK(up.y > -0.9f);
    CHECK(body.still.value > 0);
}

TEST_CASE("touching the ground never adds energy of motion")
{
    random::RandomState dice = random::stream({ }, random::RandomStream::Gameplay);
    const auto any = [&](f32 most) { return static_cast<f32>(random::between(&dice, static_cast<f64>(-most), static_cast<f64>(most))); };
    const Surroundings ground = slope(0.3f);
    for (i32 trial = 0; trial < 20; ++trial)
    {
        Body body = box({ any(2), 1 + any(1), any(2) }, math::angle_axis(any(3), glm::normalize(glm::vec3(any(1), 1, any(1)))), { 0.5f, 0.3f, 0.8f }, { 1000 });
        body.weight = 0; // Nothing but the touch to give it energy
        body.grip = 0.2f;
        set_moving(&body, { any(10), -std::abs(any(10)), any(10) }, { any(5), any(5), any(5) });
        f32 energy = energy_of(&body);
        run(&body, &ground, 1, [&] {
            CHECK(energy_of(&body) <= energy * 1.001f);
            energy = energy_of(&body);
        });
    }
}

TEST_CASE("a blast throws the light far and the heavy hardly at all, less the further they are")
{
    const auto thrown = [](units::Mass mass, f32 away) {
        Body body = tetrahedron({ away, 0, 0 }, { 1, 0, 0, 0 }, { 0.4f }, { 0.01f }, mass);
        const std::array<Body*, 1> one { &body };
        blast(one, { 0, 0, 0 }, { 8 }, { 400 });
        return glm::length(velocity_of(&body));
    };
    CHECK(thrown({ 80 }, 2) == doctest::Approx(0.75f * 400 / 80).epsilon(0.05));
    CHECK(thrown({ 28 }, 2) == doctest::Approx(0.75f * 400 / 28).epsilon(0.05));
    CHECK(thrown({ 80 }, 6) == doctest::Approx(0.25f * 400 / 80).epsilon(0.1));
    CHECK(thrown({ 1000 }, 2) < 0.5f);
    CHECK(thrown({ 80 }, 9) == 0);
}

TEST_CASE("bodies run the same twice, to the bit")
{
    const auto bits = [] {
        const Surroundings ground = slope(0.2f);
        Body a = dropped(4);
        Body b = tetrahedron({ 1, 3, 0 }, math::angle_axis(0.7f, { 0, 0, 1 }), { 0.4f }, { 1.8f }, { 56 });
        set_moving(&a, { 3, 0, -2 }, { 1, 2, 0.5f });
        set_moving(&b, { -2, 5, 1 }, { 0, 3, 1 });
        std::vector<Triangle> near;
        const std::array<Body*, 2> both { &a, &b };
        for (i32 s = 0; s < 300; ++s)
            step(both, { }, &ground, &near);
        std::vector<u32> out;
        for (const Body* body : both)
            for (const Point& p : body->points)
                for (const f32 v : { p.at.x, p.at.y, p.at.z, p.was.x, p.was.y, p.was.z })
                    out.push_back(std::bit_cast<u32>(v));
        return out;
    };
    CHECK(bits() == bits());
}

TEST_CASE("a joint holds points of two bodies together")
{
    Body hull = box({ 0, 5, 0 }, { 1, 0, 0, 0 }, { 1, 0.5f, 2 }, { 1000 });
    Body hub = wheel({ 1.5f, 5, 0 }, { 1, 0, 0, 0 }, { 0.5f }, { 0.2f }, { 100 });
    set_moving(&hull, { 0, 0, 3 }, { });
    const Surroundings flat = slope(0);
    const std::array<Body*, 2> both { &hull, &hub };
    const std::array<Joint, 1> axle { Joint { .body_a = 0, .point_a = 1, .body_b = 1, .point_b = kWheelRing, .length = { glm::distance(hull.points[1].at, hub.points[kWheelRing].at) } } };
    std::vector<Triangle> near;
    for (i32 s = 0; s < 240; ++s)
        step(both, axle, &flat, &near);
    CHECK(glm::distance(hull.points[1].at, hub.points[kWheelRing].at) == doctest::Approx(axle[0].length.value).epsilon(0.02));
    CHECK(middle(&hub).z > 1);
}
