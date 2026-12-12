// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/body.hpp"

#include "core/types.hpp"
#include "math/portable.hpp"
#include "units/units.hpp"

#include <algorithm>
#include <array>
#include <numbers>
#include <span>

namespace rct3::physics
{

    namespace
    {
        /// A body of `points` set in its own space, placed at `at` and turned by `turn`, every pair linked.
        Body made(Shape shape, std::span<const glm::vec3> points, glm::vec3 at, glm::quat turn, units::Mass mass)
        {
            Body body { .shape = shape, .mass = mass };
            for (const glm::vec3 p : points)
            {
                const glm::vec3 placed = at + turn * p;
                body.points.push_back({ .at = placed, .was = placed });
            }
            for (usize a = 0; a < points.size(); ++a)
                for (usize b = a + 1; b < points.size(); ++b)
                    body.links.push_back({ .a = static_cast<u16>(a), .b = static_cast<u16>(b), .length = { glm::distance(points[a], points[b]) } });
            body.before = frame_of(&body);
            return body;
        }

        /// The turn whose own x and y are `x` and nearly `y`.
        glm::quat turn_of(glm::vec3 x, glm::vec3 y)
        {
            x = glm::normalize(x);
            const glm::vec3 z = glm::normalize(glm::cross(x, y));
            return glm::quat_cast(glm::mat3(x, glm::cross(z, x), z));
        }
    } // namespace

    Body box(glm::vec3 at, glm::quat turn, glm::vec3 half, units::Mass mass)
    {
        // Corner k is on the + side of x, y and z by its bits 0, 1 and 2.
        std::array<glm::vec3, 8> corners { };
        for (usize k = 0; k < corners.size(); ++k)
            corners[k] = { (k & 1) != 0 ? half.x : -half.x, (k & 2) != 0 ? half.y : -half.y, (k & 4) != 0 ? half.z : -half.z };
        return made(Shape::Box, corners, at, turn, mass);
    }

    Body tetrahedron(glm::vec3 foot, glm::quat turn, units::Distance radius, units::Distance height, units::Mass mass)
    {
        std::array<glm::vec3, 4> points { };
        for (usize k = 0; k < 3; ++k)
        {
            const f32 angle = static_cast<f32>(k) * 2 * std::numbers::pi_v<f32> / 3;
            points[k] = { radius.value * math::cos(angle), 0, radius.value * math::sin(angle) };
        }
        points[3] = { 0, height.value, 0 };
        return made(Shape::Tetrahedron, points, foot, turn, mass);
    }

    Body wheel(glm::vec3 at, glm::quat turn, units::Distance radius, units::Distance half_width, units::Mass mass)
    {
        std::array<glm::vec3, kWheelRing + 2> points { };
        for (usize k = 0; k < kWheelRing; ++k)
        {
            const f32 angle = static_cast<f32>(k) * 2 * std::numbers::pi_v<f32> / static_cast<f32>(kWheelRing);
            points[k] = { 0, radius.value * math::cos(angle), radius.value * math::sin(angle) };
        }
        points[kWheelRing] = { -half_width.value, 0, 0 };
        points[kWheelRing + 1] = { half_width.value, 0, 0 };
        return made(Shape::Wheel, points, at, turn, mass);
    }

    void set_moving(Body* body, glm::vec3 velocity, glm::vec3 spin)
    {
        // A step back along its path, gravity's half step in: a body set moving falls as far as one that was.
        const glm::vec3 centre = middle(body);
        const glm::vec3 fall { 0, -units::kGravity.value * body->weight, 0 };
        for (Point& p : body->points)
            p.was = p.at - (velocity + glm::cross(spin, p.at - centre)) * kStep.value + fall * (0.5f * kStep.value * kStep.value);
    }

    glm::vec3 middle(const Body* body)
    {
        glm::vec3 sum { };
        for (const Point& p : body->points)
            sum += p.at;
        return sum / static_cast<f32>(std::max<usize>(body->points.size(), 1));
    }

    Frame frame_of(const Body* body)
    {
        const std::vector<Point>& p = body->points;
        switch (body->shape)
        {
            case Shape::Box:
            {
                glm::vec3 x { }, y { };
                for (usize k = 0; k < p.size(); ++k)
                {
                    x += (k & 1) != 0 ? p[k].at : -p[k].at;
                    y += (k & 2) != 0 ? p[k].at : -p[k].at;
                }
                return { .at = middle(body), .turn = turn_of(x, y) };
            }
            case Shape::Tetrahedron:
            {
                const glm::vec3 foot = (p[0].at + p[1].at + p[2].at) / 3.0f;
                const glm::vec3 up = p[3].at - foot;
                return { .at = foot, .turn = turn_of(glm::cross(up, glm::cross(p[0].at - foot, up)), up) };
            }
            case Shape::Wheel:
            {
                const glm::vec3 axle = p[kWheelRing + 1].at - p[kWheelRing].at;
                return { .at = middle(body), .turn = turn_of(axle, p[0].at - (p[kWheelRing].at + p[kWheelRing + 1].at) * 0.5f) };
            }
        }
        return { };
    }

    glm::vec3 velocity_of(const Body* body)
    {
        glm::vec3 sum { };
        for (const Point& p : body->points)
            sum += p.at - p.was;
        return sum / static_cast<f32>(std::max<usize>(body->points.size(), 1)) * kStepsPerSecond;
    }

    f32 energy_of(const Body* body)
    {
        f32 sum = 0;
        for (const Point& p : body->points)
        {
            const glm::vec3 v = (p.at - p.was) * kStepsPerSecond;
            sum += glm::dot(v, v);
        }
        return 0.5f * body->mass.value / static_cast<f32>(std::max<usize>(body->points.size(), 1)) * sum;
    }

    glm::mat4 drawn(const Body* body, f32 share)
    {
        const Frame now = frame_of(body);
        const glm::vec3 at = glm::mix(body->before.at, now.at, share);
        return glm::translate(glm::mat4(1.0f), at) * glm::mat4_cast(glm::slerp(body->before.turn, now.turn, share));
    }

} // namespace rct3::physics
