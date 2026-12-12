// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/racer.hpp"

#include "core/types.hpp"
#include "math/portable.hpp"
#include "units/units.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace rct3::physics
{

    namespace
    {
        /// Of the hull model's size, the box that bumps into things. Chosen by eye: the model's corners stick out of
        /// the box, but its body is in it.
        constexpr f32 kHullShare = 0.75f;
        /// Chosen by feel: heavy enough to hold the ground over bumps, the hull far heavier than the wheels, so the
        /// joints swing the wheels round the hull, not the hull round the wheels.
        constexpr units::Mass kHullWeighs { 1000 };
        constexpr units::Mass kWheelWeighs { 100 };
        /// Chosen by feel: the wheels grip the ground hard, the hull scrapes along it.
        constexpr f32 kWheelGrip = 1;
        constexpr f32 kHullGrip = 0.3f;
        constexpr units::PerSecond kDrag { 0.1f };          ///< Chosen by feel: the air holds it back little; its wheels bumping round slow it more
        constexpr units::PerSecond kWaterDrag { 3 };        ///< Chosen by eye: water stops it within a second
        constexpr units::Radians kMostSteer { 0.45f };      ///< Chosen by feel: the front wheels turn at most
        constexpr units::PerSecond kSteerPace { 3 };        ///< Chosen by feel: full lock in a third of a second
        constexpr units::PerSecond kThrottlePace { 2 };     ///< Chosen by feel: full drive in half a second
        constexpr units::Acceleration kDrive { 100 };       ///< Chosen by feel: how hard full drive turns a wheel's rim; flat out near 40 km/h
        constexpr units::Seconds kSleeps { 1 };             ///< Chosen by eye: still this long, it is at rest
        constexpr f32 kUpright = 0.95f;                     ///< Its hull's up this near straight up is upright
        constexpr units::TurnAcceleration kRighting { 12 }; ///< Chosen by feel: how fast righting gets it turning over
        constexpr units::Acceleration kRightingLift { 6 };  ///< Chosen by feel: and lifts it off the ground meanwhile

        /// The hull's corner `k` in its own space, by its bits as body.hpp's box makes them.
        glm::vec3 corner(const RacerShape* shape, usize k)
        {
            const glm::vec3 middle = (shape->low + shape->high) * 0.5f;
            const glm::vec3 half = (shape->high - shape->low) * (0.5f * kHullShare);
            return middle + glm::vec3 { (k & 1) != 0 ? half.x : -half.x, (k & 2) != 0 ? half.y : -half.y, (k & 4) != 0 ? half.z : -half.z };
        }

        /// The end `end` of wheel `wheel`'s axle in its own space, the front wheels turned by `steer`.
        glm::vec3 axle_end(const RacerShape* shape, usize wheel, usize end, f32 steer)
        {
            const f32 angle = wheel < 2 ? steer * kMostSteer.value : 0;
            const f32 out = end == 0 ? -shape->wheel_half_width.value : shape->wheel_half_width.value;
            return shape->wheels[wheel] + glm::vec3 { out * math::cos(angle), 0, -out * math::sin(angle) };
        }
    } // namespace

    Racer racer(const RacerShape* shape, glm::vec3 at, glm::quat turn)
    {
        Racer made { .shape = *shape };
        const glm::vec3 middle = (shape->low + shape->high) * 0.5f;
        made.parts[0] = box(at + turn * middle, turn, (shape->high - shape->low) * (0.5f * kHullShare), kHullWeighs);
        made.parts[0].grip = kHullGrip;
        for (usize w = 0; w < shape->wheels.size(); ++w)
        {
            made.parts[1 + w] = wheel(at + turn * shape->wheels[w], turn, shape->wheel_radius, shape->wheel_half_width, kWheelWeighs);
            made.parts[1 + w].grip = kWheelGrip;
        }
        for (Body& part : made.parts)
        {
            part.drag = kDrag;
            part.water_drag = kWaterDrag;
        }
        for (usize w = 0; w < shape->wheels.size(); ++w)
            for (usize end = 0; end < 2; ++end)
                for (usize c = 0; c < 8; ++c)
                    made.joints.push_back({ .body_a = 0, .point_a = static_cast<u16>(c), .body_b = static_cast<u16>(1 + w), .point_b = static_cast<u16>(kWheelRing + end), .length = { glm::distance(corner(shape, c), axle_end(shape, w, end, 0)) } });
        return made;
    }

    void drive(Racer* racer, RacerControls controls, units::Seconds seconds, const Surroundings* around)
    {
        Body& hull = racer->parts[0];
        // Come to rest and left alone, it sleeps: its steps' small errors would only turn it slowly on the spot. Its
        // hull tells: the ground pushing back the wheels' lowest points keeps those from ever counting as still.
        if (controls.steer == 0 && controls.throttle == 0 && !controls.righting && racer->steer == 0 && racer->throttle == 0 && hull.still >= kSleeps)
        {
            for (Body& part : racer->parts)
                part.before = frame_of(&part);
            return;
        }
        const f32 left = hull.owed.value + seconds.value;
        const auto steps = static_cast<i32>(std::floor(left * kStepsPerSecond));
        hull.owed.value = steps > kMostSteps ? 0 : std::max(left - static_cast<f32>(steps) * kStep.value, 0.0f);
        const f32 dt = kStep.value;
        std::array<Body*, 5> parts { };
        for (usize k = 0; k < parts.size(); ++k)
            parts[k] = &racer->parts[k];
        for (i32 s = 0; s < std::min(steps, kMostSteps); ++s)
        {
            // Drawn between its last two steps, as far on as the time owed toward the next.
            if (s == std::min(steps, kMostSteps) - 1)
                for (Body& part : racer->parts)
                    part.before = frame_of(&part);

            // 1. The wheels turn toward the steer asked for, and the drive comes up to the throttle.
            racer->steer += std::clamp(controls.steer - racer->steer, -kSteerPace.value * dt, kSteerPace.value * dt);
            racer->throttle += std::clamp(controls.throttle - racer->throttle, -kThrottlePace.value * dt, kThrottlePace.value * dt);
            for (Joint& j : racer->joints)
                if (j.body_b <= 2)
                    j.length.value = glm::distance(corner(&racer->shape, j.point_a), axle_end(&racer->shape, j.body_b - 1u, j.point_b - kWheelRing, racer->steer));

            // 2. Each rim is pushed round its axle, forwards at its foot going backwards.
            for (usize w = 1; w < parts.size(); ++w)
            {
                std::vector<Point>& p = parts[w]->points;
                const glm::vec3 axle = p[kWheelRing + 1].at - p[kWheelRing].at;
                const glm::vec3 centre = (p[kWheelRing + 1].at + p[kWheelRing].at) * 0.5f;
                for (usize k = 0; k < kWheelRing; ++k)
                    if (const glm::vec3 round = glm::cross(axle, p[k].at - centre); glm::length(round) > 0)
                        p[k].was -= glm::normalize(round) * (racer->throttle * kDrive.value * dt * dt);
            }

            // 3. Righting: turned over, it rolls back about the line that brings its up to straight up, lifted off
            // the ground while its wheels touch it.
            const Frame frame = frame_of(&hull);
            if (const glm::vec3 up = frame.turn * glm::vec3(0, 1, 0); controls.righting && up.y < kUpright)
            {
                glm::vec3 axis = glm::cross(up, glm::vec3(0, 1, 0));
                axis = glm::length(axis) > 0 ? glm::normalize(axis) : frame.turn * glm::vec3(0, 0, 1);
                for (Point& p : hull.points)
                    p.was -= glm::cross(axis, p.at - frame.at) * (kRighting.value * dt * dt);
                if (std::ranges::any_of(racer->parts, [](const Body& part) { return part.touching; }))
                    for (Body& part : racer->parts)
                        for (Point& p : part.points)
                            p.was.y -= kRightingLift.value * dt * dt;
            }

            step(parts, racer->joints, around, &racer->near);
        }
    }

} // namespace rct3::physics
