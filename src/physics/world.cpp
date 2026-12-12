// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/world.hpp"

#include "core/types.hpp"
#include "physics/body.hpp"
#include "units/units.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <span>

namespace rct3::physics
{

    namespace
    {
        /// A body may sink this far into what it touches before it is pushed out. Chosen by eye: a body lying on the
        /// ground settles there instead of shivering on it, and is not seen to sink.
        constexpr units::Distance kAllowance { 0.05f };
        /// Times a step pulls every link back to its length. Chosen by eye: boxes keep their shape through hard
        /// landings.
        constexpr i32 kPasses = 4;
        /// A link off its length by less than this share of it is left as it is. Chosen: too little to see.
        constexpr f32 kSlack = 0.001f;
        /// How much less the points furthest from what a body touches are pushed out than the nearest, over the
        /// body's width. Chosen by eye: a box tips over its edge and a wreck rolls.
        constexpr f32 kTipping = 5;

        /// A triangle cut down by a body's faces gains a corner at most for each face.
        constexpr usize kMostCorners = 32;
        struct Polygon
        {
            std::array<glm::vec3, kMostCorners> corners { };
            usize count = 0;
        };

        /// A body's faces, each by three of its points, which the plane of the face goes through.
        using Face = std::array<u8, 3>;
        constexpr std::array<Face, 6> kBoxFaces { { { 0, 2, 4 }, { 1, 3, 5 }, { 0, 1, 4 }, { 2, 3, 6 }, { 0, 1, 2 }, { 4, 5, 6 } } };
        constexpr std::array<Face, 4> kTetrahedronFaces { { { 0, 1, 2 }, { 0, 1, 3 }, { 1, 2, 3 }, { 2, 0, 3 } } };
        // From each stretch of the ring to either end of the axle.
        constexpr std::array<Face, 2 * kWheelRing> kWheelFaces = [] {
            std::array<Face, 2 * kWheelRing> faces { };
            for (usize k = 0; k < kWheelRing; ++k)
                for (usize end = 0; end < 2; ++end)
                    faces[2 * k + end] = { static_cast<u8>(k), static_cast<u8>((k + 1) % kWheelRing), static_cast<u8>(kWheelRing + end) };
            return faces;
        }();

        std::span<const Face> faces_of(Shape shape)
        {
            switch (shape)
            {
                case Shape::Box:
                    return kBoxFaces;
                case Shape::Tetrahedron:
                    return kTetrahedronFaces;
                case Shape::Wheel:
                    return kWheelFaces;
            }
            return { };
        }

        /// Pulls points `a` and `b` back to `length` apart, each moved by its share of the error.
        void hold(Point* a, Point* b, units::Distance length, f32 share_a, f32 share_b)
        {
            const glm::vec3 apart = b->at - a->at;
            const f32 d = glm::length(apart);
            if (d <= 0 || std::abs(d - length.value) <= length.value * kSlack)
                return;
            const glm::vec3 off = apart * ((d - length.value) / d);
            a->at += off * share_a;
            b->at -= off * share_b;
        }

        /// Pushes `body` out of `touched`, and slows its sliding against them.
        void touch(Body* body, std::span<const Triangle> touched)
        {
            std::vector<Point>& points = body->points;
            const glm::vec3 centre = middle(body);
            glm::vec3 centre_was { };
            for (const Point& p : points)
                centre_was += p.was;
            centre_was /= static_cast<f32>(points.size());

            // 1. The body's faces, each facing out.
            std::array<glm::vec4, kWheelFaces.size()> planes { };
            const std::span<const Face> faces = faces_of(body->shape);
            for (usize f = 0; f < faces.size(); ++f)
            {
                const glm::vec3 a = points[faces[f][0]].at;
                glm::vec3 n = glm::cross(points[faces[f][1]].at - a, points[faces[f][2]].at - a);
                const f32 length = glm::length(n);
                if (length <= 0)
                    continue;
                n /= length;
                if (glm::dot(n, a - centre) < 0)
                    n = -n;
                planes[f] = { n, glm::dot(n, a) };
            }

            // 2. Of each triangle, the part inside the body; their areas weigh the way out and the place pressed.
            glm::vec3 way { };
            glm::vec3 pressed { };
            f32 area = 0;
            for (const Triangle& t : touched)
            {
                glm::vec3 n = glm::cross(t.b - t.a, t.c - t.a);
                const f32 length = glm::length(n);
                if (length <= 0)
                    continue;
                // Facing the side the body came from, so either side of a wall holds it.
                n /= length;
                if (glm::dot(n, centre_was - t.a) < 0)
                    n = -n;
                Polygon cut { .corners = { t.a, t.b, t.c }, .count = 3 };
                Polygon next { };
                for (usize f = 0; f < faces.size() && cut.count >= 3; ++f)
                {
                    const glm::vec3 face_way(planes[f]);
                    next.count = 0;
                    for (usize i = 0; i < cut.count; ++i)
                    {
                        const glm::vec3 a = cut.corners[i];
                        const glm::vec3 b = cut.corners[(i + 1) % cut.count];
                        const f32 da = glm::dot(face_way, a) - planes[f].w;
                        const f32 db = glm::dot(face_way, b) - planes[f].w;
                        if (da <= 0 && next.count < kMostCorners)
                            next.corners[next.count++] = a;
                        if ((da <= 0) != (db <= 0) && next.count < kMostCorners)
                            next.corners[next.count++] = a + (b - a) * (da / (da - db));
                    }
                    cut = next;
                }
                for (usize i = 1; i + 1 < cut.count; ++i)
                {
                    const f32 piece = 0.5f * glm::length(glm::cross(cut.corners[i] - cut.corners[0], cut.corners[i + 1] - cut.corners[0]));
                    way += n * piece;
                    pressed += (cut.corners[0] + cut.corners[i] + cut.corners[i + 1]) * (piece / 3);
                    area += piece;
                }
            }
            if (area <= 0 || glm::length(way) <= 0)
                return;
            body->touching = true;
            way = glm::normalize(way);
            pressed /= area;
            body->hit.value = std::max(body->hit.value, glm::dot(centre_was - centre, way) / kStep.value);

            // 3. How deep it reaches past the surface pressed, less what it may sink in.
            f32 deepest = -std::numeric_limits<f32>::max();
            f32 reach = 0;
            f32 nearest = std::numeric_limits<f32>::max();
            for (const Point& p : points)
            {
                deepest = std::max(deepest, glm::dot(pressed - p.at, way));
                reach = std::max(reach, glm::distance(p.at, centre));
                nearest = std::min(nearest, glm::distance(p.at, pressed));
            }
            const f32 depth = deepest - kAllowance.value;
            if (depth <= 0 || 2 * reach <= nearest)
                return;

            // 4. Each point pressed in stops going further in and slides less by its share of the depth, the few
            // pressed in holding back the whole body; then each is pushed out by its share, the nearest the place
            // pressed most: as a box tips, what it presses on moves towards its lower edge, which then holds it up.
            const auto pressed_in = static_cast<f32>(std::ranges::count_if(points, [&](const Point& p) { return glm::dot(pressed - p.at, way) > 0; }));
            const f32 holding = static_cast<f32>(points.size()) / std::max(pressed_in, 1.0f);
            for (Point& p : points)
            {
                const f32 below = glm::dot(pressed - p.at, way);
                const f32 share = std::clamp(1 / (1 + kTipping * (glm::distance(p.at, pressed) - nearest) / (2 * reach - nearest)), 0.0f, 1.0f);
                if (below > 0)
                {
                    const glm::vec3 moved = p.at - p.was;
                    const f32 into = glm::dot(moved, way);
                    const glm::vec3 sliding = moved - way * into;
                    if (into < 0)
                        p.was += way * into;
                    if (const f32 slide = glm::length(sliding); slide > 0)
                        p.was += sliding * (std::min(slide, body->grip * depth * share * holding) / slide);
                }
                p.at += way * (depth * share);
            }
        }

        /// How much `body` moves: its points' moves over the last step, squared and summed. Its points weigh alike,
        /// so this grows and shrinks as its energy of motion does.
        f32 moving(const Body* body)
        {
            f32 sum = 0;
            for (const Point& p : body->points)
                sum += glm::dot(p.at - p.was, p.at - p.was);
            return sum;
        }
    } // namespace

    void step(std::span<Body* const> bodies, std::span<const Joint> joints, const Surroundings* around, std::vector<Triangle>* near)
    {
        const f32 dt = kStep.value;

        // 1. Each point goes on as far as it went the last step, less its drag, and falls.
        for (Body* body : bodies)
        {
            const f32 keep = 1 - (body->wet ? body->water_drag : body->drag).value * dt;
            const glm::vec3 fall { 0, -units::kGravity.value * body->weight * dt * dt, 0 };
            for (Point& p : body->points)
            {
                const glm::vec3 next = p.at + (p.at - p.was) * keep + fall;
                p.was = p.at;
                p.at = next;
            }
        }

        // 2. Joints pull their points back to their lengths, a few times over, the lighter point the further.
        // Neither they nor what follows may leave a body moving with more energy than it had: pulling a body dented
        // by a landing back into shape would throw it off again. Bodies joined share theirs, as the joints pass it
        // between them; else joints holding a body against the ground would shake it on for ever.
        const auto joined_energy = [&] {
            f32 sum = 0;
            for (const Body* body : bodies)
                sum += moving(body) * body->mass.value / static_cast<f32>(body->points.size());
            return sum;
        };
        const f32 joined_before = joints.empty() ? 0 : joined_energy();
        for (i32 pass = 0; pass < kPasses && !joints.empty(); ++pass)
            for (const Joint& j : joints)
            {
                Body* a = bodies[j.body_a];
                Body* b = bodies[j.body_b];
                const f32 light_a = static_cast<f32>(a->points.size()) / a->mass.value;
                const f32 light_b = static_cast<f32>(b->points.size()) / b->mass.value;
                hold(&a->points[j.point_a], &b->points[j.point_b], j.length, light_a / (light_a + light_b), light_b / (light_a + light_b));
            }

        // 3. Each body's links do the same, its points weighing alike, and it is pushed out of what it touches.
        // shortcut: a body is tested where it ends each step, so a fast one can pass through something thinner than
        // a step's travel; upgrade with tests part way along its step if wrecks are seen through thin walls.
        for (Body* body : bodies)
        {
            const f32 energy_before = moving(body);
            for (i32 pass = 0; pass < kPasses; ++pass)
                for (const Link& link : body->links)
                    hold(&body->points[link.a], &body->points[link.b], link.length, 0.5f, 0.5f);
            glm::vec3 low { std::numeric_limits<f32>::max() };
            glm::vec3 high { -std::numeric_limits<f32>::max() };
            for (const Point& p : body->points)
            {
                low = glm::min(low, p.at);
                high = glm::max(high, p.at);
            }
            near->clear();
            if (around->ground)
                around->ground(low, high, near);
            if (around->standing && body->grace.value <= 0)
                around->standing(low, high, near);
            body->grace.value = std::max(body->grace.value - dt, 0.0f);
            body->touching = false;
            touch(body, *near);
            if (const f32 energy_after = moving(body); energy_after > energy_before && joints.empty())
            {
                const f32 kept = std::sqrt(energy_before / energy_after);
                for (Point& p : body->points)
                    p.was = p.at - (p.at - p.was) * kept;
            }
        }
        if (const f32 joined_after = joints.empty() ? 0 : joined_energy(); joined_after > joined_before)
        {
            const f32 kept = std::sqrt(joined_before / joined_after);
            for (Body* body : bodies)
                for (Point& p : body->points)
                    p.was = p.at - (p.at - p.was) * kept;
        }

        // 4. Under water, it is slowed the more; once every point is slow, it has come to rest.
        for (Body* body : bodies)
        {
            const glm::vec3 centre = middle(body);
            const std::optional<f32> surface = around->water ? around->water({ centre.x, centre.z }) : std::nullopt;
            body->wet = surface && centre.y < *surface;
            const f32 slow = kStill.value * dt;
            const bool still = std::ranges::all_of(body->points, [&](const Point& p) { return glm::dot(p.at - p.was, p.at - p.was) <= slow * slow; });
            body->still.value = still ? body->still.value + dt : 0;
        }
    }

    TriangleSource level_ground(f32 height)
    {
        return [height](glm::vec3 low, glm::vec3 high, std::vector<Triangle>* out) {
            const glm::vec3 a { low.x - 1, height, low.z - 1 }, b { high.x + 1, height, low.z - 1 }, c { low.x - 1, height, high.z + 1 }, d { high.x + 1, height, high.z + 1 };
            out->push_back({ .a = a, .b = b, .c = c });
            out->push_back({ .a = d, .b = c, .c = b });
        };
    }

    void advance(Body* body, units::Seconds seconds, const Surroundings* around)
    {
        body->before = frame_of(body);
        const f32 left = body->owed.value + seconds.value;
        const i32 steps = static_cast<i32>(std::floor(left * kStepsPerSecond));
        body->owed.value = steps > kMostSteps ? 0 : std::max(left - static_cast<f32>(steps) * kStep.value, 0.0f);
        std::vector<Triangle> near;
        const std::array<Body*, 1> alone { body };
        for (i32 s = 0; s < std::min(steps, kMostSteps); ++s)
            step(alone, { }, around, &near);
    }

    void blast(std::span<Body* const> bodies, glm::vec3 centre, units::Distance reach, units::Impulse push)
    {
        constexpr units::Distance kAtCentre { 0.01f }; ///< A point this near the centre has no way out of it to go
        for (Body* body : bodies)
            for (Point& p : body->points)
            {
                const f32 d = glm::distance(p.at, centre);
                if (d >= reach.value || d < kAtCentre.value)
                    continue;
                const f32 gained = (1 - d / reach.value) * push.value / body->mass.value;
                p.was -= (p.at - centre) / d * (gained * kStep.value);
            }
    }

} // namespace rct3::physics
