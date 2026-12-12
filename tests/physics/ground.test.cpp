// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/ground.hpp"

#include "core/types.hpp"
#include "physics/body.hpp"
#include "physics/world.hpp"
#include "save/model/world.hpp"

#include <array>
#include <doctest/doctest.h>
#include <vector>

using namespace rct3;
using namespace rct3::physics;

namespace
{
    /// Two tiles 4 m across side by side along x: the first level at 0, the second a cliff 4 m higher.
    save::model::TerrainGrid cliff()
    {
        save::model::TerrainGrid grid { .width = 2, .height = 1, .tile_size_x = 4, .tile_size_z = 4 };
        grid.cells = { { .corners = { 0, 0, 0, 0 } }, { .corners = { 4, 4, 4, 4 } } };
        return grid;
    }
} // namespace

TEST_CASE("the land is two triangles a tile, and a wall down a cliff")
{
    const save::model::TerrainGrid grid = cliff();
    std::vector<Triangle> out;
    ground_triangles(&grid, { 1, 0, 1 }, { 2, 1, 2 }, &out);
    CHECK(out.size() == 4); // Its two, and the wall along its edge
    out.clear();
    ground_triangles(&grid, { 1, 0, 1 }, { 6, 1, 2 }, &out);
    CHECK(out.size() == 6); // Both tiles', the wall once
    out.clear();
    ground_triangles(&grid, { 5, 0, 1 }, { 6, 5, 2 }, &out);
    CHECK(out.size() == 4); // From the high side, the same wall
}

TEST_CASE("a box dropped on a cliff's edge ends below it, never inside it")
{
    const save::model::TerrainGrid grid = cliff();
    const Surroundings around { .ground = [&](glm::vec3 low, glm::vec3 high, std::vector<Triangle>* out) { ground_triangles(&grid, low, high, out); } };
    Body body = box({ 3.8f, 6, 2 }, { 1, 0, 0, 0 }, { 0.5f, 0.5f, 0.5f }, { 1000 });
    body.grip = 0.3f;
    std::vector<Triangle> near;
    const std::array<Body*, 1> alone { &body };
    bool inside = false;
    for (i32 s = 0; s < 300; ++s)
    {
        step(alone, { }, &around, &near);
        const glm::vec3 at = middle(&body);
        inside = inside || (at.x > 4.1f && at.y < 3.6f);
    }
    CHECK_FALSE(inside);
    CHECK(middle(&body).x < 4);
    CHECK(middle(&body).y < 1);
}
