// SPDX-License-Identifier: GPL-3.0-or-later
#include "physics/ground.hpp"

#include "core/types.hpp"
#include "save/model/world.hpp"

#include <algorithm>
#include <cmath>

namespace rct3::physics
{

    void ground_triangles(const save::model::TerrainGrid* grid, glm::vec3 low, glm::vec3 high, std::vector<Triangle>* out)
    {
        if (grid->empty() || !(grid->tile_size_x > 0) || !(grid->tile_size_z > 0))
            return;
        const auto tile = [&](f32 at, f32 origin, f32 size, i32 count) { return std::clamp(static_cast<i32>(std::floor((at - origin) / size)), 0, count - 1); };
        const i32 col0 = tile(low.x, grid->origin_x, grid->tile_size_x, grid->width);
        const i32 col1 = tile(high.x, grid->origin_x, grid->tile_size_x, grid->width);
        const i32 row0 = tile(low.z, grid->origin_z, grid->tile_size_z, grid->height);
        const i32 row1 = tile(high.z, grid->origin_z, grid->tile_size_z, grid->height);
        for (i32 row = row0; row <= row1; ++row)
            for (i32 col = col0; col <= col1; ++col)
            {
                const auto& c = grid->at(col, row).corners;
                const f32 x0 = grid->origin_x + static_cast<f32>(col) * grid->tile_size_x;
                const f32 z0 = grid->origin_z + static_cast<f32>(row) * grid->tile_size_z;
                const f32 x1 = x0 + grid->tile_size_x;
                const f32 z1 = z0 + grid->tile_size_z;
                const glm::vec3 p0 { x0, c[0], z0 }, p1 { x1, c[1], z0 }, p2 { x0, c[2], z1 }, p3 { x1, c[3], z1 };
                out->push_back({ .a = p0, .b = p1, .c = p2 });
                out->push_back({ .a = p3, .b = p2, .c = p1 });
                // A cliff along each edge where the tile beside stands otherwise: from the one's edge to the other's.
                // Each edge once: those ahead of every tile, and those behind the first.
                const auto wall = [&](glm::vec3 a, glm::vec3 b, f32 beside_a, f32 beside_b) {
                    if (a.y == beside_a && b.y == beside_b)
                        return;
                    const glm::vec3 below_b { b.x, beside_b, b.z };
                    const glm::vec3 below_a { a.x, beside_a, a.z };
                    out->push_back({ .a = a, .b = b, .c = below_b });
                    out->push_back({ .a = a, .b = below_b, .c = below_a });
                };
                if (col + 1 < grid->width)
                    wall(p1, p3, grid->at(col + 1, row).corners[0], grid->at(col + 1, row).corners[2]);
                if (col > 0 && col == col0)
                    wall(p0, p2, grid->at(col - 1, row).corners[1], grid->at(col - 1, row).corners[3]);
                if (row + 1 < grid->height)
                    wall(p2, p3, grid->at(col, row + 1).corners[0], grid->at(col, row + 1).corners[1]);
                if (row > 0 && row == row0)
                    wall(p0, p1, grid->at(col, row - 1).corners[2], grid->at(col, row - 1).corners[3]);
            }
    }

} // namespace rct3::physics
