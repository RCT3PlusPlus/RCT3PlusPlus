// SPDX-License-Identifier: GPL-3.0-or-later
//
// The park's land as triangles a body can touch (world.hpp): two to a tile, split as the land is drawn, and a wall
// down each cliff, where a tile's edge stands higher than its neighbour's beside it.
#pragma once

#include "math/glm.hpp"
#include "physics/world.hpp"
#include "save/model/world.hpp"

#include <vector>

namespace rct3::physics
{

    /// Adds to `out` the land of `grid` under the box `low` to `high`, and the cliff walls along those tiles' edges.
    void ground_triangles(const save::model::TerrainGrid* grid, glm::vec3 low, glm::vec3 high, std::vector<Triangle>* out);

} // namespace rct3::physics
