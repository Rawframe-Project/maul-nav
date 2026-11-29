// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The funnel on portals written by hand: a start on a portal
// passes it over, as on a seam; a start on a portal's line beyond its
// ends does not, and the path turns at the near end; a start at a vertex
// several portals meet at passes them all over. Weighing costs, a path
// that crosses from a cheap polygon into a dear one bends where it costs
// least, as light does; one whose polygons all cost the same is the
// plain pull, bit for bit.
//
// White-box: the portals are written by hand, since no hand tile gives
// the second case. Hand tiles link squares only along whole shared
// edges, so a start beyond a portal's end shares that end with an
// earlier portal, and the funnel turns there whether or not the start's
// projection onto the portal is clamped. Here it is the only portal.

#include "funnel.h"
#include "query.h"
#include "test_harness.h"

#include "maul-nav/base.h"
#include "maul-nav/query.h"

#include <math.h>
#include <stdint.h>

static mnavPos3 At(double x, double z)
{
    return (mnavPos3){x, 0.0, z};
}

// Pulls a start, portals given as (left, right) pairs and an end, the
// start's polygon at cost start and portal k leading into a polygon at
// costs[k], or all at 0, by length, when costs is NULL; returns the
// points.
static int32_t PullCosted(mnavQuery* query, mnavPos3 start, const mnavPos3 (*ends)[2],
                          int32_t count, mnavPos3 end, float startCost, const float* costs)
{
    int32_t n = 0;
    query->portals[n++] = (mnavPortal){start, start, -1, startCost};
    for (int32_t k = 0; k < count; ++k)
    {
        float cost = costs != nullptr ? costs[k] : 0.0f;
        query->portals[n++] = (mnavPortal){ends[k][0], ends[k][1], -1, cost};
    }
    query->portals[n++] = (mnavPortal){end, end, -1, 0.0f};
    int32_t links = 0;
    return mnavPullPortals(query, nullptr, n, costs != nullptr, &links);
}

static int32_t PullThrough(mnavQuery* query, mnavPos3 start, const mnavPos3 (*ends)[2],
                           int32_t count, mnavPos3 end)
{
    return PullCosted(query, start, ends, count, end, 0.0f, nullptr);
}

// How the cost of a way from (0, 5) to (10, -5) through (x, 0) changes
// with x, at 1 per meter north of z = 0 and dear south of it.
static double Slope(double x, double dear)
{
    return x / sqrt(x * x + 25.0) - dear * (10.0 - x) / sqrt((10.0 - x) * (10.0 - x) + 25.0);
}

static bool IsAt(mnavPos3 p, double x, double z)
{
    return p.x == x && p.z == z;
}

int main(void)
{
    mnavQueryDef def = mnavDefaultQueryDef();
    mnavQuery* query = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_success, "query");
    // Walking south (-z), a walker's left is +x. A seam along z = 0 from
    // x = 0 to 10, the start on it and the end on it too.
    const mnavPos3 seam[1][2] = {{At(10, 0), At(0, 0)}};
    int32_t n = PullThrough(query, At(6, 0), seam, 1, At(2, 0));
    CHECK(n == 2 && IsAt(query->points[0], 6, 0) && IsAt(query->points[1], 2, 0),
          "on the seam: straight along it");
    // The start on the portal's line, short of its ends: the way south
    // passes through the portal, round its near end.
    const mnavPos3 gap[1][2] = {{At(4, 0), At(2, 0)}};
    n = PullThrough(query, At(0, 0), gap, 1, At(3, -2));
    CHECK(n == 3 && IsAt(query->points[1], 2, 0) && IsAt(query->points[2], 3, -2),
          "beside the portal's line: round its end");
    // A start at a vertex three portals meet at, fanning round it.
    const mnavPos3 fan[3][2] = {
        {At(0, 0), At(-2, -1)}, {At(0, 0), At(-1, -2)}, {At(0, 0), At(1, -2)}};
    n = PullThrough(query, At(0, 0), fan, 3, At(0.5, -3));
    CHECK(n == 2 && IsAt(query->points[1], 0.5, -3), "at a fan's vertex: straight out");
    // From (0, 5) north of a wide edge along z = 0 to (10, -5) south of
    // it, at 1 per meter north and 4 south: by length straight, through
    // (5, 0); weighing costs, through the point of the edge where the
    // cost's slope is 0, nearer the end, shortening the dear leg.
    const mnavPos3 south[1][2] = {{At(20, 0), At(-20, 0)}};
    const float dear[1] = {4.0f};
    n = PullCosted(query, At(0, 5), south, 1, At(10, -5), 1.0f, dear);
    CHECK(n == 3 && query->points[1].z == 0.0 && fabs(Slope(query->points[1].x, 4.0)) < 1e-6 &&
              query->points[1].x > 5.0 && IsAt(query->points[2], 10, -5),
          "into a dear polygon: bent where the cost is least");
    // The other way, out of the dear polygon into the cheap one: the
    // same bend.
    const mnavPos3 north[1][2] = {{At(-20, 0), At(20, 0)}};
    const float cheap[1] = {1.0f};
    n = PullCosted(query, At(10, -5), north, 1, At(0, 5), 4.0f, cheap);
    CHECK(n == 3 && query->points[1].z == 0.0 && fabs(Slope(query->points[1].x, 4.0)) < 1e-6,
          "out of a dear polygon: bent where the cost is least");
    // Both polygons at the same cost: the plain pull.
    const float same[1] = {3.0f};
    n = PullCosted(query, At(0, 5), south, 1, At(10, -5), 3.0f, same);
    CHECK(n == 2 && IsAt(query->points[0], 0, 5) && IsAt(query->points[1], 10, -5),
          "one cost throughout: the plain pull");
    mnavDestroyQuery(query);
    return s_failures == 0 ? 0 : 1;
}
