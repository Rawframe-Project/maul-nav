// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The nearest point's score on hand-built tiles: the height beyond
// the agent's step over a polygon, the distance beside one, and ties; and
// the detail surface's height where its triangles meet or one is
// degenerate.

#include "defs_for.h"
#include "hand_tiles.h"
#include "test_harness.h"

#include "maul-nav/bake.h"
#include "maul-nav/base.h"
#include "maul-nav/navmesh.h"
#include "maul-nav/query.h"

#include <math.h>
#include <stdint.h>

// The hash of the heights along a square's diagonal, the same on every
// platform.
#define DIAGONAL_HASH 0x940dc166358b0af7ull

// A navmesh of one hand tile at (0, 0).
static mnavNavmesh* OneTile(const uint8_t* bytes, size_t size)
{
    mnavBakeDef def = mnavDefaultBakeDef();
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    CHECK(mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success, "created");
    CHECK(mnavNavmesh_StageTile(navmesh, bytes, size).result == mnav_success &&
              mnavNavmesh_Commit(navmesh) == mnav_success,
          "committed");
    return navmesh;
}

static uint32_t NearestPolygon(const mnavNavmesh* navmesh, double x, double y)
{
    mnavNearest n;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){x, y, 5.0}, (mnavVec3){4.0f, 4.0f, 4.0f},
                                  nullptr, &n) == mnav_success,
          "queried");
    return n.polygon.slot != 0 ? n.polygon.polygon : 99;
}

static void TestStepDecidesOverAgainstBeside(void)
{
    // Cells of 0.25 m and 0.125 m; the step is 0.75 m. The low floor ends
    // at x = 10 m, the high one begins at 10.25 m.
    mnavNavmesh* navmesh = OneTile(s_handTwoFloors24, sizeof(s_handTwoFloors24));
    // At the high floor's height (3 m), over the low floor 0.35 m from the
    // high one's edge: the low floor scores (3 - 0.75)^2, the high one
    // 0.35^2 by distance.
    CHECK(NearestPolygon(navmesh, 9.9, 3.0) == 1, "the high floor beside beats one far below");
    // 0.8 m over the low floor: it scores (0.8 - 0.75)^2; the high floor
    // lies 2.2 m up and 0.35 m away.
    CHECK(NearestPolygon(navmesh, 9.9, 0.8) == 0, "the floor within a step below");
    mnavDestroyNavmesh(navmesh);
    // With the high floor 1 m up, 1 m over the low floor 0.65 m from the
    // high floor's edge: the low floor scores (1 - 0.75)^2 = 0.0625 and
    // wins over the high floor's 0.65^2, though its plain distance of 1 m
    // would lose.
    navmesh = OneTile(s_handTwoFloors8, sizeof(s_handTwoFloors8));
    CHECK(NearestPolygon(navmesh, 9.6, 1.0) == 0, "the step, not the distance, scores over");
    // 1.6 m over the low floor, 0.35 m from the high one's edge and 0.6 m
    // above it: (1.6 - 0.75)^2 = 0.7225 loses to 0.35^2 + 0.6^2 = 0.4825.
    CHECK(NearestPolygon(navmesh, 9.9, 1.6) == 1, "beyond the step, the floor beside wins");
    mnavDestroyNavmesh(navmesh);
    // With the high floor 1.25 m up, at its height 0.5 m from its edge:
    // the low floor scores (1.25 - 0.75)^2 = 0.25 and the high one 0.5^2,
    // exactly; the tie goes to the nearer, the high floor at 0.5 m, not
    // the low one 1.25 m below.
    navmesh = OneTile(s_handTwoFloors10, sizeof(s_handTwoFloors10));
    CHECK(NearestPolygon(navmesh, 9.75, 1.25) == 1, "a tie in score goes to the nearer");
    mnavDestroyNavmesh(navmesh);
}

static void TestTieGoesToTheLowerIndex(void)
{
    // Polygon 0 from (10, 0) to (15, 5), 1 from (5, 0) to (10, 5) and 2
    // from (5, 5) to (10, 10), all flat: at their common corner (10, 5)
    // each scores 0 at the same distance, and polygon 0 wins, though the
    // polygon tree splits by x and reaches the two to the west first.
    mnavNavmesh* navmesh = OneTile(s_handEllMirrored, sizeof(s_handEllMirrored));
    CHECK(NearestPolygon(navmesh, 10.0, 0.25) == 0, "the lower index");
    // On the edge between 1 and 2 alone, 1 wins.
    mnavNearest n;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){7.5, 0.25, 5.0}, (mnavVec3){4.0f, 4.0f, 4.0f},
                                  nullptr, &n) == mnav_success &&
              n.polygon.slot != 0 && n.polygon.polygon == 1,
          "the lower index of two");
    mnavDestroyNavmesh(navmesh);
}

// A navmesh of one hand tile holding one square, and its polygon.
static mnavNavmesh* OneSquare(const uint8_t* bytes, size_t size, mnavPolygonId* polygonOut)
{
    mnavBakeDef def = mnavDefaultBakeDef();
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    CHECK(mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success, "created");
    CHECK(mnavNavmesh_StageTile(navmesh, bytes, size).result == mnav_success &&
              mnavNavmesh_Commit(navmesh) == mnav_success,
          "committed");
    mnavNearest n;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){1.0, 0.0, 1.0}, (mnavVec3){1.0f, 4.0f, 1.0f},
                                  nullptr, &n) == mnav_success &&
              n.polygon.slot != 0,
          "found");
    *polygonOut = n.polygon;
    return navmesh;
}

static void TestHeightsOnADiagonal(void)
{
    // A square's two detail triangles meet on its diagonal, where their
    // heights differ by rounding only. A point there takes the first
    // triangle's, also where rounding puts it a hair inside the second:
    // the same heights, bit for bit, as scanning every triangle gives.
    mnavPolygonId polygon;
    mnavNavmesh* navmesh = OneSquare(s_handSlopedSquare, sizeof(s_handSlopedSquare), &polygon);
    uint64_t hash = MNAV_HASH_INIT;
    int32_t off = 0;
    for (int32_t i = 0; i <= 1000; ++i)
    {
        double t = (double)i / 1000.0;
        double height = 0.0;
        CHECK(mnavPolygon_GetHeight(navmesh, polygon, t * 20.0, t * 12.0, &height) == mnav_success,
              "a height");
        off += fabs(height - (3.0 + t * (1.0 - 3.0)) * 0.125) < 1e-9 ? 0 : 1;
        hash = mnavHash64(hash, &height, (int64_t)sizeof(height));
    }
    printf("DIAGONAL_HASH=%016llx\n", (unsigned long long)hash);
    CHECK(off == 0, "on the diagonal's line");
    CHECK(hash == DIAGONAL_HASH, "the pinned hash");
    mnavDestroyNavmesh(navmesh);
}

static void TestDegenerateTriangle(void)
{
    // A detail triangle of no area, as a tile from elsewhere may hold,
    // gives no height: a point on its line takes the next triangle's.
    mnavPolygonId polygon;
    mnavNavmesh* navmesh =
        OneSquare(s_handDegenerateSquare, sizeof(s_handDegenerateSquare), &polygon);
    int32_t off = 0;
    for (int32_t i = 0; i <= 100; ++i)
    {
        double t = (double)i / 100.0;
        double height = 0.0;
        CHECK(mnavPolygon_GetHeight(navmesh, polygon, t * 10.0, t * 10.0, &height) == mnav_success,
              "a height");
        off += fabs(height - t * 8.0 * 0.125) < 1e-9 ? 0 : 1;
    }
    CHECK(off == 0, "the next triangle's");
    mnavDestroyNavmesh(navmesh);
}

int main(void)
{
    TestStepDecidesOverAgainstBeside();
    TestTieGoesToTheLowerIndex();
    TestHeightsOnADiagonal();
    TestDegenerateTriangle();
    return s_failures == 0 ? 0 : 1;
}
