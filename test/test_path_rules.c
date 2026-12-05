// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The path's rules on hand-built tiles: the funnel's corners, and
// the search's ties. Cells are 0.25 m; heights are 0.
//
// The suite reads its tiles stored (hand_tiles.h). Its dense form,
// test_path_rules_dense (TEST_DENSE_WHITEBOX), builds every layout of
// HandLayout with hand_tile.h, which reaches src/.

#if defined(TEST_DENSE_WHITEBOX)
#include "dense.h"
#include "hand_tile.h"

#include <stdlib.h>
#endif
#include "defs_for.h"
#include "hand_tiles.h"
#include "test_harness.h"

#include "maul-nav/bake.h"
#include "maul-nav/base.h"
#include "maul-nav/navmesh.h"
#include "maul-nav/query.h"

#include <stdint.h>

// A navmesh of hand tiles (hand_tiles.h) at (0, 0) and, when given, (1, 0).
static mnavNavmesh* Make(const uint8_t* first, size_t firstSize, const uint8_t* second,
                         size_t secondSize)
{
    mnavBakeDef def = mnavDefaultBakeDef();
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    CHECK(mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success, "created");
    CHECK(mnavNavmesh_StageTile(navmesh, first, firstSize).result == mnav_success, "first staged");
    if (second != nullptr)
    {
        CHECK(mnavNavmesh_StageTile(navmesh, second, secondSize).result == mnav_success,
              "second staged");
    }
    CHECK(mnavNavmesh_Commit(navmesh) == mnav_success, "committed");
    return navmesh;
}

static mnavNearest On(const mnavNavmesh* navmesh, double x, double z)
{
    mnavNearest n;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){x, 0.0, z}, (mnavVec3){0.1f, 1.0f, 0.1f},
                                  nullptr, &n) == mnav_success &&
              n.over,
          "on a polygon");
    return n;
}

static mnavPath Walk(mnavQuery* query, const mnavNavmesh* navmesh, double x0, double z0, double x1,
                     double z1)
{
    mnavNearest a = On(navmesh, x0, z0);
    mnavNearest b = On(navmesh, x1, z1);
    mnavPath path = {0};
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                             &path) == mnav_success &&
              path.end == mnav_pathFound,
          "found");
    return path;
}

static bool At(const mnavPath* path, int32_t i, double x, double z)
{
    return i < path->pointCount && path->points[i].x == x && path->points[i].z == z &&
           path->points[i].y == 0.0;
}

static mnavQuery* MakeQuery(int32_t nodes)
{
    mnavQueryDef def = mnavDefaultQueryDef();
    def.limits.nodes = nodes;
    mnavQuery* query = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_success, "query");
    return query;
}

static void TestStraightWhereTheCorridorAllows(void)
{
    // A row of four squares, then an L whose line clears its corner.
    mnavNavmesh* navmesh = Make(s_handRowFromOrigin, sizeof(s_handRowFromOrigin), nullptr, 0);
    mnavQuery* query = MakeQuery(256);
    mnavPath path = Walk(query, navmesh, 1.0, 2.5, 19.0, 2.5);
    CHECK(path.polygonCount == 4 && path.pointCount == 2 && At(&path, 0, 1.0, 2.5) &&
              At(&path, 1, 19.0, 2.5),
          "a straight line down the row");
    mnavDestroyNavmesh(navmesh);
    navmesh = Make(s_handEll, sizeof(s_handEll), nullptr, 0);
    path = Walk(query, navmesh, 1.0, 1.0, 9.0, 6.0);
    CHECK(path.polygonCount == 3 && path.pointCount == 2, "the line clears the corner");
    // Toward (6, 9) the line would cross the wall at x = 5 above z = 5.
    path = Walk(query, navmesh, 1.0, 1.0, 6.0, 9.0);
    CHECK(path.pointCount == 3 && At(&path, 1, 5.0, 5.0) && At(&path, 2, 6.0, 9.0),
          "one corner, at the L's inner corner");
    // Back the other way, the same corner.
    path = Walk(query, navmesh, 6.0, 9.0, 1.0, 1.0);
    CHECK(path.pointCount == 3 && At(&path, 1, 5.0, 5.0), "the same corner back");
    mnavDestroyNavmesh(navmesh);
    // The L mirrored, so the corner falls on the funnel's other side.
    navmesh = Make(s_handEllMirrored, sizeof(s_handEllMirrored), nullptr, 0);
    path = Walk(query, navmesh, 14.0, 1.0, 9.0, 9.0);
    CHECK(path.pointCount == 3 && At(&path, 1, 10.0, 5.0), "the mirrored corner");
    path = Walk(query, navmesh, 9.0, 9.0, 14.0, 1.0);
    CHECK(path.pointCount == 3 && At(&path, 1, 10.0, 5.0), "the mirrored corner back");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestAroundAnObstacle(void)
{
    // A U round the cells (20, 0) to (40, 20): two corners, both ways.
    mnavNavmesh* navmesh = Make(s_handU, sizeof(s_handU), nullptr, 0);
    mnavQuery* query = MakeQuery(256);
    mnavPath path = Walk(query, navmesh, 2.5, 1.0, 12.5, 1.0);
    CHECK(path.polygonCount == 5 && path.pointCount == 4 && At(&path, 1, 5.0, 5.0) &&
              At(&path, 2, 10.0, 5.0),
          "over the obstacle's two near corners");
    path = Walk(query, navmesh, 12.5, 1.0, 2.5, 1.0);
    CHECK(path.pointCount == 4 && At(&path, 1, 10.0, 5.0) && At(&path, 2, 5.0, 5.0), "and back");
    mnavDestroyNavmesh(navmesh);
    // The U mirrored, the obstacle above: the corners change sides.
    navmesh = Make(s_handN, sizeof(s_handN), nullptr, 0);
    path = Walk(query, navmesh, 2.5, 9.0, 12.5, 9.0);
    CHECK(path.pointCount == 4 && At(&path, 1, 5.0, 5.0) && At(&path, 2, 10.0, 5.0),
          "under the obstacle's two near corners");
    path = Walk(query, navmesh, 12.5, 9.0, 2.5, 9.0);
    CHECK(path.pointCount == 4 && At(&path, 1, 10.0, 5.0) && At(&path, 2, 5.0, 5.0),
          "and back under");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestAcrossATileSide(void)
{
    // A square on tile (0, 0)'s +X side meets two on tile (1, 0)'s -X side;
    // the second of them reaches past the first's end, so the way bends at
    // the first's corner on the side, (32, 10).
    mnavNavmesh* navmesh = Make(s_handSideWest, sizeof(s_handSideWest), s_handSideEastPair,
                                sizeof(s_handSideEastPair));
    mnavQuery* query = MakeQuery(256);
    mnavPath path = Walk(query, navmesh, 26.0, 1.0, 33.0, 18.0);
    CHECK(path.polygonCount == 3 && path.pointCount == 3 && At(&path, 1, 32.0, 10.0),
          "the corner where the tiles' polygons part");
    path = Walk(query, navmesh, 33.0, 18.0, 26.0, 1.0);
    CHECK(path.pointCount == 3 && At(&path, 1, 32.0, 10.0), "the same corner back");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestShortOfTheEnd(void)
{
    // Out of nodes in the U, the path ends where the search stood on the
    // last edge it crossed toward the end.
    mnavNavmesh* navmesh = Make(s_handU, sizeof(s_handU), nullptr, 0);
    mnavQuery* query = MakeQuery(3);
    mnavNearest a = On(navmesh, 2.5, 1.0);
    mnavNearest b = On(navmesh, 12.5, 1.0);
    mnavPath path = {0};
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                             &path) == mnav_success,
          "searched");
    // Three nodes reach the edge into the third square, at x = 5 from
    // z = 5 to 10. The nodes past the start both stand toward the end at
    // the corner (5, 5), as far from it at the same cost, so the one made
    // first, in the second square, ends the path.
    CHECK(path.end == mnav_pathOutOfNodes && path.polygonCount == 2 && path.pointCount == 2 &&
              At(&path, 1, 5.0, 5.0),
          "to the corner nearest the end, in the second square");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

// How the search from square 0 of layout 0 ends for square 8, which no
// way reaches, under a length limit.
static mnavPathEnd EndPastSquare0(float limit)
{
    mnavNavmesh* navmesh = Make(s_handLayout0, sizeof(s_handLayout0), nullptr, 0);
    mnavQuery* query = MakeQuery(256);
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){256, limit}) == mnav_success,
          "bounded");
    mnavNearest a = On(navmesh, 2.5, 2.5);
    mnavNearest b = On(navmesh, 2.5, 12.5);
    mnavPath path = {0};
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                             &path) == mnav_success,
          "searched");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
    return path.end;
}

static void TestAWayCutToAClosedNodeCounts(void)
{
    // Round the layout's loop, the longest way the search tries leads to a
    // node already closed, 31.7 m to 31.75 m with the way on to the end.
    // It opens nothing, but a limit under it cuts it, and the search says
    // so; a limit past it cuts nothing, and the search stopped only at the
    // tile's sides, with no tile across.
    CHECK(EndPastSquare0(31.5f) == mnav_pathTooLong, "31.5 m: the way to the closed node cut");
    CHECK(EndPastSquare0(32.0f) == mnav_pathNotLoaded, "32 m: no way cut");
}

// The fewest nodes with which a search reaches its end.
static int32_t FewestNodes(const mnavNavmesh* navmesh, double x0, double z0, double x1, double z1)
{
    mnavNearest a = On(navmesh, x0, z0);
    mnavNearest b = On(navmesh, x1, z1);
    for (int32_t nodes = 1; nodes <= 1024; ++nodes)
    {
        mnavQuery* query = MakeQuery(nodes);
        mnavPath path = {0};
        CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                                 &path) == mnav_success,
              "searched");
        mnavDestroyQuery(query);
        if (path.end == mnav_pathFound)
        {
            return nodes;
        }
    }
    return -1;
}

static void TestTiesGoToTheNodeMadeFirst(void)
{
    // A 4 by 4 grid of squares: from corner to corner, many ways cost the
    // same, and the ties decide the work and the corridor.
    mnavNavmesh* navmesh = Make(s_handGrid4FromOrigin, sizeof(s_handGrid4FromOrigin), nullptr, 0);
    int32_t diagonal = FewestNodes(navmesh, 2.5, 2.5, 17.5, 17.5);
    int32_t across = FewestNodes(navmesh, 2.5, 2.5, 17.5, 2.5);
    mnavQuery* query = MakeQuery(256);
    mnavPath path = Walk(query, navmesh, 2.5, 2.5, 17.5, 17.5);
    uint64_t corridor = mnavHash64(MNAV_HASH_INIT, path.polygons,
                                   path.polygonCount * (int64_t)sizeof(mnavPolygonId));
    printf("TIES diagonal=%d across=%d corridor=%016llx\n", diagonal, across,
           (unsigned long long)corridor);
    CHECK(diagonal == 30 && across == 8 && corridor == 0x564019609892cfd3ull, "the pinned ties");
    CHECK(path.pointCount == 2, "a straight line through the grid");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

// The layouts hand_tiles.h stores, of the first HAND_LAYOUT_COUNT of
// HandLayout (hand_tile.h). Layouts 0, 10 and 31 fail every funnel and
// search mutant the first 60 fail, and reach every line and branch of the
// funnel and the search they reach.
typedef struct StoredLayout
{
    int32_t layout;
    const uint8_t* bytes;
    size_t size;
    // Bit i for the square at (i % 4, i / 4).
    uint32_t kept;
} StoredLayout;

static const StoredLayout s_layouts[3] = {
    {0, s_handLayout0, sizeof(s_handLayout0), s_handLayout0Squares},
    {10, s_handLayout10, sizeof(s_handLayout10), s_handLayout10Squares},
    {31, s_handLayout31, sizeof(s_handLayout31), s_handLayout31Squares}};

// Walks a layout's tile between every pair of centers of the squares kept,
// in the order of their bits: corners fall exactly on the lines between
// other corners, on both sides of the funnel. Hashes the straight paths
// into hash and counts those found.
static void WalkLayout(mnavQuery* query, const uint8_t* tile, size_t size, uint32_t kept,
                       uint64_t* hash, int32_t* found)
{
    double centers[16][2];
    int32_t count = 0;
    for (int32_t i = 0; i < 16; ++i)
    {
        if ((kept >> i & 1u) != 0)
        {
            centers[count][0] = (i % 4) * 5.0 + 2.5;
            centers[count][1] = (i / 4) * 5.0 + 2.5;
            count += 1;
        }
    }
    mnavNavmesh* navmesh = Make(tile, size, nullptr, 0);
    for (int32_t a = 0; a < count; ++a)
    {
        for (int32_t b = 0; b < count; ++b)
        {
            mnavNearest from = On(navmesh, centers[a][0], centers[a][1]);
            mnavNearest to = On(navmesh, centers[b][0], centers[b][1]);
            mnavPath path = {0};
            CHECK(mnavQuery_FindPath(query, navmesh, from.polygon, from.point, to.polygon, to.point,
                                     nullptr, &path) == mnav_success,
                  "searched");
            *found += path.end == mnav_pathFound ? 1 : 0;
            *hash = mnavHash64(*hash, path.points, path.pointCount * (int64_t)sizeof(mnavPos3));
        }
    }
    mnavDestroyNavmesh(navmesh);
}

// The hash of the straight paths through the stored layouts.
#define LAYOUTS_HASH 0xdd0a5a097c873641ull

static void TestLayoutsArePinned(void)
{
    uint64_t hash = MNAV_HASH_INIT;
    int32_t found = 0;
    mnavQuery* query = MakeQuery(256);
    for (int32_t l = 0; l < 3; ++l)
    {
        WalkLayout(query, s_layouts[l].bytes, s_layouts[l].size, s_layouts[l].kept, &hash, &found);
    }
    printf("LAYOUTS_HASH=%016llx found=%d\n", (unsigned long long)hash, found);
    CHECK(hash == LAYOUTS_HASH, "the pinned hash");
    mnavDestroyQuery(query);
}

#if defined(TEST_DENSE_WHITEBOX)
// The hash of the straight paths through all HAND_LAYOUT_COUNT layouts, as
// the suite pinned it while it built them all.
#define EVERY_LAYOUT_HASH 0x17c7dfdd38443abdull

static void TestEveryLayoutIsPinned(void)
{
    // Every layout built as test_hand_tiles.c builds the stored ones, and
    // those stored the same byte for byte: the plain form's layouts are a
    // subset of these.
    static uint8_t bytes[1 << 16];
    uint64_t hash = MNAV_HASH_INIT;
    int32_t found = 0;
    int32_t stored = 0;
    mnavQuery* query = MakeQuery(256);
    for (int32_t k = 0; k < HAND_LAYOUT_COUNT; ++k)
    {
        HandSquare squares[HAND_SQUARES];
        uint32_t kept = 0;
        int32_t count = HandLayout(k, squares, &kept);
        size_t size = HandTileBytes(bytes, 0, squares, count);
        for (int32_t l = 0; l < 3; ++l)
        {
            if (s_layouts[l].layout == k)
            {
                CHECK(size == s_layouts[l].size && memcmp(bytes, s_layouts[l].bytes, size) == 0 &&
                          kept == s_layouts[l].kept,
                      "the stored layout");
                stored += 1;
            }
        }
        // Staged from a copy of exactly its length, so AddressSanitizer
        // sees an overread.
        uint8_t* tile = malloc(size);
        CHECK(tile != nullptr, "allocated");
        memcpy(tile, bytes, size);
        WalkLayout(query, tile, size, kept, &hash, &found);
        free(tile);
    }
    printf("EVERY_LAYOUT_HASH=%016llx found=%d\n", (unsigned long long)hash, found);
    CHECK(stored == 3, "every stored layout among them");
    CHECK(hash == EVERY_LAYOUT_HASH, "the pinned hash");
    mnavDestroyQuery(query);
}
#endif

int main(int argc, char** argv)
{
#if defined(TEST_DENSE_WHITEBOX)
    if (!ReadDense(argc, argv))
    {
        return 2;
    }
#else
    if (argc > 1)
    {
        printf("unknown arguments: none; the dense form is test_path_rules_dense\n");
        return 2;
    }
    (void)argv;
#endif
    TestStraightWhereTheCorridorAllows();
    TestAroundAnObstacle();
    TestAcrossATileSide();
    TestShortOfTheEnd();
    TestAWayCutToAClosedNodeCounts();
    TestTiesGoToTheNodeMadeFirst();
    TestLayoutsArePinned();
#if defined(TEST_DENSE_WHITEBOX)
    if (s_dense)
    {
        TestEveryLayoutIsPinned();
    }
#endif
    return s_failures == 0 ? 0 : 1;
}
