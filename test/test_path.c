// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The path search: corridors, costs, how a search ends, and its
// named limits.

#include "counting_allocator.h"
#include "defs_for.h"
#include "hand_tiles.h"
#include "test_harness.h"
#include "world.h"

#include "maul-nav/bake.h"
#include "maul-nav/base.h"
#include "maul-nav/hierarchy.h"
#include "maul-nav/navflow.h"
#include "maul-nav/navmesh.h"
#include "maul-nav/query.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// The hash of a set of searches' results, the same on every platform.
#define SEARCH_HASH 0x8ebd2cdfb5687e2cull

static mnavNavmesh* Load(const int32_t* tiles, int32_t count)
{
    mnavBakeDef def = mnavDefaultBakeDef();
    // Tests here replace loaded tiles.
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    meshDef.tier = mnav_tierDynamic;
    CHECK(mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success, "created");
    for (int32_t t = 0; t < count; ++t)
    {
        CHECK(mnavNavmesh_StageTile(navmesh, s_tiles[tiles[t]], s_sizes[tiles[t]]).result ==
                  mnav_success,
              "staged");
    }
    CHECK(mnavNavmesh_Commit(navmesh) == mnav_success, "committed");
    return navmesh;
}

static mnavNavmesh* LoadAll(void)
{
    const int32_t all[4] = {0, 1, 2, 3};
    return Load(all, 4);
}

static mnavQuery* MakeQuery(int32_t nodes, float length)
{
    mnavQueryDef def = mnavDefaultQueryDef();
    def.limits.nodes = nodes;
    def.limits.pathLength = length;
    mnavQuery* query = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_success, "query made");
    return query;
}

static mnavNearest On(const mnavNavmesh* navmesh, double x, double y, double z)
{
    mnavNearest n;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){x, y, z}, (mnavVec3){2.0f, 2.0f, 2.0f},
                                  nullptr, &n) == mnav_success &&
              n.polygon.slot != 0,
          "on the navmesh");
    return n;
}

static mnavPath Search(mnavQuery* query, const mnavNavmesh* navmesh, mnavNearest a, mnavNearest b)
{
    mnavPath path = {0};
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                             &path) == mnav_success,
          "searched");
    return path;
}

static bool SameId(mnavPolygonId a, mnavPolygonId b)
{
    return a.slot == b.slot && a.generation == b.generation && a.polygon == b.polygon;
}

// Whether each of the path's polygons is joined to the one before by an
// edge or a link: mnavNavmesh_CheckCorridor counts them all.
static bool Connected(const mnavNavmesh* navmesh, const mnavPath* path)
{
    static mnavPolygonId buffer[8192];
    mnavCorridor corridor;
    int32_t valid = -1;
    CHECK(mnavResetCorridor(&corridor, buffer, 8192, path->polygons[0], path->points[0]) ==
                  mnav_success &&
              mnavSetCorridor(&corridor, path) == mnav_success &&
              mnavNavmesh_CheckCorridor(navmesh, &corridor, nullptr, &valid) == mnav_success,
          "checked");
    return valid == path->polygonCount;
}

static double Length(mnavPos3 a, mnavPos3 b)
{
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

// Whether the straight path stays on the navmesh, sampled every 0.25 m, to
// within a nanometer, and is no longer than the way the search costed.
static bool Walkable(const mnavNavmesh* navmesh, const mnavPath* path)
{
    double length = 0.0;
    for (int32_t i = 0; i + 1 < path->pointCount; ++i)
    {
        mnavPos3 a = path->points[i];
        mnavPos3 b = path->points[i + 1];
        double d = Length(a, b);
        length += d;
        int32_t steps = (int32_t)(d / 0.25) + 1;
        for (int32_t k = 0; k <= steps; ++k)
        {
            double t = (double)k / steps;
            mnavPos3 p = {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)};
            // Segments along walls touch the navmesh's edge, where
            // rounding leaves samples a few ulps outside.
            mnavNearest n;
            if (mnavNavmesh_FindNearest(navmesh, p, (mnavVec3){0.5f, 1.0f, 0.5f}, nullptr, &n) !=
                    mnav_success ||
                n.polygon.slot == 0 || hypot(p.x - n.point.x, p.z - n.point.z) > 1.0e-9)
            {
                return false;
            }
        }
    }
    return length <= path->cost + 1.0e-9;
}

static double Straight(mnavNearest a, mnavNearest b)
{
    double dx = a.point.x - b.point.x;
    double dy = a.point.y - b.point.y;
    double dz = a.point.z - b.point.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

static void TestAcrossTheWorld(void)
{
    mnavNavmesh* navmesh = LoadAll();
    mnavQuery* query = MakeQuery(8192, 1000.0f);
    mnavNearest a = On(navmesh, 2.0, 0.0, 2.0);
    mnavNearest b = On(navmesh, 62.0, 0.0, 62.0);
    mnavPath path = Search(query, navmesh, a, b);
    CHECK(path.end == mnav_pathFound, "found");
    CHECK(path.polygonCount > 2 && SameId(path.polygons[0], a.polygon) &&
              SameId(path.polygons[path.polygonCount - 1], b.polygon),
          "from the start polygon to the end polygon");
    CHECK(Connected(navmesh, &path), "each polygon next to the one before");
    CHECK(path.pointCount >= 2 && path.points[0].x == a.point.x &&
              path.points[path.pointCount - 1].z == b.point.z && Walkable(navmesh, &path),
          "a straight path from start to end, on the navmesh");
    double straight = Straight(a, b);
    CHECK(path.cost >= straight && path.cost < straight * 1.15, "close to the straight line");
    // The way back is as close to the straight line. Its cost need not be
    // the same: a node stands on its portal toward the end, so the two
    // searches walk through other points.
    mnavPath back = Search(query, navmesh, b, a);
    CHECK(back.end == mnav_pathFound && back.cost >= straight && back.cost < straight * 1.15,
          "back, close to the straight line");
    // On one polygon, the straight line.
    mnavNearest c = On(navmesh, 2.5, 0.0, 2.0);
    mnavPath same = Search(query, navmesh, a, c);
    CHECK(same.end == mnav_pathFound && same.polygonCount == 1 && same.cost == Straight(a, c),
          "one polygon");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestLimitsEndTheSearch(void)
{
    mnavNavmesh* navmesh = LoadAll();
    mnavNearest a = On(navmesh, 2.0, 0.0, 2.0);
    mnavNearest b = On(navmesh, 62.0, 0.0, 62.0);
    mnavQuery* query = MakeQuery(6, 1000.0f);
    mnavPath path = Search(query, navmesh, a, b);
    CHECK(path.end == mnav_pathOutOfNodes, "out of nodes");
    CHECK(path.polygonCount >= 1 && SameId(path.polygons[0], a.polygon) &&
              !SameId(path.polygons[path.polygonCount - 1], b.polygon),
          "a corridor toward the end");
    mnavDestroyQuery(query);
    query = MakeQuery(8192, 40.0f);
    path = Search(query, navmesh, a, b);
    CHECK(path.end == mnav_pathTooLong && path.polygonCount >= 1, "past the length");
    mnavDestroyQuery(query);
    // The limit bounds the whole way through a node, not the way so far:
    // with the end 84 m off no node opens, so a few nodes are enough.
    query = MakeQuery(2, 40.0f);
    path = Search(query, navmesh, a, b);
    CHECK(path.end == mnav_pathTooLong && path.polygonCount == 1, "nothing opened");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static bool SameLimits(mnavSearchLimits a, int32_t nodes, float pathLength)
{
    return a.nodes == nodes && a.pathLength == pathLength;
}

static void TestSearchLimitsBoundEachSearch(void)
{
    // One context of 8192 nodes and 1000 m searches as a context made with
    // the bounds it is given, and as before once they are restored.
    mnavNavmesh* navmesh = LoadAll();
    mnavNearest a = On(navmesh, 2.0, 0.0, 2.0);
    mnavNearest b = On(navmesh, 62.0, 0.0, 62.0);
    mnavQuery* query = MakeQuery(8192, 1000.0f);
    CHECK(SameLimits(mnavQuery_GetSearchLimits(query), 8192, 1000.0f),
          "a new context: its full limits");
    // Across the world takes 18 nodes (TestSearchWorkIsPinned).
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){17, 1000.0f}) == mnav_success &&
              Search(query, navmesh, a, b).end == mnav_pathOutOfNodes,
          "17 nodes: out of nodes");
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){18, 1000.0f}) == mnav_success &&
              Search(query, navmesh, a, b).end == mnav_pathFound,
          "18: found");
    // Out of nodes as a context made with 6, corridor and all.
    mnavQuery* six = MakeQuery(6, 1000.0f);
    mnavPath made = Search(six, navmesh, a, b);
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){6, 1000.0f}) == mnav_success,
          "bounded to 6");
    mnavPath bounded = Search(query, navmesh, a, b);
    CHECK(bounded.end == mnav_pathOutOfNodes && bounded.polygonCount == made.polygonCount &&
              memcmp(bounded.polygons, made.polygons,
                     (size_t)made.polygonCount * sizeof(mnavPolygonId)) == 0 &&
              bounded.cost == made.cost,
          "the corridor of a context made with 6");
    mnavPathEnd reach = mnav_pathFound;
    CHECK(mnavQuery_CheckReachable(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                                   &reach) == mnav_success &&
              reach == mnav_pathOutOfNodes,
          "reachability bounded too");
    // A sliced search keeps the bounds it began with.
    bool ended = false;
    mnavPath sliced = {0};
    CHECK(mnavQuery_BeginPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr) ==
                  mnav_success &&
              mnavQuery_SetSearchLimits(query, (mnavSearchLimits){8192, 1000.0f}) == mnav_success &&
              mnavQuery_ContinuePath(query, navmesh, 1000, &ended) == mnav_success && ended &&
              mnavQuery_FinishPath(query, navmesh, &sliced) == mnav_success &&
              sliced.end == mnav_pathOutOfNodes,
          "a sliced search: the bounds it began with");
    mnavDestroyQuery(six);
    // Past the length as a context made with 40 m; the exact search too.
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){8192, 40.0f}) == mnav_success &&
              Search(query, navmesh, a, b).end == mnav_pathTooLong,
          "40 m: past the length");
    mnavPath shortest = {0};
    CHECK(mnavQuery_FindShortestPath(query, navmesh, a.polygon, a.point, b.polygon, b.point,
                                     nullptr, &shortest) == mnav_success &&
              shortest.end == mnav_pathTooLong,
          "the exact search: past the length");
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){8192, 1000.0f}) == mnav_success &&
              Search(query, navmesh, a, b).end == mnav_pathFound &&
              mnavQuery_FindShortestPath(query, navmesh, a.polygon, a.point, b.polygon, b.point,
                                         nullptr, &shortest) == mnav_success &&
              shortest.end == mnav_pathFound,
          "restored: found again");
    // Refused, leaving the bounds as they were.
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){100, 50.0f}) == mnav_success,
          "100 nodes, 50 m");
    uint64_t misuse = mnavQuery_GetMisuse(query);
    CHECK(
        mnavQuery_SetSearchLimits(query, (mnavSearchLimits){0, 50.0f}) == mnav_errorLimit &&
            mnavQuery_SetSearchLimits(query, (mnavSearchLimits){8193, 50.0f}) == mnav_errorLimit &&
            mnavQuery_SetSearchLimits(query, (mnavSearchLimits){100, 0.0f}) == mnav_errorLimit &&
            mnavQuery_SetSearchLimits(query, (mnavSearchLimits){100, -1.0f}) == mnav_errorLimit &&
            mnavQuery_SetSearchLimits(query, (mnavSearchLimits){100, 1000.5f}) == mnav_errorLimit &&
            mnavQuery_SetSearchLimits(query, (mnavSearchLimits){100, INFINITY}) ==
                mnav_errorLimit &&
            mnavQuery_GetMisuse(query) == misuse,
        "out of range: mnav_errorLimit, no misuse");
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){100, NAN}) == mnav_errorInvalid &&
              mnavQuery_GetMisuse(query) == misuse + 1,
          "NaN: invalid, one misuse");
    CHECK(SameLimits(mnavQuery_GetSearchLimits(query), 100, 50.0f), "the bounds kept");
    CHECK(mnavQuery_SetSearchLimits(nullptr, (mnavSearchLimits){1, 1.0f}) == mnav_errorInvalid &&
              SameLimits(mnavQuery_GetSearchLimits(nullptr), 0, 0.0f),
          "no context");
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){8192, 1000.0f}) == mnav_success &&
              SameLimits(mnavQuery_GetSearchLimits(query), 8192, 1000.0f),
          "the ends of the range");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

// The fewest nodes with which a search reaches its end.
static int32_t FewestNodes(const mnavNavmesh* navmesh, mnavNearest a, mnavNearest b)
{
    for (int32_t nodes = 1; nodes <= 8192; ++nodes)
    {
        mnavQuery* query = MakeQuery(nodes, 1000.0f);
        mnavPath path = Search(query, navmesh, a, b);
        mnavDestroyQuery(query);
        if (path.end == mnav_pathFound)
        {
            return nodes;
        }
    }
    return -1;
}

static void TestSearchWorkIsPinned(void)
{
    // The nodes a search needs follow from its rules: the way just come
    // through is never opened again, and ties go to the node made first.
    mnavNavmesh* navmesh = LoadAll();
    int32_t across = FewestNodes(navmesh, On(navmesh, 2.0, 0.0, 2.0), On(navmesh, 62.0, 0.0, 62.0));
    int32_t around =
        FewestNodes(navmesh, On(navmesh, 18.0, 0.0, 22.0), On(navmesh, 26.0, 0.0, 22.0));
    int32_t sides = FewestNodes(navmesh, On(navmesh, 30.0, 0.0, 2.0), On(navmesh, 34.0, 0.0, 62.0));
    printf("FEWEST across=%d around=%d sides=%d\n", across, around, sides);
    CHECK(across == 18 && around == 10 && sides == 27, "the pinned node counts");
    mnavDestroyNavmesh(navmesh);
}

static void TestUnloadedPlacesAreNamed(void)
{
    // Tiles (0, 0) and (1, 1) touch at a corner only.
    const int32_t diagonal[2] = {0, 3};
    mnavNavmesh* navmesh = Load(diagonal, 2);
    mnavQuery* query = MakeQuery(8192, 1000.0f);
    mnavPath path =
        Search(query, navmesh, On(navmesh, 2.0, 0.0, 2.0), On(navmesh, 62.0, 0.0, 62.0));
    CHECK(path.end == mnav_pathNotLoaded, "not loaded, not unreachable");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestUnreachableIsNone(void)
{
    // Two squares inside one tile, apart, touching none of its sides.
    mnavBakeDef def = mnavDefaultBakeDef();
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    CHECK(
        mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success &&
            mnavNavmesh_StageTile(navmesh, s_handApartSquares, sizeof(s_handApartSquares)).result ==
                mnav_success &&
            mnavNavmesh_Commit(navmesh) == mnav_success,
        "loaded");
    mnavQuery* query = MakeQuery(8192, 1000.0f);
    mnavNearest a = On(navmesh, 5.0, 0.0, 5.0);
    mnavNearest b = On(navmesh, 18.0, 0.0, 18.0);
    mnavPath path = Search(query, navmesh, a, b);
    CHECK(path.end == mnav_pathNone && path.polygonCount == 1 && path.cost == 0.0,
          "none, the corridor only the start polygon");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

// What holds ids across the commit that made a stale: corridors from
// it and to it, a flow field and a hierarchy built after the commit.
typedef struct Holders
{
    mnavCorridor* from;
    mnavCorridor* to;
    mnavNavFlow* field;
    const mnavHierarchy* hierarchy;
} Holders;

// Calls every call that takes or holds a polygon id with the stale one,
// as a start and, where there is one, as an end, the other end current,
// and counts those that do not refuse it with mnav_errorStale.
static int32_t StaleEverywhere(mnavQuery* query, mnavNavmesh* navmesh, mnavNearest stale,
                               mnavNearest current, const Holders* h)
{
    const mnavPolygonId a = stale.polygon;
    const mnavPolygonId b = current.polygon;
    const mnavPos3 p = stale.point;
    const mnavPos3 q = current.point;
    mnavPath path;
    mnavMove move;
    mnavRay ray;
    mnavNearestWall wall;
    mnavWall walls[4];
    mnavWallsFound found;
    mnavRandomPoint point;
    mnavPathEnd end;
    double height = 0.0;
    mnavAreaType area = 0;
    mnavCorners corners;
    mnavAreaRun runs[4];
    int32_t runCount = 0;
    bool shortened = false;
    mnavPolygonFlow flow;
    const mnavNavFlowGoal goal = {a, p};
    // Read before the field is refused a build, which leaves it empty;
    // the table's calls are not ordered among themselves.
    const mnavResult read = mnavNavFlow_GetFlow(h->field, navmesh, a, &flow);
    const mnavResult got[] = {
        read,
        mnavQuery_FindPath(query, navmesh, a, p, b, q, nullptr, &path),
        mnavQuery_FindPath(query, navmesh, b, q, a, p, nullptr, &path),
        mnavQuery_FindShortestPath(query, navmesh, a, p, b, q, nullptr, &path),
        mnavQuery_FindShortestPath(query, navmesh, b, q, a, p, nullptr, &path),
        mnavQuery_BeginPath(query, navmesh, a, p, b, q, nullptr),
        mnavQuery_BeginPath(query, navmesh, b, q, a, p, nullptr),
        mnavQuery_CheckReachable(query, navmesh, a, p, b, q, nullptr, &end),
        mnavQuery_CheckReachable(query, navmesh, b, q, a, p, nullptr, &end),
        mnavQuery_FindHierarchicalPath(query, h->hierarchy, navmesh, a, p, b, q, &path),
        mnavQuery_FindHierarchicalPath(query, h->hierarchy, navmesh, b, q, a, p, &path),
        mnavQuery_MoveAlongSurface(query, navmesh, a, p, q, nullptr, &move),
        mnavQuery_Raycast(query, navmesh, a, p, q, nullptr, &ray),
        mnavQuery_FindWallDistance(query, navmesh, a, p, 5.0, nullptr, &wall),
        mnavQuery_FindWalls(query, navmesh, a, p, 5.0, nullptr, walls, 4, &found),
        mnavQuery_FindRandomPointAround(query, navmesh, a, p, 5.0, 7, nullptr, &point),
        mnavPolygon_GetHeight(navmesh, a, p.x, p.z, &height),
        mnavPolygon_GetArea(navmesh, a, &area),
        mnavPolygon_StageArea(navmesh, a, mnav_areaWalkable),
        mnavQuery_FindCorridorCorners(query, h->from, navmesh, &corners),
        mnavQuery_FindCorridorAreas(query, h->from, navmesh, &corners, runs, 4, &runCount),
        mnavQuery_MoveCorridor(query, h->from, navmesh, q, nullptr, &move),
        mnavQuery_MoveCorridorTarget(query, h->to, navmesh, q, nullptr, &move),
        mnavQuery_ShortcutCorridor(query, h->from, navmesh, q, nullptr, &shortened),
        mnavNavFlow_Build(h->field, navmesh, &goal, 1, nullptr),
        mnavNavFlow_Begin(h->field, navmesh, &(mnavTileRange){0, 0, 1, 1}, &goal, 1, nullptr),
    };
    int32_t wrong = 0;
    for (int32_t i = 0; i < (int32_t)(sizeof(got) / sizeof(got[0])); ++i)
    {
        if (got[i] != mnav_errorStale)
        {
            printf("call %d: %d\n", i, got[i]);
            wrong += 1;
        }
    }
    return wrong;
}

static void TestIdsAreChecked(void)
{
    mnavNavmesh* navmesh = LoadAll();
    mnavQuery* query = MakeQuery(64, 1000.0f);
    mnavNearest a = On(navmesh, 2.0, 0.0, 2.0);
    mnavPath path;
    mnavPolygonId bad = a.polygon;
    bad.slot = 99;
    CHECK(mnavQuery_FindPath(query, navmesh, bad, a.point, a.polygon, a.point, nullptr, &path) ==
              mnav_errorInvalid,
          "no such slot");
    bad = a.polygon;
    bad.generation += 1;
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, bad, a.point, nullptr, &path) ==
              mnav_errorInvalid,
          "a generation not yet given");
    bad = a.polygon;
    bad.polygon = 60000;
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, bad, a.point, nullptr, &path) ==
              mnav_errorInvalid,
          "no such polygon");
    // Corridors from a and to b, and back, loaded before the replacement.
    mnavNearest b = On(navmesh, 62.0, 0.0, 62.0);
    mnavQuery* wide = MakeQuery(8192, 1000.0f);
    static mnavPolygonId fromBuffer[256];
    static mnavPolygonId toBuffer[256];
    mnavCorridor from;
    mnavCorridor to;
    CHECK(mnavQuery_FindPath(wide, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                             &path) == mnav_success &&
              path.end == mnav_pathFound &&
              mnavResetCorridor(&from, fromBuffer, 256, a.polygon, a.point) == mnav_success &&
              mnavSetCorridor(&from, &path) == mnav_success &&
              mnavQuery_FindPath(wide, navmesh, b.polygon, b.point, a.polygon, a.point, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound &&
              mnavResetCorridor(&to, toBuffer, 256, b.polygon, b.point) == mnav_success &&
              mnavSetCorridor(&to, &path) == mnav_success,
          "corridors both ways");
    CHECK(mnavNavmesh_StageTile(navmesh, s_tiles[0], s_sizes[0]).result == mnav_success &&
              mnavNavmesh_Commit(navmesh) == mnav_success,
          "tile (0, 0) replaced");
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, a.polygon, a.point, nullptr,
                             &path) == mnav_errorStale,
          "stale");
    // A flow field and a hierarchy made after it, so that only the ids
    // are stale.
    mnavNavFlowDef fieldDef = mnavDefaultNavFlowDef();
    fieldDef.limits = (mnavNavFlowLimits){1024, 16, 16};
    mnavHierarchyDef hierarchyDef = mnavDefaultHierarchyDef();
    hierarchyDef.limits = (mnavHierarchyLimits){128, 1024, 8192};
    mnavNavFlowGoal goal = {b.polygon, b.point};
    Holders holders = {&from, &to, nullptr, nullptr};
    mnavHierarchy* hierarchy = nullptr;
    CHECK(mnavCreateNavFlow(&fieldDef, &holders.field) == mnav_success &&
              mnavNavFlow_Build(holders.field, navmesh, &goal, 1, nullptr) == mnav_success &&
              mnavCreateHierarchy(&hierarchyDef, &hierarchy) == mnav_success &&
              mnavHierarchy_Build(hierarchy, wide, navmesh, nullptr, nullptr) == mnav_success,
          "a field and a hierarchy over the navmesh as it is");
    holders.hierarchy = hierarchy;
    CHECK(StaleEverywhere(wide, navmesh, a, b, &holders) == 0,
          "stale in every call that takes or holds an id, as a start and as an end");
    mnavDestroyHierarchy(hierarchy);
    mnavDestroyNavFlow(holders.field);
    mnavDestroyQuery(wide);
    mnavPos3 nan = {(double)NAN, 0.0, 0.0};
    a = On(navmesh, 2.0, 0.0, 2.0);
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, nan, a.polygon, a.point, nullptr, &path) ==
              mnav_errorInvalid,
          "a point not finite");
    CHECK(mnavQuery_FindPath(nullptr, navmesh, a.polygon, a.point, a.polygon, a.point, nullptr,
                             &path) == mnav_errorInvalid &&
              mnavQuery_FindPath(query, nullptr, a.polygon, a.point, a.polygon, a.point, nullptr,
                                 &path) == mnav_errorInvalid &&
              mnavQuery_FindPath(query, navmesh, a.polygon, a.point, a.polygon, a.point, nullptr,
                                 nullptr) == mnav_errorInvalid,
          "NULL arguments");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestQueryDefsAreChecked(void)
{
    mnavQueryDef def = mnavDefaultQueryDef();
    mnavQuery* query = nullptr;
    def.limits.nodes = 0;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorInvalid && query == nullptr, "no nodes");
    def = mnavDefaultQueryDef();
    def.limits.nodes = MNAV_MAX_QUERY_NODES + 1;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorLimit, "too many nodes");
    def = mnavDefaultQueryDef();
    def.limits.pathLength = 0.0f;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorInvalid, "no length");
    def.limits.pathLength = NAN;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorInvalid, "a NaN length");
    def.limits.pathLength = MNAV_MAX_PATH_LENGTH * 2.0f;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorLimit, "too long");
    def.limits.pathLength = INFINITY;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorLimit, "an infinite length");
    def = mnavDefaultQueryDef();
    def.limits.transitions = -1;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorInvalid, "negative transitions");
    def.limits.transitions = MNAV_MAX_HIERARCHY_TRANSITIONS + 1;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorLimit, "too many transitions");
    def.limits.transitions = 0;
    CHECK(mnavCreateQuery(&def, &query) == mnav_success, "no hierarchy searched");
    mnavDestroyQuery(query);
    def = (mnavQueryDef){0};
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorInvalid, "not from the default");
    CHECK(mnavCreateQuery(nullptr, &query) == mnav_errorInvalid &&
              mnavCreateQuery(&def, nullptr) == mnav_errorInvalid,
          "NULL arguments");
    // An allocator with one function: what one side took would be given
    // back to the other.
    def = mnavDefaultQueryDef();
    def.allocator = CountingAllocator();
    def.allocator.free = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorInvalid && query == nullptr && s_held == 0,
          "an allocator without free");
    def.allocator = CountingAllocator();
    def.allocator.alloc = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_errorInvalid && query == nullptr,
          "an allocator without alloc");
    def = mnavDefaultQueryDef();
    def.allocator = CountingAllocator();
    CHECK(mnavCreateQuery(&def, &query) == mnav_success && s_held > 0, "made");
    mnavDestroyQuery(query);
    mnavDestroyQuery(nullptr);
    CHECK(s_held == 0, "all given back");
}

static void TestSearchesArePinned(void)
{
    mnavNavmesh* navmesh = LoadAll();
    mnavQuery* query = MakeQuery(8192, 1000.0f);
    // Searches short of nodes end at the node nearest the end.
    mnavQuery* small = MakeQuery(12, 1000.0f);
    uint64_t hash = MNAV_HASH_INIT;
    int32_t found = 0;
    int32_t partial = 0;
    uint32_t state = 5;
    for (int32_t i = 0; i < 200; ++i)
    {
        double p[4];
        for (int32_t k = 0; k < 4; ++k)
        {
            state = state * 1664525u + 1013904223u;
            p[k] = (double)(state >> 8 & 0xFFFFu) / 65536.0 * 64.0;
        }
        mnavNearest a;
        mnavNearest b;
        mnavVec3 box = {3.0f, 2.0f, 3.0f};
        CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){p[0], 0.0, p[1]}, box, nullptr, &a) ==
                      mnav_success &&
                  mnavNavmesh_FindNearest(navmesh, (mnavPos3){p[2], 0.0, p[3]}, box, nullptr, &b) ==
                      mnav_success,
              "nearest");
        if (a.polygon.slot == 0 || b.polygon.slot == 0)
        {
            continue;
        }
        mnavPath cut = Search(small, navmesh, a, b);
        partial += cut.end == mnav_pathOutOfNodes ? 1 : 0;
        hash = mnavHash64(hash, &cut.cost, (int64_t)sizeof(cut.cost));
        hash = mnavHash64(hash, cut.polygons, cut.polygonCount * (int64_t)sizeof(mnavPolygonId));
        mnavPath path = Search(query, navmesh, a, b);
        found += path.end == mnav_pathFound ? 1 : 0;
        CHECK(Connected(navmesh, &path), "connected");
        CHECK(Walkable(navmesh, &path) && Walkable(navmesh, &cut), "on the navmesh");
        hash = mnavHash64(hash, path.points, path.pointCount * (int64_t)sizeof(mnavPos3));
        hash = mnavHash64(hash, cut.points, cut.pointCount * (int64_t)sizeof(mnavPos3));
        // The end as one byte, whatever the width of its type.
        const uint8_t endByte = (uint8_t)path.end;
        hash = mnavHash64(hash, &endByte, (int64_t)sizeof(endByte));
        hash = mnavHash64(hash, &path.cost, (int64_t)sizeof(path.cost));
        hash = mnavHash64(hash, path.polygons, path.polygonCount * (int64_t)sizeof(mnavPolygonId));
    }
    printf("SEARCH_HASH=%016llx found=%d partial=%d\n", (unsigned long long)hash, found, partial);
    CHECK(hash == SEARCH_HASH, "the pinned hash");
    mnavDestroyQuery(small);
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

int main(void)
{
    LoadWorldTiles();
    TestAcrossTheWorld();
    TestLimitsEndTheSearch();
    TestSearchWorkIsPinned();
    TestSearchLimitsBoundEachSearch();
    TestUnloadedPlacesAreNamed();
    TestUnreachableIsNone();
    TestIdsAreChecked();
    TestQueryDefsAreChecked();
    TestSearchesArePinned();
    return s_failures == 0 ? 0 : 1;
}
