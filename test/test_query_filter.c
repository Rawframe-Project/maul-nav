// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Query filters: area costs, the costs of entering areas and inclusion in
// the nearest point, the path searches and the raycast, straight paths
// that weigh the costs, and a bad filter refused by every call that takes
// one. Hand cells are 0.25 m.

#include "defs_for.h"
#include "hand_tiles.h"
#include "test_harness.h"

#include "maul-nav/bake.h"
#include "maul-nav/base.h"
#include "maul-nav/flow.h"
#include "maul-nav/graph.h"
#include "maul-nav/hierarchy.h"
#include "maul-nav/linkgen.h"
#include "maul-nav/navflow.h"
#include "maul-nav/navmesh.h"
#include "maul-nav/query.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// s_handBridge: a bridge of area 2 from (10, 5) to (15, 10) between two
// squares, and a way round it above, three squares of area 1, all clear of
// the tile's sides.
static mnavNavmesh* MakeBridge(void)
{
    mnavBakeDef def = mnavDefaultBakeDef();
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    CHECK(mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success &&
              mnavNavmesh_StageTile(navmesh, s_handBridge, sizeof(s_handBridge)).result ==
                  mnav_success &&
              mnavNavmesh_Commit(navmesh) == mnav_success,
          "loaded");
    return navmesh;
}

static mnavNearest On(const mnavNavmesh* navmesh, const mnavQueryFilter* filter, double x, double z)
{
    mnavNearest n;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){x, 0.0, z}, (mnavVec3){0.1f, 1.0f, 0.1f},
                                  filter, &n) == mnav_success,
          "nearest");
    return n;
}

static mnavPath Walk(mnavQuery* query, const mnavNavmesh* navmesh, const mnavQueryFilter* filter)
{
    mnavNearest a = On(navmesh, nullptr, 7.5, 7.5);
    mnavNearest b = On(navmesh, nullptr, 17.5, 7.5);
    mnavPath path = {0};
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, filter,
                             &path) == mnav_success,
          "searched");
    return path;
}

static mnavQuery* MakeQuery(void)
{
    mnavQueryDef def = mnavDefaultQueryDef();
    mnavQuery* query = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_success, "query");
    return query;
}

static void TestCostsChooseTheWay(void)
{
    mnavNavmesh* navmesh = MakeBridge();
    mnavQuery* query = MakeQuery();
    mnavPath path = Walk(query, navmesh, nullptr);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 3 && path.cost == 10.0 &&
              path.length == 10.0 && path.pointCount == 2,
          "over the bridge, 10 m");
    // The bridge at 1.25 per meter: 2.5 + 1.25 * 5 + 2.5 = 11.25, still
    // cheaper than the 12.07 m round it.
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    filter.costs[2] = 1.25f;
    path = Walk(query, navmesh, &filter);
    CHECK(path.polygonCount == 3 && path.cost == 11.25 && path.length == 10.0, "dearer, still");
    // At 2 per meter the bridge costs 15: round it, through five squares,
    // 5 + 2 * sqrt(12.5) m by the corners (10, 10) and (15, 10).
    filter.costs[2] = 2.0f;
    path = Walk(query, navmesh, &filter);
    double round = 5.0 + 2.0 * sqrt(12.5);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 5 && path.cost == path.length &&
              fabs(path.length - round) < 1.0e-12 && path.pointCount == 4 &&
              path.points[1].x == 10.0 && path.points[1].z == 10.0 && path.points[2].x == 15.0 &&
              path.points[2].z == 10.0,
          "round it");
    // Excluded, the same way round; the end square alone, nothing.
    filter = mnavDefaultQueryFilter();
    filter.areas &= ~((uint64_t)1 << 2);
    path = Walk(query, navmesh, &filter);
    CHECK(path.polygonCount == 5 && fabs(path.length - round) < 1.0e-12, "the bridge left out");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

// What the way from (7.5, 5.5) to (17.5, 9.5) costs when it crosses onto
// the bridge at (10, 7.5 - d) and off it at (15, 7.5 + d), the bridge at
// cost per meter and the squares at 1.
static double Over(double d, double cost)
{
    return 2.0 * sqrt(6.25 + (2.0 - d) * (2.0 - d)) + cost * sqrt(25.0 + 4.0 * d * d);
}

// The d that makes Over least, by a golden-section search far finer than
// a millimeter.
static double Least(double cost)
{
    double lo = 0.0;
    double hi = 2.0;
    for (int32_t i = 0; i < 200; ++i)
    {
        double x1 = lo + (hi - lo) / 3.0;
        double x2 = hi - (hi - lo) / 3.0;
        if (Over(x1, cost) <= Over(x2, cost))
        {
            hi = x2;
        }
        else
        {
            lo = x1;
        }
    }
    return 0.5 * (lo + hi);
}

static void TestStraightPathsWeighCosts(void)
{
    mnavNavmesh* navmesh = MakeBridge();
    mnavQuery* query = MakeQuery();
    mnavNearest a = On(navmesh, nullptr, 7.5, 5.5);
    mnavNearest b = On(navmesh, nullptr, 17.5, 9.5);
    // At 1.25 per meter the bridge is still the way, and the straight
    // path crosses it squarer than by length, through (10, 6.5) and
    // (15, 8.5): it bends where it goes on and off, where the way costs
    // least.
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    filter.costs[2] = 1.25f;
    mnavPath path = {0};
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, &filter,
                             &path) == mnav_success &&
              path.end == mnav_pathFound && path.polygonCount == 3 && path.pointCount == 4,
          "over the bridge, bent twice");
    double d = Least(1.25);
    CHECK(path.points[1].x == 10.0 && path.points[2].x == 15.0 &&
              fabs(path.points[1].z - (7.5 - d)) < 1.0e-5 &&
              fabs(path.points[2].z - (7.5 + d)) < 1.0e-5 && d < 1.0,
          "on and off where the way costs least");
    // A corridor made from that path gives the same corners under the
    // same filter, and the plain pull without one.
    static mnavPolygonId buffer[16];
    mnavCorridor corridor;
    mnavCorners corners = {0};
    mnavPos3 weighed[4] = {path.points[0], path.points[1], path.points[2], path.points[3]};
    CHECK(mnavResetCorridor(&corridor, buffer, 16, a.polygon, a.point) == mnav_success &&
              mnavSetCorridor(&corridor, &path) == mnav_success &&
              mnavQuery_FindCorridorCornersFiltered(query, &corridor, navmesh, &filter, &corners) ==
                  mnav_success &&
              corners.pointCount == 4 && memcmp(corners.points, weighed, sizeof(weighed)) == 0,
          "the corridor's corners, weighed, the same");
    CHECK(mnavQuery_FindCorridorCorners(query, &corridor, navmesh, &corners) == mnav_success &&
              corners.pointCount == 2,
          "the corridor's corners by length, straight");
    mnavAreaRun runs[4];
    int32_t count = 0;
    CHECK(mnavQuery_FindCorridorAreasFiltered(query, &corridor, navmesh, &filter, &corners, runs, 4,
                                              &count) == mnav_success &&
              count == 3 && runs[1].area == 2 && runs[1].start.x == 10.0 &&
              runs[1].start.z == weighed[1].z && runs[2].start.x == 15.0 &&
              runs[2].start.z == weighed[2].z,
          "the areas along the weighed corners");
    // Pulled by length, as Detour pulls: straight, through (10, 6.5).
    filter.pullByLength = true;
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, &filter,
                             &path) == mnav_success &&
              path.polygonCount == 3 && path.pointCount == 2,
          "by length: straight");
    CHECK(mnavQuery_FindCorridorCornersFiltered(query, &corridor, navmesh, &filter, &corners) ==
                  mnav_success &&
              corners.pointCount == 2,
          "the corridor's corners by length under the filter, straight");
    // Every area at the same cost: one run, the plain pull.
    filter = mnavDefaultQueryFilter();
    filter.costs[1] = 3.0f;
    filter.costs[2] = 3.0f;
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, &filter,
                             &path) == mnav_success &&
              path.pointCount == 2,
          "one cost throughout: straight");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestEnteringCosts(void)
{
    mnavNavmesh* navmesh = MakeBridge();
    mnavQuery* query = MakeQuery();
    // Entering the bridge at 1: 2.5 + 1 + 5 + 2.5, paid once, not again on
    // leaving it for area 1.
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    filter.enterCosts[2] = 1.0f;
    mnavPath path = Walk(query, navmesh, &filter);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 3 && path.cost == 11.0 &&
              path.length == 10.0,
          "over the bridge, paying to enter it");
    // At 2.1 the bridge costs 12.1, dearer than the 12.07 m round it.
    filter.enterCosts[2] = 2.1f;
    path = Walk(query, navmesh, &filter);
    double round = 5.0 + 2.0 * sqrt(12.5);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 5 && path.cost == path.length &&
              fabs(path.length - round) < 1.0e-12,
          "round it");
    // Area 1 dear to enter: the start lies in it and pays nothing, the way
    // round never leaves it, and the bridge would pay on leaving it.
    filter = mnavDefaultQueryFilter();
    filter.enterCosts[1] = 5.0f;
    path = Walk(query, navmesh, &filter);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 5 && path.cost == path.length,
          "round it, never leaving area 1");
    // A sliced search and the reachability check search the same way.
    filter.enterCosts[1] = 0.0f;
    filter.enterCosts[2] = 1.0f;
    mnavNearest a = On(navmesh, nullptr, 7.5, 7.5);
    mnavNearest b = On(navmesh, nullptr, 17.5, 7.5);
    mnavPath sliced = {0};
    bool done = false;
    mnavPathEnd end = mnav_pathNone;
    CHECK(mnavQuery_BeginPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, &filter) ==
                  mnav_success &&
              mnavQuery_ContinuePath(query, navmesh, 1000, &done) == mnav_success && done &&
              mnavQuery_FinishPath(query, navmesh, &sliced) == mnav_success &&
              sliced.cost == 11.0 && sliced.polygonCount == 3,
          "sliced, the same");
    CHECK(mnavQuery_CheckReachable(query, navmesh, a.polygon, a.point, b.polygon, b.point, &filter,
                                   &end) == mnav_success &&
              end == mnav_pathFound,
          "reachable");
    // The exact shortest path needs one cost everywhere and none to enter.
    CHECK(mnavQuery_FindShortestPath(query, navmesh, a.polygon, a.point, b.polygon, b.point,
                                     &filter, &path) == mnav_errorInvalid,
          "the exact search refuses entering costs");
    filter.areas &= ~((uint64_t)1 << 2);
    CHECK(mnavQuery_FindShortestPath(query, navmesh, a.polygon, a.point, b.polygon, b.point,
                                     &filter, &path) == mnav_success &&
              path.polygonCount == 5,
          "but not those of areas left out");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestCheapAreasKeepTheSearchExact(void)
{
    // Every area at 0.25 per meter: an unscaled heuristic would overstate
    // the cost left; scaled, the search still finds the bridge.
    mnavNavmesh* navmesh = MakeBridge();
    mnavQuery* query = MakeQuery();
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    for (int32_t a = 0; a < MNAV_AREA_TYPES; ++a)
    {
        filter.costs[a] = 0.25f;
    }
    filter.costs[2] = 0.3125f;
    mnavPath path = Walk(query, navmesh, &filter);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 3 && path.cost == 2.8125 &&
              path.length == 10.0,
          "the cheapest way, 0.625 + 1.5625 + 0.625");
    // The bridge at 0.36: 1.25 + 1.8 = 3.05 against 0.25 * 12.07 = 3.02
    // round it. A heuristic scaled by 1 rather than 0.25 would overstate
    // what is left four times over and take the direct way.
    filter.costs[2] = 0.36f;
    path = Walk(query, navmesh, &filter);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 5, "round it, cheaper by a hair");
    // The length limit counts meters, not cost: 11 m allows the bridge
    // alone even at a cost of 1,000 per meter. The way round is 12.07 m,
    // and the shortest that keeps off the bridge's middle cuts its corner
    // at (15, 10) in 11.79 m.
    mnavQueryDef def = mnavDefaultQueryDef();
    def.limits.pathLength = 11.0f;
    mnavQuery* tight = nullptr;
    CHECK(mnavCreateQuery(&def, &tight) == mnav_success, "tight query");
    filter = mnavDefaultQueryFilter();
    filter.costs[2] = 1000.0f;
    path = Walk(tight, navmesh, &filter);
    CHECK(path.end == mnav_pathFound && path.polygonCount == 3 && path.length == 10.0,
          "within 11 m");
    mnavDestroyQuery(tight);
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestExcludedAreasElsewhere(void)
{
    mnavNavmesh* navmesh = MakeBridge();
    mnavQuery* query = MakeQuery();
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    filter.areas &= ~((uint64_t)1 << 2);
    // The nearest point skips the bridge: from its middle, the square above.
    mnavNearest n = On(navmesh, &filter, 12.5, 7.5);
    CHECK(n.polygon.slot == 0, "nothing usable within 0.1 m");
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){12.5, 0.0, 9.0}, (mnavVec3){2.0f, 1.0f, 2.0f},
                                  &filter, &n) == mnav_success &&
              n.polygon.polygon == 4 && n.point.z == 10.0,
          "the square above the bridge");
    // A ray along the row meets the bridge as a wall.
    mnavNearest a = On(navmesh, nullptr, 7.5, 7.5);
    mnavRay ray = {0};
    CHECK(mnavQuery_Raycast(query, navmesh, a.polygon, a.point, (mnavPos3){17.5, 0.0, 7.5}, &filter,
                            &ray) == mnav_success &&
              ray.end == mnav_rayWall && ray.t == 0.25 && ray.normal.x == -1.0f &&
              ray.polygonCount == 1,
          "the bridge's edge a wall");
    CHECK(mnavQuery_Raycast(query, navmesh, a.polygon, a.point, (mnavPos3){17.5, 0.0, 7.5}, nullptr,
                            &ray) == mnav_success &&
              ray.end == mnav_rayReached,
          "with every area, across");
    // Starting on the bridge, the search may leave it.
    mnavNearest on = On(navmesh, nullptr, 12.5, 7.5);
    mnavNearest b = On(navmesh, nullptr, 17.5, 7.5);
    mnavPath path = {0};
    CHECK(mnavQuery_FindPath(query, navmesh, on.polygon, on.point, b.polygon, b.point, &filter,
                             &path) == mnav_success &&
              path.end == mnav_pathFound && path.polygonCount == 2,
          "off the bridge");
    // The end on the bridge cannot be reached.
    CHECK(mnavQuery_FindPath(query, navmesh, b.polygon, b.point, on.polygon, on.point, &filter,
                             &path) == mnav_success &&
              path.end == mnav_pathNone,
          "onto it, no path");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

static void TestFiltersAreChecked(void)
{
    mnavNavmesh* navmesh = MakeBridge();
    mnavQuery* query = MakeQuery();
    mnavNearest a = On(navmesh, nullptr, 7.5, 7.5);
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    mnavNearest n;
    mnavPath path;
    mnavRay ray;
    filter.costs[5] = 0.0f;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
                  mnav_errorLimit &&
              mnavQuery_FindPath(query, navmesh, a.polygon, a.point, a.polygon, a.point, &filter,
                                 &path) == mnav_errorLimit &&
              mnavQuery_Raycast(query, navmesh, a.polygon, a.point, a.point, &filter, &ray) ==
                  mnav_errorLimit,
          "a cost of 0");
    filter.costs[5] = NAN;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorInvalid,
          "a NaN cost");
    filter.costs[5] = MNAV_MAX_AREA_COST * 2.0f;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorLimit,
          "too dear");
    filter.costs[5] = INFINITY;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorLimit,
          "an infinite cost, past the bound");
    filter.costs[5] = MNAV_MIN_AREA_COST;
    filter.costs[6] = MNAV_MAX_AREA_COST;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_success,
          "the ends of the range");
    // Several wrong: the first read decides, the costs before the entering
    // costs, each area's in order.
    filter.costs[9] = NAN;
    filter.costs[20] = 0.0f;
    filter.enterCosts[2] = -1.0f;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorInvalid,
          "a NaN cost before a cost out of range and a negative entering cost");
    filter.costs[9] = 0.0f;
    filter.costs[20] = NAN;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorLimit,
          "a cost out of range before a NaN cost");
    filter.costs[9] = 1.0f;
    filter.costs[20] = 1.0f;
    filter.enterCosts[2] = MNAV_MAX_ENTER_COST * 2.0f;
    filter.enterCosts[30] = NAN;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorLimit,
          "an entering cost out of range before a NaN one");
    filter.enterCosts[2] = 0.0f;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorInvalid,
          "a NaN entering cost alone");
    filter.enterCosts[30] = MNAV_MAX_ENTER_COST;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_success,
          "an entering cost at its bound");
    // The link factors come last, each kind's in order.
    filter.kindCosts[3] = NAN;
    filter.enterCosts[2] = -1.0f;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorLimit,
          "an entering cost out of range before a NaN link factor");
    filter.enterCosts[2] = 0.0f;
    filter.kindCosts[2] = 0.0f;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_errorLimit,
          "a link factor out of range before a NaN one");
    filter.kindCosts[2] = MNAV_MIN_AREA_COST;
    filter.kindCosts[3] = MNAV_MAX_AREA_COST;
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
              mnav_success,
          "link factors at the ends of the range");
    filter = (mnavQueryFilter){0};
    CHECK(mnavNavmesh_FindNearest(navmesh, a.point, (mnavVec3){1, 1, 1}, &filter, &n) ==
                  mnav_errorInvalid &&
              mnavQuery_FindPath(query, navmesh, a.polygon, a.point, a.polygon, a.point, &filter,
                                 &path) == mnav_errorInvalid &&
              mnavQuery_Raycast(query, navmesh, a.polygon, a.point, a.point, &filter, &ray) ==
                  mnav_errorInvalid,
          "not from the default");
    filter = mnavDefaultQueryFilter();
    CHECK(filter.areas == ~(uint64_t)1 && filter.costs[0] == 1.0f && filter.costs[63] == 1.0f,
          "the default");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

// What every call that takes a filter is called on: a navmesh with a
// corridor from a to b, the objects that build over it, and a grid.
typedef struct Callees
{
    mnavQuery* query;
    const mnavNavmesh* navmesh;
    mnavCorridor* corridor;
    mnavNearest a;
    mnavNearest b;
    mnavHierarchy* hierarchy;
    mnavNavFlow* navFlow;
    mnavGridFlow* gridFlow;
    mnavGrid grid;
} Callees;

// A graph of two points and an edge, which the graph search takes.
static mnavGraph* s_graph;

enum
{
    FILTER_CALLS = 27
};

// Calls every call that takes a filter with this one and counts those
// that do not refuse it with the status wanted. The corridor calls refuse
// before they change the corridor.
static int32_t Refusing(const Callees* c, const mnavQueryFilter* f, mnavResult wanted)
{
    const mnavVec3 box = {1.0f, 1.0f, 1.0f};
    mnavQuery* query = c->query;
    const mnavNavmesh* navmesh = c->navmesh;
    mnavCorridor* corridor = c->corridor;
    const mnavNearest a = c->a;
    const mnavNearest b = c->b;
    mnavPolygonId ids[8];
    mnavFound found;
    mnavNearest n;
    mnavPath path;
    mnavMove move;
    mnavWall walls[4];
    mnavWallsFound wallsFound;
    mnavNearestWall wall;
    mnavRandomPoint point;
    mnavPathEnd end;
    mnavRay ray;
    int32_t valid = 0;
    bool shortened = false;
    mnavLinkGenDef gen = mnavDefaultLinkGenDef();
    mnavLinkDef links[4];
    int32_t count = 0;
    mnavGridPath gridPath;
    mnavGraphPath graphPath;
    mnavCorners corners;
    mnavAreaRun runs[4];
    int32_t runCount = 0;
    const mnavNavFlowGoal goal = {b.polygon, b.point};
    const mnavCell cells[2] = {{0, 0}, {3, 3}};
    const mnavResult got[FILTER_CALLS] = {
        mnavNavmesh_FindPolygons(navmesh, a.point, box, f, ids, 8, &found),
        mnavNavmesh_FindNearest(navmesh, a.point, box, f, &n),
        mnavNavmesh_FindRandomPoint(navmesh, 7, f, &point),
        mnavNavmesh_CheckCorridor(navmesh, corridor, f, &valid),
        mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, f, &path),
        mnavQuery_FindShortestPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, f,
                                   &path),
        mnavQuery_BeginPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, f),
        mnavQuery_CheckReachable(query, navmesh, a.polygon, a.point, b.polygon, b.point, f, &end),
        mnavQuery_Raycast(query, navmesh, a.polygon, a.point, b.point, f, &ray),
        mnavQuery_MoveAlongSurface(query, navmesh, a.polygon, a.point, b.point, f, &move),
        mnavQuery_MoveCorridor(query, corridor, navmesh, b.point, f, &move),
        mnavQuery_MoveCorridorTarget(query, corridor, navmesh, a.point, f, &move),
        mnavQuery_ShortcutCorridor(query, corridor, navmesh, b.point, f, &shortened),
        mnavQuery_ReplanCorridor(query, corridor, navmesh, box, f, &path),
        mnavQuery_FindCorridorCornersFiltered(query, corridor, navmesh, f, &corners),
        mnavQuery_FindCorridorAreasFiltered(query, corridor, navmesh, f, &corners, runs, 4,
                                            &runCount),
        mnavQuery_FindWallDistance(query, navmesh, a.polygon, a.point, 5.0, f, &wall),
        mnavQuery_FindWalls(query, navmesh, a.polygon, a.point, 5.0, f, walls, 4, &wallsFound),
        mnavQuery_FindRandomPointAround(query, navmesh, a.polygon, a.point, 5.0, 7, f, &point),
        mnavQuery_GenerateLinks(query, navmesh, &gen, nullptr, f, links, 4, &count),
        mnavQuery_FindGridPath(query, &c->grid, cells[0], cells[1], f, &gridPath),
        mnavQuery_FindGraphPath(query, s_graph, 0, 1, f, &graphPath),
        mnavHierarchy_Build(c->hierarchy, query, navmesh, f, nullptr),
        mnavNavFlow_Build(c->navFlow, navmesh, &goal, 1, f),
        mnavNavFlow_Begin(c->navFlow, navmesh, &(mnavTileRange){0, 0, 0, 0}, &goal, 1, f),
        mnavGridFlow_Build(c->gridFlow, &c->grid, &cells[1], 1, f),
        mnavGridFlow_Begin(c->gridFlow, &c->grid, &(mnavCellRange){0, 0, 3, 3}, &cells[1], 1, f),
    };
    int32_t wrong = 0;
    for (int32_t i = 0; i < FILTER_CALLS; ++i)
    {
        if (got[i] != wanted)
        {
            printf("call %d: %d, not %d\n", i, got[i], wanted);
            wrong += 1;
        }
    }
    return wrong;
}

static void TestEveryCallChecksItsFilter(void)
{
    mnavNavmesh* navmesh = MakeBridge();
    mnavQuery* query = MakeQuery();
    mnavNearest a = On(navmesh, nullptr, 7.5, 7.5);
    mnavNearest b = On(navmesh, nullptr, 17.5, 7.5);
    mnavPath path = Walk(query, navmesh, nullptr);
    static mnavPolygonId buffer[64];
    mnavCorridor corridor;
    CHECK(mnavResetCorridor(&corridor, buffer, 64, a.polygon, a.point) == mnav_success &&
              mnavSetCorridor(&corridor, &path) == mnav_success,
          "a corridor");
    const mnavCorridor before = corridor;
    static mnavPolygonId kept[64];
    memcpy(kept, buffer, sizeof(kept));
    static const mnavAreaType areas[16] = {
        mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable,
        mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable,
        mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable,
        mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable, mnav_areaWalkable};
    const mnavGrid grid = {areas, 4, 4, 1.0f, mnav_gridMovesEight};
    Callees c = {query, navmesh, &corridor, a, b, nullptr, nullptr, nullptr, grid};
    mnavHierarchyDef hierarchyDef = mnavDefaultHierarchyDef();
    hierarchyDef.limits = (mnavHierarchyLimits){128, 1024, 8192};
    mnavNavFlowDef navFlowDef = mnavDefaultNavFlowDef();
    navFlowDef.limits.polygons = 1024;
    navFlowDef.limits.tiles = 16;
    navFlowDef.limits.links = 16;
    mnavGridFlowDef gridFlowDef = mnavDefaultGridFlowDef();
    gridFlowDef.cells = 16;
    mnavGraphDef graphDef = mnavDefaultGraphDef();
    const mnavPos3 ends[2] = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
    const mnavGraphEdge edge = {0, 1, 0.0, mnav_areaWalkable, false};
    CHECK(mnavCreateGraph(&graphDef, &s_graph) == mnav_success &&
              mnavGraph_Set(s_graph, ends, 2, &edge, 1) == mnav_success,
          "a graph");
    CHECK(mnavCreateHierarchy(&hierarchyDef, &c.hierarchy) == mnav_success &&
              mnavCreateNavFlow(&navFlowDef, &c.navFlow) == mnav_success &&
              mnavCreateGridFlow(&gridFlowDef, &c.gridFlow) == mnav_success,
          "the objects built over the navmesh and the grid");
    // Area 5 is on no polygon of the bridge, cell of the grid nor edge of
    // the graph: its cost
    // is checked all the same.
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    filter.costs[5] = 0.0f;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "a cost of 0: past the bound, in every call");
    filter.costs[5] = (float)INFINITY;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "an infinite cost: past the bound, in every call");
    filter.costs[5] = (float)NAN;
    CHECK(Refusing(&c, &filter, mnav_errorInvalid) == 0, "a NaN cost: invalid, in every call");
    filter = mnavDefaultQueryFilter();
    filter.enterCosts[5] = -1.0f;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "an entering cost below 0: past the bound, in every call");
    filter.enterCosts[5] = MNAV_MAX_ENTER_COST * 2.0f;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "an entering cost too dear: past the bound, in every call");
    filter.enterCosts[5] = (float)INFINITY;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "an infinite entering cost: past the bound, in every call");
    filter.enterCosts[5] = (float)NAN;
    CHECK(Refusing(&c, &filter, mnav_errorInvalid) == 0,
          "a NaN entering cost: invalid, in every call");
    filter = mnavDefaultQueryFilter();
    filter.kindCosts[40] = 0.0f;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "a link factor of 0: past the bound, in every call");
    filter.kindCosts[40] = MNAV_MAX_AREA_COST * 2.0f;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "a link factor too dear: past the bound, in every call");
    filter.kindCosts[40] = (float)INFINITY;
    CHECK(Refusing(&c, &filter, mnav_errorLimit) == 0,
          "an infinite link factor: past the bound, in every call");
    filter.kindCosts[40] = (float)NAN;
    CHECK(Refusing(&c, &filter, mnav_errorInvalid) == 0,
          "a NaN link factor: invalid, in every call");
    filter = (mnavQueryFilter){0};
    CHECK(Refusing(&c, &filter, mnav_errorInvalid) == 0,
          "not from the default: invalid, in every call");
    CHECK(corridor.polygonCount == before.polygonCount &&
              memcmp(&corridor.position, &before.position, sizeof(before.position)) == 0 &&
              memcmp(&corridor.target, &before.target, sizeof(before.target)) == 0 &&
              memcmp(buffer, kept, sizeof(kept)) == 0,
          "the corridor kept");
    // The same calls with no filter are made: the refusals above are the
    // filters'.
    CHECK(Refusing(&c, nullptr, mnav_success) == 0, "no filter: every call made");
    mnavDestroyGraph(s_graph);
    mnavDestroyGridFlow(c.gridFlow);
    mnavDestroyNavFlow(c.navFlow);
    mnavDestroyHierarchy(c.hierarchy);
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

int main(void)
{
    TestCostsChooseTheWay();
    TestStraightPathsWeighCosts();
    TestEnteringCosts();
    TestCheapAreasKeepTheSearchExact();
    TestExcludedAreasElsewhere();
    TestFiltersAreChecked();
    TestEveryCallChecksItsFilter();
    return s_failures == 0 ? 0 : 1;
}
