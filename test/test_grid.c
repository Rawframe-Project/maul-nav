// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Grid paths: jump point search and A*, on 8 neighbours and on 4, their
// limits and ends, and the costs of entering areas.

#include "defs_for.h"
#include "test_harness.h"
#include "world.h"

#include "maul-nav/bake.h"
#include "maul-nav/base.h"
#include "maul-nav/navmesh.h"
#include "maul-nav/query.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

// The hash of the random grids' paths, the same on every platform.
#define GRIDS_HASH 0x0a34bf9a8061707full

enum
{
    SIDE = 40
};

static mnavAreaType s_areas[SIDE * SIDE];

static mnavQuery* MakeQuery(int32_t nodes, float pathLength)
{
    mnavQueryDef def = mnavDefaultQueryDef();
    def.limits.nodes = nodes;
    def.limits.pathLength = pathLength;
    mnavQuery* query = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_success, "query");
    return query;
}

static mnavGrid Grid(int32_t width, int32_t height)
{
    return (mnavGrid){s_areas, width, height, 0.5f, mnav_gridMovesEight};
}

// A filter under which area 1 costs 1 as before but area 2, which no
// grid here holds, costs 2: the search is A*.
static mnavQueryFilter Weighted(void)
{
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    filter.costs[2] = 2.0f;
    return filter;
}

static void TestOpenGround(void)
{
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    mnavGrid grid = Grid(10, 10);
    mnavGridPath path;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 9}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.cellCount == 2 && path.cells[1].x == 9 &&
              fabs(path.cost - 9.0 * 1.4142135623730951 * 0.5) < 1e-12,
          "one diagonal");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 4}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.cellCount == 3 &&
              fabs(path.length - (4.0 * 1.4142135623730951 + 5.0) * 0.5) < 1e-12,
          "a diagonal, then straight");
    mnavQueryFilter weighted = Weighted();
    // A* may take another path of the same length, turning more often.
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 4}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound &&
              fabs(path.length - (4.0 * 1.4142135623730951 + 5.0) * 0.5) < 1e-12,
          "A* finds the same length");
    // One cost for every area, though not 1: still jump point search, at
    // that cost.
    mnavQueryFilter doubled = mnavDefaultQueryFilter();
    for (int32_t a = 0; a < MNAV_AREA_TYPES; ++a)
    {
        doubled.costs[a] = 2.0f;
    }
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 9}, &doubled,
                                 &path) == mnav_success &&
              path.cellCount == 2 && fabs(path.cost - 9.0 * 1.4142135623730951) < 1e-12,
          "twice the cost");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){3, 3}, (mnavCell){3, 3}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.cellCount == 1 && path.cost == 0.0,
          "already there");
    mnavDestroyQuery(query);
}

static void TestCornersAndBlocks(void)
{
    // A 2 by 2 grid open on one diagonal: no corner is cut.
    memset(s_areas, mnav_areaNone, sizeof(s_areas));
    s_areas[0] = 1;
    s_areas[3] = 1;
    mnavQuery* query = MakeQuery(64, 1000.0f);
    mnavGrid grid = Grid(2, 2);
    mnavGridPath path;
    mnavQueryFilter weighted = Weighted();
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 1}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cellCount == 1,
          "jump point search cuts no corner");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 1}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cellCount == 1,
          "nor does A*");
    // A filter that wants mnav_areaNone still finds those cells blocked.
    mnavQueryFilter none = mnavDefaultQueryFilter();
    none.areas |= 1u;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 0}, &none, &path) ==
                  mnav_success &&
              path.end == mnav_pathNone,
          "mnav_areaNone always blocks");
    // A blocked start: the start alone.
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){1, 0}, (mnavCell){1, 1}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cellCount == 1 && path.cells[0].x == 1,
          "a blocked start");
    mnavDestroyQuery(query);
}

static void TestCostsSteerA(void)
{
    // A 9 by 9 grid with a band of area 3 across the middle row but for
    // its last cell: dear enough, the path goes round by the gap.
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    for (int32_t x = 0; x < 8; ++x)
    {
        s_areas[4 * 9 + x] = 3;
    }
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    mnavGrid grid = Grid(9, 9);
    mnavGridPath path;
    mnavQueryFilter dear = mnavDefaultQueryFilter();
    dear.costs[3] = 50.0f;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){0, 8}, &dear, &path) ==
                  mnav_success &&
              path.end == mnav_pathFound && path.cost < 50.0 && path.length > 8.0,
          "round by the gap");
    dear.costs[3] = 1.5f;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){0, 8}, &dear, &path) ==
                  mnav_success &&
              path.end == mnav_pathFound && path.cellCount == 2 &&
              fabs(path.cost - (3.0 + 2.0 * 1.25 + 3.0) * 0.5) < 1e-12,
          "straight across a cheap band");
    // A path costs the same both ways, starting or ending on the band.
    mnavGridPath back;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 4}, (mnavCell){0, 8}, &dear, &path) ==
                  mnav_success &&
              mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 8}, (mnavCell){0, 4}, &dear,
                                     &back) == mnav_success &&
              path.cost == back.cost && fabs(path.cost - (1.25 + 3.0) * 0.5) < 1e-12,
          "the same cost both ways");
    mnavQueryFilter without = mnavDefaultQueryFilter();
    without.areas &= ~((uint64_t)1 << 3);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){0, 8}, &without,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.length > 8.0,
          "a left-out area blocks");
    mnavDestroyQuery(query);
}

static void TestLimitsAndEnds(void)
{
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    // A wall down column 20 with no gap.
    for (int32_t y = 0; y < SIDE; ++y)
    {
        s_areas[y * SIDE + 20] = mnav_areaNone;
    }
    mnavGrid grid = Grid(SIDE, SIDE);
    mnavGridPath path;
    mnavQueryFilter weighted = Weighted();
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){39, 0}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cells[path.cellCount - 1].x == 19,
          "walled off: as near as it gets");
    mnavDestroyQuery(query);
    query = MakeQuery(8, 1000.0f);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){39, 0}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathOutOfNodes,
          "out of nodes");
    mnavDestroyQuery(query);
    // A context's search limits bound it as its own limits do.
    query = MakeQuery(4096, 1000.0f);
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){8, 1000.0f}) == mnav_success &&
              mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){39, 0}, &weighted,
                                     &path) == mnav_success &&
              path.end == mnav_pathOutOfNodes,
          "bounded to 8 nodes");
    CHECK(mnavQuery_SetSearchLimits(query, (mnavSearchLimits){4096, 5.0f}) == mnav_success &&
              mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){19, 39}, nullptr,
                                     &path) == mnav_success &&
              path.end == mnav_pathTooLong && path.cellCount == 1,
          "bounded to 5 m");
    mnavDestroyQuery(query);
    query = MakeQuery(4096, 5.0f);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){19, 39}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathTooLong && path.cellCount == 1,
          "too long: no first step leads within the length");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){19, 39}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathTooLong && path.cellCount == 1,
          "nor under A*");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){40, 0}, nullptr,
                                 &path) == mnav_errorInvalid &&
              mnavQuery_FindGridPath(query, &grid, (mnavCell){-1, 0}, (mnavCell){1, 0}, nullptr,
                                     &path) == mnav_errorInvalid &&
              mnavQuery_FindGridPath(nullptr, &grid, (mnavCell){0, 0}, (mnavCell){1, 0}, nullptr,
                                     &path) == mnav_errorInvalid &&
              mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 0}, nullptr,
                                     nullptr) == mnav_errorInvalid,
          "cells outside, NULL arguments");
    mnavGrid bad = grid;
    bad.cellSize = 0.0f;
    CHECK(mnavQuery_FindGridPath(query, &bad, (mnavCell){0, 0}, (mnavCell){1, 0}, nullptr, &path) ==
              mnav_errorInvalid,
          "no cell size");
    bad = grid;
    bad.width = MNAV_MAX_GRID_SIDE + 1;
    CHECK(mnavQuery_FindGridPath(query, &bad, (mnavCell){0, 0}, (mnavCell){1, 0}, nullptr, &path) ==
              mnav_errorLimit,
          "too wide");
    bad = grid;
    bad.areas = nullptr;
    CHECK(mnavQuery_FindGridPath(query, &bad, (mnavCell){0, 0}, (mnavCell){1, 0}, nullptr, &path) ==
              mnav_errorInvalid,
          "no areas");
    mnavQueryFilter broken = mnavDefaultQueryFilter();
    broken.cookie = 0;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 0}, &broken,
                                 &path) == mnav_errorInvalid,
          "a filter not from the default");
    mnavDestroyQuery(query);
}

static void TestWalledOffJumpsStopNearest(void)
{
    // A 5 by 3 grid with column 3 closed: jump point search makes no node
    // past the start, yet the path runs to the cell it passed nearest the
    // end, as A*'s does.
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    for (int32_t y = 0; y < 3; ++y)
    {
        s_areas[y * 5 + 3] = mnav_areaNone;
    }
    mnavGrid grid = Grid(5, 3);
    mnavGridPath path;
    mnavQueryFilter weighted = Weighted();
    mnavQuery* query = MakeQuery(64, 1000.0f);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 1}, (mnavCell){4, 1}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cellCount == 2 && path.cells[0].x == 0 &&
              path.cells[0].y == 1 && path.cells[1].x == 2 && path.cells[1].y == 1 &&
              path.length == 1.0 && path.cost == 1.0,
          "jump point search: to column 2");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 1}, (mnavCell){4, 1}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cellCount == 2 && path.cells[1].x == 2 &&
              path.cells[1].y == 1 && path.length == 1.0,
          "A*: the same");
    // On a 6 by 3 grid with column 4 closed, from a corner, the nearest
    // cell passed lies across a diagonal and then along a side: the path
    // turns once on the way.
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    for (int32_t y = 0; y < 3; ++y)
    {
        s_areas[y * 6 + 4] = mnav_areaNone;
    }
    grid = Grid(6, 3);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){5, 2}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cellCount == 3 && path.cells[1].x == 2 &&
              path.cells[1].y == 2 && path.cells[2].x == 3 && path.cells[2].y == 2 &&
              path.length == 2.0 * 1.4142135623730951 * 0.5 + 0.5,
          "across a diagonal, then along a side");
    mnavDestroyQuery(query);
}

static void TestPathAsLongAsTheLimit(void)
{
    // Four cells of 0.5 m along a row: 2 m, exactly the length allowed.
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    mnavGrid grid = Grid(SIDE, SIDE);
    mnavGridPath path;
    mnavQueryFilter weighted = Weighted();
    mnavQuery* query = MakeQuery(4096, 2.0f);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){4, 0}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.length == 2.0,
          "a path as long as the limit is found");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){4, 0}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.length == 2.0,
          "and under A*");
    mnavDestroyQuery(query);
}

// The octile distance between two cells, in cells.
static double Octile(mnavCell a, mnavCell b)
{
    double dx = fabs((double)a.x - (double)b.x);
    double dy = fabs((double)a.y - (double)b.y);
    double low = dx < dy ? dx : dy;
    double high = dx < dy ? dy : dx;
    return (high - low) + low * 1.4142135623730951;
}

static void TestJumpsMatchAStar(void)
{
    // On random grids, a fifth to a third blocked, jump point search and A*
    // agree on whether the end is reached, on the cost, and short of the
    // end on how near it they stop; every path is pinned.
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    mnavGrid grid = Grid(SIDE, SIDE);
    mnavQueryFilter weighted = Weighted();
    uint32_t state = 99;
    uint64_t hash = MNAV_HASH_INIT;
    int32_t found = 0;
    int32_t agree = 0;
    for (int32_t trial = 0; trial < 300; ++trial)
    {
        uint32_t blocked = 13 + (uint32_t)trial % 9;
        for (int32_t i = 0; i < SIDE * SIDE; ++i)
        {
            state = state * 1664525u + 1013904223u;
            s_areas[i] = (state >> 8) % 64u < blocked ? mnav_areaNone : mnav_areaWalkable;
        }
        state = state * 1664525u + 1013904223u;
        mnavCell a = {(int32_t)(state >> 8) % SIDE, (int32_t)(state >> 16) % SIDE};
        state = state * 1664525u + 1013904223u;
        mnavCell b = {(int32_t)(state >> 8) % SIDE, (int32_t)(state >> 16) % SIDE};
        s_areas[a.y * SIDE + a.x] = mnav_areaWalkable;
        s_areas[b.y * SIDE + b.x] = mnav_areaWalkable;
        mnavGridPath jumps;
        mnavGridPath plain;
        CHECK(mnavQuery_FindGridPath(query, &grid, a, b, nullptr, &jumps) == mnav_success, "jumps");
        // The end as one byte, whatever the width of its type.
        const uint8_t endByte = (uint8_t)jumps.end;
        hash = mnavHash64(hash, &endByte, (int64_t)sizeof(endByte));
        hash = mnavHash64(hash, &jumps.cost, (int64_t)sizeof(jumps.cost));
        hash = mnavHash64(hash, jumps.cells, (int64_t)((size_t)jumps.cellCount * sizeof(mnavCell)));
        double cost = jumps.cost;
        mnavPathEnd end = jumps.end;
        mnavCell nearJumps = jumps.cells[jumps.cellCount - 1];
        CHECK(mnavQuery_FindGridPath(query, &grid, a, b, &weighted, &plain) == mnav_success, "A*");
        hash = mnavHash64(hash, plain.cells, (int64_t)((size_t)plain.cellCount * sizeof(mnavCell)));
        found += end == mnav_pathFound ? 1 : 0;
        // Short of the end, both stop as near it: A* makes a node of every
        // cell it reaches, jump point search passes over most.
        mnavCell nearPlain = plain.cells[plain.cellCount - 1];
        agree += end == plain.end &&
                         (end != mnav_pathFound || fabs(cost - plain.cost) <= 1e-9 * plain.cost) &&
                         Octile(nearJumps, b) == Octile(nearPlain, b)
                     ? 1
                     : 0;
    }
    printf("GRIDS_HASH=%016llx found=%d agree=%d of 300\n", (unsigned long long)hash, found, agree);
    CHECK(agree == 300 && found > 150, "the same ends and costs");
    CHECK(hash == GRIDS_HASH, "the pinned hash");
    mnavDestroyQuery(query);
}

// Whether every stretch of a path runs across sides only: its turning
// cells share a row or a column with the next.
static bool AcrossSides(const mnavGridPath* path)
{
    bool across = true;
    for (int32_t i = 0; i + 1 < path->cellCount; ++i)
    {
        across = across && (path->cells[i].x == path->cells[i + 1].x ||
                            path->cells[i].y == path->cells[i + 1].y);
    }
    return across;
}

static void TestFourNeighbours(void)
{
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    mnavGrid grid = Grid(10, 10);
    grid.moves = mnav_gridMovesFour;
    mnavQueryFilter weighted = Weighted();
    mnavGridPath path;
    // (0, 0) to (9, 4): 13 steps of 0.5 m across sides, by both searches.
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 4}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.length == 6.5 && path.cost == 6.5 &&
              path.cells[path.cellCount - 1].x == 9 && path.cells[path.cellCount - 1].y == 4 &&
              AcrossSides(&path),
          "across sides only");
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 4}, &weighted,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound && path.length == 6.5 && AcrossSides(&path),
          "and with costs");
    mnavDestroyQuery(query);
    // Within 6 m: the 8 neighbours reach (9, 4) in 5.33 m, the 4 need
    // 6.5 m and take no first step, as the Manhattan distance says.
    query = MakeQuery(4096, 6.0f);
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 4}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathTooLong && path.cellCount == 1,
          "the Manhattan distance bounds the length");
    grid.moves = mnav_gridMovesEight;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){9, 4}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathFound,
          "where the octile one does not");
    // The 2 by 2 grid open on one diagonal has no way on 4 either.
    memset(s_areas, mnav_areaNone, sizeof(s_areas));
    s_areas[0] = 1;
    s_areas[3] = 1;
    grid = Grid(2, 2);
    grid.moves = mnav_gridMovesFour;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 1}, nullptr,
                                 &path) == mnav_success &&
              path.end == mnav_pathNone && path.cellCount == 1,
          "no way round a diagonal");
    grid.moves = 2;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 1}, nullptr,
                                 &path) == mnav_errorInvalid,
          "moves neither 8 nor 4");
    grid.moves = -1;
    CHECK(mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){1, 1}, nullptr,
                                 &path) == mnav_errorInvalid,
          "negative moves");
    mnavDestroyQuery(query);
}

enum
{
    // The side of the grids the 4-neighbour search is checked on.
    SMALL = 24
};

// The cheapest cost from a to every cell over 4 neighbours, by Dijkstra's
// search with a scan for the cheapest open cell; INFINITY where none.
static void FourCosts(const mnavQueryFilter* filter, mnavCell a, double costs[SMALL * SMALL])
{
    bool done[SMALL * SMALL];
    for (int32_t c = 0; c < SMALL * SMALL; ++c)
    {
        costs[c] = (double)INFINITY;
        done[c] = false;
    }
    costs[a.y * SMALL + a.x] = 0.0;
    for (;;)
    {
        int32_t best = -1;
        for (int32_t c = 0; c < SMALL * SMALL; ++c)
        {
            if (!done[c] && isfinite(costs[c]) && (best < 0 || costs[c] < costs[best]))
            {
                best = c;
            }
        }
        if (best < 0)
        {
            return;
        }
        done[best] = true;
        static const int32_t steps[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
        for (int32_t d = 0; d < 4; ++d)
        {
            int32_t x = best % SMALL + steps[d][0];
            int32_t y = best / SMALL + steps[d][1];
            if (x < 0 || y < 0 || x >= SMALL || y >= SMALL ||
                s_areas[y * SMALL + x] == mnav_areaNone)
            {
                continue;
            }
            double step = 0.5 *
                          ((double)filter->costs[s_areas[best]] +
                           (double)filter->costs[s_areas[y * SMALL + x]]) *
                          0.5;
            if (costs[best] + step < costs[y * SMALL + x])
            {
                costs[y * SMALL + x] = costs[best] + step;
            }
        }
    }
}

static void TestFourMatchesDijkstra(void)
{
    // On random grids of open ground, a dearer area and walls, the search
    // on 4 neighbours reaches exactly the cells Dijkstra's search reaches,
    // at its cost, both with one cost for every area and with costs.
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    mnavGrid grid = Grid(SMALL, SMALL);
    grid.moves = mnav_gridMovesFour;
    mnavQueryFilter costly = mnavDefaultQueryFilter();
    costly.costs[2] = 3.5f;
    uint32_t state = 7;
    int32_t found = 0;
    int32_t agree = 0;
    static double costs[SMALL * SMALL];
    for (int32_t trial = 0; trial < 60; ++trial)
    {
        for (int32_t i = 0; i < SMALL * SMALL; ++i)
        {
            state = state * 1664525u + 1013904223u;
            uint32_t r = (state >> 8) % 16u;
            s_areas[i] = r < 4u ? mnav_areaNone : (mnavAreaType)(r < 11u ? 1u : 2u);
        }
        state = state * 1664525u + 1013904223u;
        mnavCell a = {(int32_t)(state >> 8) % SMALL, (int32_t)(state >> 16) % SMALL};
        state = state * 1664525u + 1013904223u;
        mnavCell b = {(int32_t)(state >> 8) % SMALL, (int32_t)(state >> 16) % SMALL};
        s_areas[a.y * SMALL + a.x] = mnav_areaWalkable;
        s_areas[b.y * SMALL + b.x] = mnav_areaWalkable;
        const mnavQueryFilter* filter = trial % 2 == 0 ? &costly : nullptr;
        mnavQueryFilter plain = mnavDefaultQueryFilter();
        FourCosts(filter != nullptr ? filter : &plain, a, costs);
        double want = costs[b.y * SMALL + b.x];
        mnavGridPath path;
        CHECK(mnavQuery_FindGridPath(query, &grid, a, b, filter, &path) == mnav_success, "search");
        bool reached = path.end == mnav_pathFound;
        found += reached ? 1 : 0;
        agree += reached == isfinite(want) &&
                         (!reached ||
                          (fabs(path.cost - want) <= 1e-9 * (1.0 + want) && AcrossSides(&path)))
                     ? 1
                     : 0;
    }
    printf("four neighbours: found=%d agree=%d of 60\n", found, agree);
    CHECK(agree == 60 && found > 30, "Dijkstra's ends and costs");
    mnavDestroyQuery(query);
}

// A row of five cells of area 1 with a door of area 2 in its middle, (2,
// 1), between two rows of area 1: through the door 2 m, round it on 4
// neighbours 3 m.
static void TestEnteringCosts(void)
{
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    s_areas[1 * 5 + 2] = 2u;
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    mnavGrid grid = Grid(5, 3);
    grid.moves = mnav_gridMovesFour;
    const mnavCell start = {0, 1};
    const mnavCell end = {4, 1};
    mnavQueryFilter filter = mnavDefaultQueryFilter();
    mnavGridPath path;
    CHECK(mnavQuery_FindGridPath(query, &grid, start, end, &filter, &path) == mnav_success &&
              path.end == mnav_pathFound && path.cost == 2.0 && path.length == 2.0 &&
              path.cellCount == 2,
          "through the door");
    // Entering the door at 0.75: 2.75, still cheaper than 3 round it, and
    // paid once, not again on leaving it for area 1.
    filter.enterCosts[2] = 0.75f;
    CHECK(mnavQuery_FindGridPath(query, &grid, start, end, &filter, &path) == mnav_success &&
              path.end == mnav_pathFound && path.cost == 2.75 && path.length == 2.0 &&
              path.cellCount == 2,
          "through the door, paying to enter it");
    filter.enterCosts[2] = 1.25f;
    CHECK(mnavQuery_FindGridPath(query, &grid, start, end, &filter, &path) == mnav_success &&
              path.end == mnav_pathFound && path.cost == 3.0 && path.length == 3.0,
          "round it at 3.25 through it");
    // Area 1 dear to enter: the start lies in it and pays nothing, but
    // leaving the door back into it would.
    filter = mnavDefaultQueryFilter();
    filter.enterCosts[1] = 5.0f;
    CHECK(mnavQuery_FindGridPath(query, &grid, start, end, &filter, &path) == mnav_success &&
              path.end == mnav_pathFound && path.cost == 3.0 && path.length == 3.0,
          "round it, never leaving area 1");
    // Excluded areas cost nothing to enter: area 2 left out, its entering
    // cost is never read, and the way round costs what it costs.
    filter = mnavDefaultQueryFilter();
    filter.areas &= ~((uint64_t)1 << 2);
    filter.enterCosts[2] = 1000.0f;
    CHECK(mnavQuery_FindGridPath(query, &grid, start, end, &filter, &path) == mnav_success &&
              path.end == mnav_pathFound && path.cost == 3.0,
          "the door left out");
    // On 8 neighbours every area costs 1, so jump point search would run;
    // an entering cost makes it A*, which steps diagonally past the door.
    grid.moves = mnav_gridMovesEight;
    CHECK(mnavQuery_FindGridPath(query, &grid, start, end, nullptr, &path) == mnav_success &&
              path.end == mnav_pathFound && path.cost == 2.0,
          "straight through on 8");
    filter = mnavDefaultQueryFilter();
    filter.enterCosts[2] = 10.0f;
    const double diagonal = 1.4142135623730951 * (double)0.5f;
    CHECK(mnavQuery_FindGridPath(query, &grid, start, end, &filter, &path) == mnav_success &&
              path.end == mnav_pathFound && path.cost == path.length &&
              path.cost == 0.5 + diagonal + diagonal + 0.5,
          "past the door on 8");
    mnavDestroyQuery(query);
}

static void TestEndsASlicedSearch(void)
{
    // A grid search in a context ends the navmesh search sliced in it.
    LoadWorldTiles();
    mnavBakeDef def = mnavDefaultBakeDef();
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    CHECK(mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success &&
              mnavNavmesh_StageTile(navmesh, s_tiles[0], s_sizes[0]).result == mnav_success &&
              mnavNavmesh_Commit(navmesh) == mnav_success,
          "a navmesh");
    mnavNearest a;
    mnavNearest b;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){2.0, 0.0, 2.0}, (mnavVec3){1.0f, 2.0f, 1.0f},
                                  nullptr, &a) == mnav_success &&
              mnavNavmesh_FindNearest(navmesh, (mnavPos3){28.0, 0.0, 28.0},
                                      (mnavVec3){1.0f, 2.0f, 1.0f}, nullptr, &b) == mnav_success,
          "ends");
    mnavQuery* query = MakeQuery(4096, 1000.0f);
    memset(s_areas, mnav_areaWalkable, sizeof(s_areas));
    mnavGrid grid = Grid(4, 4);
    mnavGridPath path;
    bool ended = false;
    CHECK(mnavQuery_BeginPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr) ==
                  mnav_success &&
              mnavQuery_FindGridPath(query, &grid, (mnavCell){0, 0}, (mnavCell){3, 3}, nullptr,
                                     &path) == mnav_success &&
              mnavQuery_ContinuePath(query, navmesh, 16, &ended) == mnav_errorState,
          "the sliced search ended");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
}

int main(void)
{
    TestOpenGround();
    TestCornersAndBlocks();
    TestCostsSteerA();
    TestLimitsAndEnds();
    TestWalledOffJumpsStopNearest();
    TestPathAsLongAsTheLimit();
    TestJumpsMatchAStar();
    TestFourNeighbours();
    TestFourMatchesDijkstra();
    TestEnteringCosts();
    TestEndsASlicedSearch();
    return s_failures == 0 ? 0 : 1;
}
