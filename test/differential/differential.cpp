// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The differential harness: bakes each scene with Recast and
// with Maul Nav at the same settings, then for a fixed set of point pairs
// on the navmesh compares whether each library reaches the end and how
// long its straight path is, and whether a ray from one point toward the
// other stops at a wall, and where. Recast builds one untiled mesh with layer
// regions, as Maul Nav partitions; Maul Nav bakes 32 m tiles. Test only:
// neither Recast nor Detour is ever linked into the library.
//
// It also measures what each costs, reported and never gated, with
// Recast baking the same 32 m tiles as Maul Nav and Detour querying that
// tiled navmesh: a scene's bake and a tile's; a pair's path, whole and by
// stage (the two nearest polygons, the search, the straight path along
// the corridor), and a ray between the pair's points; the nodes a search
// makes and the navmesh's bytes. Each is counted in user-space
// instructions retired where Linux's perf_event_open allows, steady on a
// loaded machine, and timed, the best of five runs.

#include "DetourNavMesh.h"
#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"
#include "DetourNode.h"
#include "Recast.h"
#include "diff.h"

#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <vector>

#if defined(__has_include)
#if __has_include(<valgrind/callgrind.h>)
#include <valgrind/callgrind.h>
#endif
#endif
#if !defined(CALLGRIND_ZERO_STATS)
#define CALLGRIND_ZERO_STATS
#define CALLGRIND_DUMP_STATS_AT(label) (void)(label)
#endif

#if defined(__linux__)
#include <linux/perf_event.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace
{

// Prints what Recast reports going wrong.
class Context : public rcContext
{
  protected:
    void doLog(const rcLogCategory category, const char* message, const int) override
    {
        if (category != RC_LOG_PROGRESS)
        {
            std::fprintf(stderr, "recast: %s\n", message);
        }
    }
};

// GitHub's step summary when the run has one (GITHUB_STEP_SUMMARY, which
// a job's container sees too), so that the report shows on the job's page
// though the test passes and its log keeps no output; NULL otherwise.
std::FILE* s_summary = nullptr;

// Prints the report's text, and appends it to the step summary.
#if defined(__GNUC__)
__attribute__((format(printf, 1, 2)))
#endif
void Say(const char* format, ...)
{
    std::va_list args;
    va_start(args, format);
    if (s_summary != nullptr)
    {
        std::va_list again;
        va_copy(again, args);
        std::vfprintf(s_summary, format, again);
        va_end(again);
    }
    std::vprintf(format, args);
    va_end(args);
}

// Opens the step summary, the report in a block of fixed width.
void OpenSummary()
{
    const char* path = std::getenv("GITHUB_STEP_SUMMARY");
    s_summary = path != nullptr && path[0] != '\0' ? std::fopen(path, "a") : nullptr;
    if (s_summary != nullptr)
    {
        std::fprintf(s_summary,
                     "### The differential harness against Recast and Detour\n\n```text\n");
    }
}

void CloseSummary()
{
    if (s_summary != nullptr)
    {
        std::fprintf(s_summary, "```\n");
        std::fclose(s_summary);
        s_summary = nullptr;
    }
}

// The pairs per scene, and the floors the shares must reach: reachability
// agreeing; lengths within 5% or 0.25 m of each other; Maul Nav's no
// longer than that beyond Detour's; and the scene's summed lengths within
// 2% of each other.
constexpr int kPairs = 200;
constexpr double kReachFloor = 0.97;
constexpr double kLengthFloor = 0.90;
constexpr double kNotLongerFloor = 0.95;
constexpr double kSumBound = 0.02;
// With the strip at 4 per meter, the paths are compared by what they
// cost, and the lengths' floor is this lower: Detour prices a way through
// portal midpoints, and in the strip each meter it misjudges costs four,
// so its path is the cheapest less often than its path is the shortest;
// and Detour pulls its corridor by length, where Maul Nav's straight path
// weighs the costs. Maul Nav's paths' summed costs stay within kSumBound
// above Detour's, with no bound below.
constexpr double kCostLengthFloor = 0.70;
// The corners a printed path shows at most.
constexpr int kCorners = 64;

struct Detour
{
    dtNavMesh* mesh = nullptr;
    dtNavMeshQuery* query = nullptr;
    // The filter the paths, and the points they snap, use.
    dtQueryFilter filter;
    ~Detour()
    {
        dtFreeNavMeshQuery(query);
        dtFreeNavMesh(mesh);
    }
};

// Recast's solo build at Maul Nav's default def: cells of 0.25 by 0.125
// m, an agent 2 m tall, 0.5 m wide, stepping 0.75 m, on slopes to 45
// degrees; edges to 12 m and 0.3 m off; regions of 2 square meters;
// detail samples every 1.5 m within 0.125 m.
// The side of a tile, in meters, as Maul Nav bakes them, and Recast's
// border round a tile, in cells: the agent's radius and 3, as Recast's
// tile sample sets it.
constexpr float kTileSide = 32.0f;
constexpr int kTileBorder = 2 + 3;

// The column or row of the tile holding a coordinate, as Maul Nav's.
int TileOf(float v)
{
    return static_cast<int>(std::floor(v / kTileSide));
}

// A tile's column and row.
struct TileAt
{
    int x;
    int z;
};

// Recast's bake of a scene into Detour's navmesh data, which the caller
// frees with dtFree; the ground within area, when it is given, of area
// type 2 and flag 2, as Recast's sample marks its convex volumes, after
// the erosion. With a tile, only that tile, with kTileBorder cells round
// it, as Recast's tile sample bakes it; a tile with no polygon gives no
// data, and true.
bool Bake(const DiffScene& scene, unsigned char** dataOut, int* sizeOut,
          const DiffArea* area = nullptr, const TileAt* tile = nullptr)
{
    rcConfig cfg{};
    cfg.cs = 0.25f;
    cfg.ch = 0.125f;
    cfg.walkableSlopeAngle = 45.0f;
    cfg.walkableHeight = 16;
    cfg.walkableClimb = 6;
    cfg.walkableRadius = 2;
    cfg.maxEdgeLen = 48;
    cfg.maxSimplificationError = 1.2f;
    cfg.minRegionArea = 32;
    cfg.mergeRegionArea = 400;
    cfg.maxVertsPerPoly = 6;
    cfg.detailSampleDist = 1.5f;
    cfg.detailSampleMaxError = 0.125f;
    rcCalcBounds(scene.vertices, scene.vertexCount, cfg.bmin, cfg.bmax);
    rcCalcGridSize(cfg.bmin, cfg.bmax, cfg.cs, &cfg.width, &cfg.height);
    if (tile != nullptr)
    {
        cfg.tileSize = static_cast<int>(kTileSide / cfg.cs);
        cfg.borderSize = kTileBorder;
        cfg.width = cfg.tileSize + 2 * cfg.borderSize;
        cfg.height = cfg.width;
        float pad = static_cast<float>(cfg.borderSize) * cfg.cs;
        cfg.bmin[0] = static_cast<float>(tile->x) * kTileSide - pad;
        cfg.bmin[2] = static_cast<float>(tile->z) * kTileSide - pad;
        cfg.bmax[0] = static_cast<float>(tile->x + 1) * kTileSide + pad;
        cfg.bmax[2] = static_cast<float>(tile->z + 1) * kTileSide + pad;
    }
    Context ctx;
    rcHeightfield* hf = rcAllocHeightfield();
    rcCompactHeightfield* chf = rcAllocCompactHeightfield();
    rcContourSet* cset = rcAllocContourSet();
    rcPolyMesh* pmesh = rcAllocPolyMesh();
    rcPolyMeshDetail* dmesh = rcAllocPolyMeshDetail();
    std::vector<unsigned char> areas(static_cast<size_t>(scene.triangleCount), 0);
    rcMarkWalkableTriangles(&ctx, cfg.walkableSlopeAngle, scene.vertices, scene.vertexCount,
                            scene.indices, scene.triangleCount, areas.data());
    bool good =
        rcCreateHeightfield(&ctx, *hf, cfg.width, cfg.height, cfg.bmin, cfg.bmax, cfg.cs, cfg.ch) &&
        rcRasterizeTriangles(&ctx, scene.vertices, scene.vertexCount, scene.indices, areas.data(),
                             scene.triangleCount, *hf, cfg.walkableClimb);
    if (good)
    {
        rcFilterLowHangingWalkableObstacles(&ctx, cfg.walkableClimb, *hf);
        rcFilterLedgeSpans(&ctx, cfg.walkableHeight, cfg.walkableClimb, *hf);
        rcFilterWalkableLowHeightSpans(&ctx, cfg.walkableHeight, *hf);
    }
    good = good &&
           rcBuildCompactHeightfield(&ctx, cfg.walkableHeight, cfg.walkableClimb, *hf, *chf) &&
           rcErodeWalkableArea(&ctx, cfg.walkableRadius, *chf);
    if (good && area != nullptr)
    {
        const float ring[12] = {area->x0, 0.0f, area->z0, area->x1, 0.0f, area->z0,
                                area->x1, 0.0f, area->z1, area->x0, 0.0f, area->z1};
        rcMarkConvexPolyArea(&ctx, ring, 4, -1000.0f, 1000.0f, 2, *chf);
    }
    good = good && rcBuildLayerRegions(&ctx, *chf, cfg.borderSize, cfg.minRegionArea) &&
           rcBuildContours(&ctx, *chf, cfg.maxSimplificationError, cfg.maxEdgeLen, *cset) &&
           rcBuildPolyMesh(&ctx, *cset, cfg.maxVertsPerPoly, *pmesh) &&
           rcBuildPolyMeshDetail(&ctx, *pmesh, *chf, cfg.detailSampleDist, cfg.detailSampleMaxError,
                                 *dmesh);
    unsigned char* data = nullptr;
    int size = 0;
    if (good && (tile == nullptr || pmesh->npolys > 0))
    {
        for (int i = 0; i < pmesh->npolys; ++i)
        {
            pmesh->flags[i] = pmesh->areas[i] == 2 ? 2 : 1;
        }
        dtNavMeshCreateParams params{};
        params.verts = pmesh->verts;
        params.vertCount = pmesh->nverts;
        params.polys = pmesh->polys;
        params.polyAreas = pmesh->areas;
        params.polyFlags = pmesh->flags;
        params.polyCount = pmesh->npolys;
        params.nvp = pmesh->nvp;
        params.detailMeshes = dmesh->meshes;
        params.detailVerts = dmesh->verts;
        params.detailVertsCount = dmesh->nverts;
        params.detailTris = dmesh->tris;
        params.detailTriCount = dmesh->ntris;
        params.walkableHeight = 2.0f;
        params.walkableRadius = 0.5f;
        params.walkableClimb = 0.75f;
        rcVcopy(params.bmin, pmesh->bmin);
        rcVcopy(params.bmax, pmesh->bmax);
        params.cs = cfg.cs;
        params.ch = cfg.ch;
        params.buildBvTree = true;
        if (tile != nullptr)
        {
            params.tileX = tile->x;
            params.tileY = tile->z;
        }
        good = dtCreateNavMeshData(&params, &data, &size);
    }
    rcFreePolyMeshDetail(dmesh);
    rcFreePolyMesh(pmesh);
    rcFreeContourSet(cset);
    rcFreeCompactHeightfield(chf);
    rcFreeHeightField(hf);
    *dataOut = data;
    *sizeOut = size;
    return good;
}

// Recast's bake of a scene, loaded into Detour.
bool Build(const DiffScene& scene, Detour& out, const DiffArea* area = nullptr)
{
    unsigned char* data = nullptr;
    int size = 0;
    if (!Bake(scene, &data, &size, area))
    {
        return false;
    }
    out.mesh = dtAllocNavMesh();
    out.query = dtAllocNavMeshQuery();
    if (dtStatusFailed(out.mesh->init(data, size, DT_TILE_FREE_DATA)))
    {
        dtFree(data);
        return false;
    }
    // Detour's node pool indexes with 16 bits.
    return dtStatusSucceed(out.query->init(out.mesh, 32768));
}

// The tiles of a scene's bounds, as Maul Nav bakes them.
std::vector<TileAt> Tiles(const DiffScene& scene)
{
    float lo[3];
    float hi[3];
    rcCalcBounds(scene.vertices, scene.vertexCount, lo, hi);
    std::vector<TileAt> tiles;
    for (int z = TileOf(lo[2]); z <= TileOf(hi[2]); ++z)
    {
        for (int x = TileOf(lo[0]); x <= TileOf(hi[0]); ++x)
        {
            tiles.push_back({x, z});
        }
    }
    return tiles;
}

// Recast's bake of every tile of a scene, loaded into one Detour navmesh
// of kTileSide tiles from the origin, as Maul Nav's; bytes receives the
// tiles' data in all.
bool BuildTiled(const DiffScene& scene, Detour& out, int64_t* bytes)
{
    *bytes = 0;
    dtNavMeshParams params{};
    params.tileWidth = kTileSide;
    params.tileHeight = kTileSide;
    params.maxTiles = 1024;
    params.maxPolys = 4096;
    out.mesh = dtAllocNavMesh();
    out.query = dtAllocNavMeshQuery();
    if (dtStatusFailed(out.mesh->init(&params)))
    {
        return false;
    }
    for (const TileAt& tile : Tiles(scene))
    {
        unsigned char* data = nullptr;
        int size = 0;
        if (!Bake(scene, &data, &size, nullptr, &tile))
        {
            return false;
        }
        if (data != nullptr &&
            dtStatusFailed(out.mesh->addTile(data, size, DT_TILE_FREE_DATA, 0, nullptr)))
        {
            dtFree(data);
            return false;
        }
        *bytes += size;
    }
    return dtStatusSucceed(out.query->init(out.mesh, 32768));
}

// Detour's answer, as DiffMaulPath gives Maul Nav's.
int DetourPath(const Detour& d, const float a[3], const float b[3], double* length, int* nodes,
               DiffRoute* route = nullptr)
{
    const dtQueryFilter& filter = d.filter;
    const float extents[3] = {0.5f, 2.0f, 0.5f};
    dtPolyRef start = 0;
    dtPolyRef end = 0;
    float s[3];
    float e[3];
    d.query->findNearestPoly(a, extents, &filter, &start, s);
    d.query->findNearestPoly(b, extents, &filter, &end, e);
    if (start == 0 || end == 0)
    {
        return -1;
    }
    static dtPolyRef path[4096];
    int count = 0;
    dtStatus status = d.query->findPath(start, end, s, e, &filter, path, &count, 4096);
    if (nodes != nullptr)
    {
        *nodes = d.query->getNodePool()->getNodeCount();
    }
    if (dtStatusFailed(status) || (status & DT_PARTIAL_RESULT) != 0 || count == 0 ||
        path[count - 1] != end)
    {
        return 0;
    }
    static float points[256 * 3];
    int pointCount = 0;
    d.query->findStraightPath(s, e, path, count, points, nullptr, nullptr, &pointCount, 256);
    double sum = 0.0;
    for (int i = 0; i + 1 < pointCount; ++i)
    {
        const float* p = &points[i * 3];
        const float* q = &points[(i + 1) * 3];
        double dx = q[0] - p[0];
        double dy = q[1] - p[1];
        double dz = q[2] - p[2];
        sum += std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    *length = sum;
    if (route != nullptr)
    {
        route->cornerCount = pointCount;
        route->polygonCount = count;
        for (int i = 0; i < pointCount && i < route->capacity; ++i)
        {
            for (int k = 0; k < 3; ++k)
            {
                route->corners[i * 3 + k] = points[i * 3 + k];
            }
        }
    }
    return 1;
}

// Detour's ray, as DiffMaulRaycast gives Maul Nav's.
int DetourRaycast(const Detour& d, const float a[3], const float b[3], float start[3], double* t,
                  float normal[3])
{
    dtQueryFilter filter;
    const float extents[3] = {0.5f, 2.0f, 0.5f};
    dtPolyRef ref = 0;
    d.query->findNearestPoly(a, extents, &filter, &ref, start);
    if (ref == 0)
    {
        return -1;
    }
    float hit = 0.0f;
    static dtPolyRef path[4096];
    int count = 0;
    dtStatus status = d.query->raycast(ref, start, b, &filter, &hit, normal, path, &count, 4096);
    if (dtStatusFailed(status) || (status & DT_BUFFER_TOO_SMALL) != 0)
    {
        return 2;
    }
    if (hit == FLT_MAX)
    {
        return 0;
    }
    *t = static_cast<double>(hit);
    return 1;
}

// The walls of the polygons Detour's ray from a toward b went through,
// as getPolyWallSegments gives them: their count, up to capacity, with
// each wall's two ends as six floats in segments; -1 when a has no
// polygon near or the ray ended another way; -2 when more lie there than
// capacity holds.
int DetourRayWalls(const Detour& d, const float a[3], const float b[3], float* segments,
                   int capacity)
{
    dtQueryFilter filter;
    const float extents[3] = {0.5f, 2.0f, 0.5f};
    dtPolyRef ref = 0;
    float start[3];
    d.query->findNearestPoly(a, extents, &filter, &ref, start);
    if (ref == 0)
    {
        return -1;
    }
    float hit = 0.0f;
    float normal[3];
    static dtPolyRef path[4096];
    int count = 0;
    dtStatus status = d.query->raycast(ref, start, b, &filter, &hit, normal, path, &count, 4096);
    if (dtStatusFailed(status) || (status & DT_BUFFER_TOO_SMALL) != 0)
    {
        return -1;
    }
    int total = 0;
    for (int i = 0; i < count; ++i)
    {
        float walls[DT_VERTS_PER_POLYGON * 6];
        int n = 0;
        status = d.query->getPolyWallSegments(path[i], &filter, walls, nullptr, &n,
                                              DT_VERTS_PER_POLYGON);
        if (dtStatusFailed(status) || total + n > capacity)
        {
            return -2;
        }
        std::memcpy(&segments[total * 6], walls, sizeof(float) * 6 * static_cast<std::size_t>(n));
        total += n;
    }
    return total;
}

// Where a ray from start toward b stopped on the ground, t of the way.
void Along(const float start[3], const float b[3], double t, double out[2])
{
    double sx = static_cast<double>(start[0]);
    double sz = static_cast<double>(start[2]);
    out[0] = sx + t * (static_cast<double>(b[0]) - sx);
    out[1] = sz + t * (static_cast<double>(b[2]) - sz);
}

// Rays both libraries cast from the same pair's first point toward its
// second: whether both stop at a wall or both reach the end, and, when
// both stop, whether the points they stop at lie within 0.25 m of each
// other on the ground. Every pair they disagree on is printed, with
// whether the other library has a wall within kWallBand of each point a
// ray stopped at: each simplifies its walls to within 0.3 m of the cells
// they follow (Recast's maxSimplificationError of 1.2 cells, Maul Nav's
// maxEdgeError), so the same wall of the two navmeshes may stand up to
// 0.6 m apart, and a ray may stop at one and pass the other's corner.
// A pair both stop on is banded when, besides, the ray that went farther
// stops within kWallBand past the other's stop; a pair one stops on and
// the other passes is grazed when, besides, the ray that passed crossed
// none of its own library's walls near the other's stop, so that it
// passes a wall only the other has. So that this check is seen to work,
// every ray that stopped must cross its own library's walls near its stop
// when it goes on to the end, and walls that cannot be read fail both. A pair passes only as
// kRayAllowed lists it, by scene, index and kind, so a change in which pairs disagree fails until
// it is explained, and so does a listed pair that no longer disagrees, so that the list stays the
// set of known disagreements.
struct RayTally
{
    int cast = 0;
    int endAgree = 0;
    int bothHit = 0;
    int hitClose = 0;
    int disagree = 0;
    int banded = 0;
    int grazed = 0;
    int listed = 0;
    int stale = 0;
    int stops = 0;
    int crossed = 0;
};

constexpr double kRayClose = 0.25;
constexpr double kWallBand = 0.6;

// The pairs that may disagree, each explained in the pull request that
// listed it: by scene, the pair's index and whether it is grazed rather
// than banded. A scene not listed allows none.
struct RayAllowed
{
    const char* scene;
    int pair;
    bool grazed;
};
constexpr RayAllowed kRayAllowed[] = {
    {"world", 8, true},    {"world", 41, false},  {"world", 61, false},  {"world", 64, false},
    {"world", 83, false},  {"world", 100, false}, {"world", 132, false}, {"world", 155, false},
    {"world", 181, false}, {"world", 191, false}, {"world", 198, false},
};
constexpr int kRayAllowedCount = static_cast<int>(sizeof(kRayAllowed) / sizeof(kRayAllowed[0]));

// The index in kRayAllowed of a scene's pair, or -1.
int AllowedOf(const char* scene, int pair)
{
    for (int k = 0; k < kRayAllowedCount; ++k)
    {
        if (kRayAllowed[k].pair == pair && std::strcmp(kRayAllowed[k].scene, scene) == 0)
        {
            return k;
        }
    }
    return -1;
}

// Whether one library has a wall within kWallBand of the point on the
// ground the other's ray from start toward b stopped at, t of the way,
// against a wall of normal n: its ray from kWallBand out of that point
// along the normal to kWallBand in stops within kWallBand of it.
bool WallNear(DiffMaul* maul, const Detour& d, bool onMaul, const float start[3], const float b[3],
              double t, const float n[3])
{
    double p[2];
    Along(start, b, t, p);
    double y = static_cast<double>(start[1]) +
               t * (static_cast<double>(b[1]) - static_cast<double>(start[1]));
    double nx = static_cast<double>(n[0]);
    double nz = static_cast<double>(n[2]);
    double length = std::hypot(nx, nz);
    if (length == 0.0)
    {
        return false;
    }
    // Face the normal back to the ray's start, whichever way each library
    // turns it.
    double back =
        (static_cast<double>(start[0]) - p[0]) * nx + (static_cast<double>(start[2]) - p[1]) * nz;
    double sign = back < 0.0 ? -1.0 : 1.0;
    nx = sign * nx / length;
    nz = sign * nz / length;
    auto F = [](double v) { return static_cast<float>(v); };
    const float from[3] = {F(p[0] + kWallBand * nx), F(y), F(p[1] + kWallBand * nz)};
    const float to[3] = {F(p[0] - kWallBand * nx), F(y), F(p[1] - kWallBand * nz)};
    float probe[3];
    float normal[3];
    double at = 0.0;
    int end = onMaul ? DiffMaulRaycast(maul, from, to, probe, &at, normal)
                     : DetourRaycast(d, from, to, probe, &at, normal);
    if (end != 1)
    {
        return false;
    }
    double h[2];
    Along(probe, to, at, h);
    return std::hypot(h[0] - p[0], h[1] - p[1]) <= kWallBand;
}

// Whether a library's ray from a toward b, which went past the point s
// on the ground the other's stopped at, heeded the wall there: its ray
// from a toward kWallBand past s stops at a wall within kWallBand of s. A
// ray that went through a wall both navmeshes have goes on and fails.
bool StopsNear(DiffMaul* maul, const Detour& d, bool onMaul, const float a[3], const float b[3],
               const double s[2])
{
    double ux = static_cast<double>(b[0]) - static_cast<double>(a[0]);
    double uz = static_cast<double>(b[2]) - static_cast<double>(a[2]);
    double length = std::hypot(ux, uz);
    if (length == 0.0)
    {
        return false;
    }
    auto F = [](double v) { return static_cast<float>(v); };
    const float to[3] = {F(s[0] + kWallBand * ux / length), b[1],
                         F(s[1] + kWallBand * uz / length)};
    float start[3];
    float normal[3];
    double at = 0.0;
    int end = onMaul ? DiffMaulRaycast(maul, a, to, start, &at, normal)
                     : DetourRaycast(d, a, to, start, &at, normal);
    if (end != 1)
    {
        return false;
    }
    double h[2];
    Along(start, to, at, h);
    return std::hypot(h[0] - s[0], h[1] - s[1]) <= kWallBand;
}

// Which side of the line on the ground from p through q the point r lies
// on: 1 left, -1 right, 0 on it.
int Side(const double p[2], const double q[2], const double r[2])
{
    double c = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    return c > 0.0 ? 1 : (c < 0.0 ? -1 : 0);
}

// The distance on the ground from s to the segment from p to q.
double SegmentDistance(const double s[2], const double p[2], const double q[2])
{
    double ux = q[0] - p[0];
    double uz = q[1] - p[1];
    double length2 = ux * ux + uz * uz;
    double t = length2 > 0.0 ? ((s[0] - p[0]) * ux + (s[1] - p[1]) * uz) / length2 : 0.0;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    return std::hypot(p[0] + t * ux - s[0], p[1] + t * uz - s[1]);
}

// What the way on the ground from a library's ray start to b meets
// near the point s on it.
enum class Crossing
{
    // None of its own walls within kWallBand of s lies across it.
    none,
    // One does.
    wall,
    // Its walls near s could not be read: no polygon of the ray under s
    // or just behind it, the node limit, or more walls than the room.
    unread,
};

// Whether the way on the ground from a library's ray start, cast from a,
// to b crosses one of its own walls within kWallBand of the point s on
// it: Maul Nav's walls mnavQuery_FindWalls lists around s from the
// polygon its ray crossed there, and Detour's of the polygons its ray went
// through. A wall the way only touches does not count. A ray that reached
// b through a wall of its own navmesh near the other's stop fails, though
// the other's probe finds that wall near.
Crossing Cross(DiffMaul* maul, const Detour& d, bool onMaul, const float a[3], const float start[3],
               const float b[3], const double s[2])
{
    constexpr int kRoom = 1024;
    static float walls[kRoom * 6];
    int count = onMaul ? DiffMaulRayWalls(maul, a, b, s, kWallBand, walls, kRoom)
                       : DetourRayWalls(d, a, b, walls, kRoom);
    if (count < 0)
    {
        return Crossing::unread;
    }
    auto D = [](float v) { return static_cast<double>(v); };
    const double from[2] = {D(start[0]), D(start[2])};
    const double to[2] = {D(b[0]), D(b[2])};
    for (int i = 0; i < count; ++i)
    {
        const float* w = &walls[i * 6];
        const double p[2] = {D(w[0]), D(w[2])};
        const double q[2] = {D(w[3]), D(w[5])};
        if (SegmentDistance(s, p, q) > kWallBand)
        {
            continue;
        }
        if (Side(from, to, p) * Side(from, to, q) < 0 && Side(p, q, from) * Side(p, q, to) < 0)
        {
            return Crossing::wall;
        }
    }
    return Crossing::none;
}

// How far along the pair's direction from a the point p on the ground lies.
double Ahead(const float a[3], const float b[3], const double p[2])
{
    double ux = static_cast<double>(b[0]) - static_cast<double>(a[0]);
    double uz = static_cast<double>(b[2]) - static_cast<double>(a[2]);
    return (p[0] - static_cast<double>(a[0])) * ux + (p[1] - static_cast<double>(a[2])) * uz;
}

void CompareRays(const char* scene, DiffMaul* maul, const Detour& d, RayTally& t)
{
    bool seen[kRayAllowedCount] = {};
    for (int i = 0; i < kPairs; ++i)
    {
        float a[3];
        float b[3];
        if (!DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 1u, a) ||
            !DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 2u, b))
        {
            continue;
        }
        float ms[3];
        float ds[3];
        float mn[3] = {0.0f, 0.0f, 0.0f};
        float dn[3] = {0.0f, 0.0f, 0.0f};
        double mt = 0.0;
        double dt = 0.0;
        int m = DiffMaulRaycast(maul, a, b, ms, &mt, mn);
        int r = DetourRaycast(d, a, b, ds, &dt, dn);
        if (m < 0 || r < 0)
        {
            continue;
        }
        t.cast += 1;
        double mp[2];
        double dp[2];
        Along(ms, b, m == 1 ? mt : 1.0, mp);
        Along(ds, b, r == 1 ? dt : 1.0, dp);
        double gap = std::hypot(mp[0] - dp[0], mp[1] - dp[1]);
        // A ray that stopped, gone on to the end, crosses a wall of its own
        // near its stop.
        for (int k = 0; k < 2; ++k)
        {
            bool onMaul = k == 0;
            if ((onMaul ? m : r) != 1)
            {
                continue;
            }
            const double* p = onMaul ? mp : dp;
            t.stops += 1;
            Crossing c = Cross(maul, d, onMaul, a, onMaul ? ms : ds, b, p);
            if (c == Crossing::wall)
            {
                t.crossed += 1;
            }
            else
            {
                Say("ray %s %d: %s's ray stopped at (%.4f %.4f) but %s\n", scene, i,
                    onMaul ? "maul" : "detour", p[0], p[1],
                    c == Crossing::none ? "crosses none of its walls near there"
                                        : "its walls near there could not be read");
            }
        }
        bool agree = m == r;
        t.endAgree += agree ? 1 : 0;
        if (m == 1 && r == 1)
        {
            t.bothHit += 1;
            t.hitClose += gap <= kRayClose ? 1 : 0;
        }
        if (!agree || (m == 1 && r == 1 && gap > kRayClose))
        {
            // Every point a ray stopped at has the other library's wall
            // near, and neither ended another way; when both stopped, the
            // one that went farther stops within the band past the other.
            bool near = m != 2 && r != 2 && (m != 1 || WallNear(maul, d, false, ms, b, mt, mn)) &&
                        (r != 1 || WallNear(maul, d, true, ds, b, dt, dn));
            bool both = m == 1 && r == 1;
            bool mauler = Ahead(a, b, mp) > Ahead(a, b, dp);
            bool banded =
                near && both &&
                (mauler ? StopsNear(maul, d, true, a, b, dp) : StopsNear(maul, d, false, a, b, mp));
            // When one stopped, the one that reached the end crossed none
            // of its own walls near the other's stop.
            Crossing passed = !near || both ? Crossing::none
                              : m == 0      ? Cross(maul, d, true, a, ms, b, dp)
                                            : Cross(maul, d, false, a, ds, b, mp);
            bool grazed = near && !both && passed == Crossing::none;
            int k = AllowedOf(scene, i);
            bool listed =
                k >= 0 && ((banded && !kRayAllowed[k].grazed) || (grazed && kRayAllowed[k].grazed));
            if (k >= 0)
            {
                seen[k] = true;
            }
            t.disagree += 1;
            t.banded += banded ? 1 : 0;
            t.grazed += grazed ? 1 : 0;
            t.listed += listed ? 1 : 0;
            const char* verdict = listed   ? (banded ? "banded, listed" : "grazed, listed")
                                  : banded ? "banded, not listed as banded"
                                  : grazed ? "grazed, not listed as grazed"
                                  : near && !both && passed == Crossing::unread
                                      ? "its walls near the other's stop could not be read"
                                  : near && !both ? "through its own wall near the other's stop"
                                  : near          ? "past the other's stop"
                                                  : "no wall within 0.6 m";
            auto D = [](float v) { return static_cast<double>(v); };
            Say("ray %s %d: (%.4f %.4f %.4f) to (%.4f %.4f %.4f): maul %d at (%.4f %.4f) "
                "t %.6f, detour %d at (%.4f %.4f) t %.6f, %.4f m apart, %s\n",
                scene, i, D(a[0]), D(a[1]), D(a[2]), D(b[0]), D(b[1]), D(b[2]), m, mp[0], mp[1],
                m == 1 ? mt : 1.0, r, dp[0], dp[1], r == 1 ? dt : 1.0, gap, verdict);
        }
    }
    for (int k = 0; k < kRayAllowedCount; ++k)
    {
        if (!seen[k] && std::strcmp(kRayAllowed[k].scene, scene) == 0)
        {
            Say("ray %s %d: the rays no longer disagree; remove it from kRayAllowed\n", scene,
                kRayAllowed[k].pair);
            t.stale += 1;
        }
    }
}

// Detour's nearest wall within radius, as DiffMaulWallDistance gives
// Maul Nav's.
int DetourWallDistance(const Detour& d, const float at[3], double radius, float center[3],
                       double* distance, float wall[3])
{
    dtQueryFilter filter;
    const float extents[3] = {0.5f, 2.0f, 0.5f};
    dtPolyRef ref = 0;
    d.query->findNearestPoly(at, extents, &filter, &ref, center);
    if (ref == 0)
    {
        return -1;
    }
    float hit = 0.0f;
    float normal[3];
    // Detour writes the wall's point only when it finds one.
    wall[0] = FLT_MAX;
    dtStatus status = d.query->findDistanceToWall(ref, center, static_cast<float>(radius), &filter,
                                                  &hit, wall, normal);
    if (dtStatusFailed(status) || (status & DT_OUT_OF_NODES) != 0)
    {
        return 2;
    }
    if (wall[0] == FLT_MAX)
    {
        return 0;
    }
    *distance = static_cast<double>(hit);
    return 1;
}

// The nearest wall within kWallRadius of each pair's two points, found by
// both libraries from the polygon nearest the point: whether both find
// one, and how far apart their distances are. They may differ by
// kWallBand plus how far apart the two snap the point: each library's
// walls lie within 0.3 m of the cells they follow, as the rays' band
// explains, so the distance from a point to the nearest of them moves by
// at most that much with each. A wall one finds and the other does not
// is within the band when the one found lies within kWallBand of the
// radius. Every point where they differ, by whether they find one or by
// more than 0.25 m, is printed with whether it lies within the band, and
// passes only within the band and as kWallAllowed lists it, with the
// wall Maul Nav finds there; a listed point that no longer differs
// fails, as with the rays.
struct WallTally
{
    int searched = 0;
    int foundAgree = 0;
    int bothFound = 0;
    int close = 0;
    int differ = 0;
    int listed = 0;
    int stale = 0;
};

constexpr double kWallRadius = 5.0;

// The points whose walls may differ, each explained in the pull request
// that listed it: by scene, the point's seed and the wall Maul Nav finds
// there, its distance and z within kWallMatch, so that a change of Maul
// Nav's wall at a listed point fails until it is explained. A scene not
// listed allows none.
struct WallAllowed
{
    const char* scene;
    int seed;
    double distance;
    double z;
};
constexpr WallAllowed kWallAllowed[] = {{"world", 12, 4.9209, 30.5}, {"world", 156, 4.8772, 30.5}};
constexpr int kWallAllowedCount = static_cast<int>(sizeof(kWallAllowed) / sizeof(kWallAllowed[0]));
constexpr double kWallMatch = 0.001;

void CompareWalls(const char* scene, DiffMaul* maul, const Detour& d, WallTally& t)
{
    bool seen[kWallAllowedCount] = {};
    for (int seed = 1; seed <= 2 * kPairs; ++seed)
    {
        float at[3];
        if (!DiffMaulPoint(maul, static_cast<uint64_t>(seed), at))
        {
            continue;
        }
        float mc[3];
        float dc[3];
        float mw[3] = {0.0f, 0.0f, 0.0f};
        float dw[3] = {0.0f, 0.0f, 0.0f};
        double md = 0.0;
        double dd = 0.0;
        int m = DiffMaulWallDistance(maul, at, kWallRadius, mc, &md, mw);
        int r = DetourWallDistance(d, at, kWallRadius, dc, &dd, dw);
        if (m < 0 || r < 0)
        {
            continue;
        }
        t.searched += 1;
        t.foundAgree += m == r ? 1 : 0;
        double snap = std::hypot(static_cast<double>(mc[0]) - static_cast<double>(dc[0]),
                                 static_cast<double>(mc[2]) - static_cast<double>(dc[2]));
        double band = kWallBand + snap;
        double gap = m == 1 && r == 1 ? std::fabs(md - dd) : 0.0;
        bool within = false;
        if (m == 1 && r == 1)
        {
            t.bothFound += 1;
            t.close += gap <= kRayClose ? 1 : 0;
            within = gap <= band;
        }
        else if (m == 0 && r == 0)
        {
            within = true;
        }
        else if (m != 2 && r != 2)
        {
            within = (m == 1 ? md : dd) >= kWallRadius - band;
        }
        if ((m == 0 && r == 0) || (m == 1 && r == 1 && gap <= kRayClose))
        {
            continue;
        }
        int k = -1;
        for (int j = 0; j < kWallAllowedCount; ++j)
        {
            if (kWallAllowed[j].seed == seed && std::strcmp(kWallAllowed[j].scene, scene) == 0)
            {
                k = j;
            }
        }
        if (k >= 0)
        {
            seen[k] = true;
        }
        auto D = [](float v) { return static_cast<double>(v); };
        bool matches = k >= 0 && m == 1 && std::fabs(md - kWallAllowed[k].distance) <= kWallMatch &&
                       std::fabs(D(mw[2]) - kWallAllowed[k].z) <= kWallMatch;
        bool listed = within && matches;
        t.differ += 1;
        t.listed += listed ? 1 : 0;
        // A library's wall, or that it found none within the radius.
        auto Found = [&](char* out, int end, double distance, const float wall[3])
        {
            if (end == 1)
            {
                std::snprintf(out, 64, "at %.4f m (%.4f %.4f)", distance, D(wall[0]), D(wall[2]));
            }
            else
            {
                std::snprintf(out, 64, "none within %.1f m", kWallRadius);
            }
        };
        char mf[64];
        char df[64];
        Found(mf, m, md, mw);
        Found(df, r, dd, dw);
        Say("wall %s %d: (%.4f %.4f %.4f): maul %d %s, detour %d %s, %.4f m apart, snapped "
            "%.4f m apart, %s\n",
            scene, seed, D(at[0]), D(at[1]), D(at[2]), m, mf, r, df, gap, snap,
            within ? (listed   ? "within the band, listed"
                      : k >= 0 ? "within the band, listed with another Maul Nav wall"
                               : "within the band, not listed")
                   : (k >= 0 ? "past the band, though listed" : "past the band, not listed"));
    }
    for (int k = 0; k < kWallAllowedCount; ++k)
    {
        if (!seen[k] && std::strcmp(kWallAllowed[k].scene, scene) == 0)
        {
            Say("wall %s %d: the walls no longer differ; remove it from kWallAllowed\n", scene,
                kWallAllowed[k].seed);
            t.stale += 1;
        }
    }
}

// Detour's nearest point, as DiffMaulNearest gives Maul Nav's.
int DetourNearest(const Detour& d, const float at[3], const float half[3], float out[3], bool* over)
{
    dtQueryFilter filter;
    dtPolyRef ref = 0;
    d.query->findNearestPoly(at, half, &filter, &ref, out, over);
    return ref != 0 ? 1 : 0;
}

// The nearest point to each of 2 * kPairs query points, each a point of
// Maul Nav's navmesh moved by up to 1.5 m across and from 0.5 m down to
// 1.5 m up, found by both libraries within kNearHalf round it. Over a
// polygon in both, the two points stand straight under the query point.
// Each library's detail surface lies within 0.125 m of the heights it
// samples (Recast's detailSampleMaxError, Maul Nav's detailMaxError), and
// those are cell tops: the highest the geometry reaches within a cell's
// column, rounded up to a cell height, 0.125 m, so a top stands above the
// geometry under a point by that and by as much as the ground rises
// across the cell, more on a slope or a bump. So the two surfaces may
// stand kNearBand apart: on the bowl, whose curve and 0.08 m bumps lie
// between samples, Detour's surface stands 0.18 m above
// the triangles on average and up to 0.32 m, Maul Nav's 0.07 m and up to
// 0.19 m. Off every polygon, each is the nearest point of a wall, so they
// may stand kWallBand apart, as the walls do. The two also read the box
// differently: Maul Nav takes only a polygon whose nearest point lies in
// it, Detour any whose bounds, quantized outward, touch it, so Detour may
// give a point outside the box where Maul Nav gives a farther one inside.
// A point the two place more than kRayClose apart across, or kNearHeight
// apart over polygons, or that one finds and the other does not, is
// printed with whether it lies within the band, or is Detour's outside
// the box, and passes only so and as kNearAllowed lists it, by scene,
// seed, kind and the point Maul Nav finds, so that a change of that point
// fails until it is explained; a listed point that no longer differs
// fails, as with the rays.
struct NearTally
{
    int queried = 0;
    int foundAgree = 0;
    int bothFound = 0;
    int bothOver = 0;
    int close = 0;
    int differ = 0;
    int listed = 0;
    int stale = 0;
};

constexpr float kNearHalf[3] = {2.0f, 2.0f, 2.0f};
constexpr double kNearHeight = 0.25;
constexpr double kNearBand = 0.5;

// The points whose nearest points may differ, each explained in the pull
// request that listed it: by scene, the point's seed, whether Detour's
// lies outside the box, and the point Maul Nav finds, its x and z within
// kWallMatch. A scene not listed allows none.
struct NearAllowed
{
    const char* scene;
    int seed;
    bool boxed;
    double x;
    double z;
};
// Building 115 lies 2.33 m over the ground beside the ramp, past the
// box's 2 m: Detour gives the ground below, Maul Nav the ramp's side, 1.7
// m away within the box. Bowl 218: Detour's surface stands 0.28 m above
// the triangles there, Maul Nav's 0.01 m.
constexpr NearAllowed kNearAllowed[] = {{"building", 115, true, 17.4569, 4.6642},
                                        {"bowl", 218, false, 31.3307, 100.6374}};
constexpr int kNearAllowedCount = static_cast<int>(sizeof(kNearAllowed) / sizeof(kNearAllowed[0]));

// A query point from a navmesh point and its seed.
void Moved(int seed, const float base[3], float out[3])
{
    uint32_t state = static_cast<uint32_t>(seed) * 2654435761u + 12345u;
    float v[3];
    for (float& c : v)
    {
        state = state * 1664525u + 1013904223u;
        c = static_cast<float>(state >> 8 & 0xFFFFu) / 65536.0f;
    }
    out[0] = base[0] + (v[0] * 3.0f - 1.5f);
    out[1] = base[1] + (v[1] * 2.0f - 0.5f);
    out[2] = base[2] + (v[2] * 3.0f - 1.5f);
}

void CompareNearest(const char* scene, DiffMaul* maul, const Detour& d, NearTally& t)
{
    bool seen[kNearAllowedCount] = {};
    auto D = [](float v) { return static_cast<double>(v); };
    for (int seed = 1; seed <= 2 * kPairs; ++seed)
    {
        float base[3];
        if (!DiffMaulPoint(maul, static_cast<uint64_t>(seed), base))
        {
            continue;
        }
        float at[3];
        Moved(seed, base, at);
        float mp[3] = {0.0f, 0.0f, 0.0f};
        float dp[3] = {0.0f, 0.0f, 0.0f};
        bool mo = false;
        bool dov = false;
        int m = DiffMaulNearest(maul, at, kNearHalf, mp, &mo);
        int r = DetourNearest(d, at, kNearHalf, dp, &dov);
        t.queried += 1;
        t.foundAgree += m == r ? 1 : 0;
        if (m == 0 && r == 0)
        {
            continue;
        }
        double across = std::hypot(D(mp[0]) - D(dp[0]), D(mp[2]) - D(dp[2]));
        double up = std::fabs(D(mp[1]) - D(dp[1]));
        bool within = false;
        bool agree = false;
        if (m == 1 && r == 1)
        {
            t.bothFound += 1;
            bool over = mo && dov;
            t.bothOver += over ? 1 : 0;
            agree = across <= kRayClose && (!over || up <= kNearHeight);
            t.close += agree ? 1 : 0;
            within =
                over ? across <= kRayClose && up <= kNearBand : std::hypot(across, up) <= kWallBand;
        }
        bool boxed = r == 1 && (std::fabs(D(dp[0]) - D(at[0])) > D(kNearHalf[0]) ||
                                std::fabs(D(dp[1]) - D(at[1])) > D(kNearHalf[1]) ||
                                std::fabs(D(dp[2]) - D(at[2])) > D(kNearHalf[2]));
        if (agree)
        {
            continue;
        }
        int k = -1;
        for (int j = 0; j < kNearAllowedCount; ++j)
        {
            if (kNearAllowed[j].seed == seed && std::strcmp(kNearAllowed[j].scene, scene) == 0)
            {
                k = j;
            }
        }
        if (k >= 0)
        {
            seen[k] = true;
        }
        bool matches = k >= 0 && m == 1 && std::fabs(D(mp[0]) - kNearAllowed[k].x) <= kWallMatch &&
                       std::fabs(D(mp[2]) - kNearAllowed[k].z) <= kWallMatch;
        bool listed = matches && (kNearAllowed[k].boxed ? boxed && !within : within);
        t.differ += 1;
        t.listed += listed ? 1 : 0;
        Say("nearest %s %d: (%.4f %.4f %.4f): maul %d (%.4f %.4f %.4f)%s, detour %d (%.4f %.4f "
            "%.4f)%s, %.4f m apart across, %.4f up, %s\n",
            scene, seed, D(at[0]), D(at[1]), D(at[2]), m, D(mp[0]), D(mp[1]), D(mp[2]),
            mo ? " over" : "", r, D(dp[0]), D(dp[1]), D(dp[2]), dov ? " over" : "", across, up,
            listed   ? (boxed ? "Detour's outside the box, listed" : "within the band, listed")
            : within ? "within the band, not listed"
            : boxed  ? "Detour's outside the box, not listed"
            : k >= 0 ? "past the band, though listed"
                     : "past the band, not listed");
    }
    for (int k = 0; k < kNearAllowedCount; ++k)
    {
        if (!seen[k] && std::strcmp(kNearAllowed[k].scene, scene) == 0)
        {
            Say("nearest %s %d: the points no longer differ; remove it from kNearAllowed\n", scene,
                kNearAllowed[k].seed);
            t.stale += 1;
        }
    }
}

// Detour's move along the surface, as DiffMaulMove gives Maul Nav's.
// Detour copies the wanted point when it reaches it, and a wall point
// otherwise.
int DetourMove(const Detour& d, const float a[3], const float to[3], float start[3], float end[3])
{
    dtQueryFilter filter;
    const float extents[3] = {0.5f, 2.0f, 0.5f};
    dtPolyRef ref = 0;
    d.query->findNearestPoly(a, extents, &filter, &ref, start);
    if (ref == 0)
    {
        return -1;
    }
    static dtPolyRef visited[256];
    int count = 0;
    dtStatus status = d.query->moveAlongSurface(ref, start, to, &filter, end, visited, &count, 256);
    if (dtStatusFailed(status) || (status & DT_BUFFER_TOO_SMALL) != 0)
    {
        return 2;
    }
    return end[0] == to[0] && end[2] == to[2] ? 0 : 1;
}

// A move along the surface from each pair's first point toward its
// second, at most kMoveLength on the ground, by both libraries from the
// polygon nearest the first point: whether each reaches the wanted
// point, and how far apart they end. Detour's move keeps at most 48
// polygons to visit and 64 nodes, one for each neighbour of a polygon it
// visits, and passes over the rest without a status, so a move is kept
// short enough to stay within them: at 5 m, Maul Nav's walk visits at
// most 10 polygons of up to 6 edges on these scenes, and Detour's
// untiled navmesh splits none of its polygons at tile sides. Detour
// searches round half the move's length in three dimensions, so the
// wanted point is at the first point's height. Each move ends at the
// wanted point or at the point nearest it on the walls met, so how far
// each ends from the wanted point moves by at most kWallBand plus how
// far apart the two snap the start, as for the walls: the pair is
// banded. Maul Nav's move searches a circle widened by a cell, where
// Detour's is widened by 1 mm, so it may meet walls Detour's does not and
// end nearer the wanted point by more than that: the pair is wider. A
// move that ends farther than Detour's past the band missed a wall
// Detour met, and fails. Every pair whose ends lie more than 0.25 m
// apart is printed with its kind, and passes only as kMoveAllowed lists
// it, with its kind and the point Maul Nav's move ends at; a listed pair
// that no longer differs fails, as with the rays.
struct MoveTally
{
    int moved = 0;
    int endAgree = 0;
    int bothStopped = 0;
    int close = 0;
    int differ = 0;
    int banded = 0;
    int wider = 0;
    int listed = 0;
    int stale = 0;
};

constexpr double kMoveLength = 5.0;

// The pairs whose moves may end apart, each explained in the pull
// request that listed it: by scene, the pair's index, whether it is
// wider rather than banded, and the point Maul Nav's move ends at, its x
// and z within kWallMatch, so that a change of Maul Nav's end fails until
// it is explained. A scene not listed allows none.
struct MoveAllowed
{
    const char* scene;
    int pair;
    bool wider;
    double x;
    double z;
};
constexpr MoveAllowed kMoveAllowed[] = {{"world", 63, false, 33.75, 32.8863},
                                        {"world", 66, true, 22.8721, 24.75},
                                        {"building", 48, true, 12.827, 10.75},
                                        {"plateaus", 134, false, 13.737, 27.25}};
constexpr int kMoveAllowedCount = static_cast<int>(sizeof(kMoveAllowed) / sizeof(kMoveAllowed[0]));

void CompareMoves(const char* scene, DiffMaul* maul, const Detour& d, MoveTally& t)
{
    bool seen[kMoveAllowedCount] = {};
    auto D = [](float v) { return static_cast<double>(v); };
    auto Apart = [&](const float p[3], const float q[3])
    { return std::hypot(D(p[0]) - D(q[0]), D(p[2]) - D(q[2])); };
    for (int i = 0; i < kPairs; ++i)
    {
        float a[3];
        float b[3];
        if (!DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 1u, a) ||
            !DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 2u, b))
        {
            continue;
        }
        double length = Apart(a, b);
        double scale = length > kMoveLength ? kMoveLength / length : 1.0;
        float to[3] = {static_cast<float>(D(a[0]) + (D(b[0]) - D(a[0])) * scale), a[1],
                       static_cast<float>(D(a[2]) + (D(b[2]) - D(a[2])) * scale)};
        float ms[3];
        float ds[3];
        float me[3];
        float de[3];
        int m = DiffMaulMove(maul, a, to, ms, me);
        int r = DetourMove(d, a, to, ds, de);
        if (m < 0 || r < 0)
        {
            continue;
        }
        t.moved += 1;
        t.endAgree += m == r ? 1 : 0;
        double apart = m == 2 || r == 2 ? 0.0 : Apart(me, de);
        if (m == 1 && r == 1)
        {
            t.bothStopped += 1;
            t.close += apart <= kRayClose ? 1 : 0;
        }
        if (m != 2 && r != 2 && apart <= kRayClose)
        {
            continue;
        }
        double snap = Apart(ms, ds);
        double band = kWallBand + snap;
        double maulShort = Apart(me, to);
        double detourShort = Apart(de, to);
        bool ended = m != 2 && r != 2;
        bool banded = ended && std::fabs(maulShort - detourShort) <= band;
        bool wider = ended && maulShort < detourShort - band;
        int k = -1;
        for (int j = 0; j < kMoveAllowedCount; ++j)
        {
            if (kMoveAllowed[j].pair == i && std::strcmp(kMoveAllowed[j].scene, scene) == 0)
            {
                k = j;
            }
        }
        if (k >= 0)
        {
            seen[k] = true;
        }
        bool matches = k >= 0 && std::fabs(D(me[0]) - kMoveAllowed[k].x) <= kWallMatch &&
                       std::fabs(D(me[2]) - kMoveAllowed[k].z) <= kWallMatch;
        bool listed =
            matches && ((banded && !kMoveAllowed[k].wider) || (wider && kMoveAllowed[k].wider));
        t.differ += 1;
        t.banded += banded ? 1 : 0;
        t.wider += wider ? 1 : 0;
        t.listed += listed ? 1 : 0;
        const char* verdict =
            listed   ? (banded ? "banded, listed" : "wider, listed")
            : banded ? (k >= 0 ? "banded, not listed as banded with this Maul Nav end"
                               : "banded, not listed")
            : wider  ? (k >= 0 ? "wider, not listed as wider with this Maul Nav end"
                               : "wider, not listed")
            : ended  ? "Detour's move ends nearer past the band"
                     : "ended another way";
        Say("move %s %d: (%.4f %.4f) toward (%.4f %.4f): maul %d at (%.4f %.4f), detour %d at "
            "(%.4f %.4f), %.4f m apart, %.4f and %.4f m short, snapped %.4f m apart, %s\n",
            scene, i, D(a[0]), D(a[2]), D(to[0]), D(to[2]), m, D(me[0]), D(me[2]), r, D(de[0]),
            D(de[2]), apart, maulShort, detourShort, snap, verdict);
    }
    for (int k = 0; k < kMoveAllowedCount; ++k)
    {
        if (!seen[k] && std::strcmp(kMoveAllowed[k].scene, scene) == 0)
        {
            Say("move %s %d: the moves no longer differ; remove it from kMoveAllowed\n", scene,
                kMoveAllowed[k].pair);
            t.stale += 1;
        }
    }
}

// The pairs both reach whose lengths may lie apart, each explained in the
// pull request that listed it: by scene, the pair's index, whether Maul
// Nav's path is the longer, and both lengths within kWallMatch, so that a
// change of either path fails until it is explained. A scene not listed
// allows none.
struct PathAllowed
{
    const char* scene;
    int pair;
    bool longer;
    double maul;
    double detour;
};
constexpr PathAllowed kPathAllowed[] = {
    // Maul Nav's path is the shortest the navmesh holds:
    // mnavQuery_FindShortestPath gives the same length. Detour's search
    // stands its nodes at portal midpoints, so its corridor is not always
    // the one the shortest way crosses.
    {"world", 22, false, 28.5867, 30.664},
    {"world", 30, false, 61.1735, 66.2816},
    {"world", 88, false, 39.2283, 41.9297},
    {"world", 110, false, 51.2881, 54.9029},
    {"world", 144, false, 37.9018, 41.0339},
    {"world", 159, false, 25.0595, 26.7795},
    {"building", 16, false, 19.7564, 20.8475},
    {"building", 47, false, 29.5382, 33.3984},
    {"building", 51, false, 14.2831, 15.3751},
    {"building", 56, false, 27.2584, 32.8044},
    // With area 2 left out, the same as above: Maul Nav's path is the
    // shortest the navmesh holds, as mnavQuery_FindShortestPath gives it.
    {"world+without", 30, false, 30.8228, 32.6879},
    {"world+without", 64, false, 64.9158, 70.8311},
    {"world+without", 83, false, 71.0645, 76.3748},
    {"world+without", 142, false, 25.2546, 28.2574},
    {"world+without", 183, false, 63.4587, 71.5868},
    {"world+without", 192, false, 58.0063, 64.8751},
    {"building+without", 48, false, 39.3062, 42.5333},
    {"building+without", 125, false, 33.6601, 37.2887},
    {"building+without", 137, false, 34.8682, 42.211},
    {"building+without", 144, false, 34.0416, 38.4548},
    {"building+without", 191, false, 14.2402, 16.7101},
    {"bowl+without", 154, false, 146.5795, 162.3052},
    {"bowl+without", 163, false, 96.4388, 129.1498},
    {"bowl+without", 183, false, 137.8386, 159.0033},
    {"bowl+without", 191, false, 97.6362, 122.3773},
    // Maul Nav's path is longer than the shortest, 61.3062 m against
    // 58.6506 m, as a search that prices a way through points chosen
    // toward the end may be, and shorter than Detour's.
    {"world+without", 4, false, 61.3062, 69.0138},
    // With area 2 at 4 per meter, the lengths are what the paths cost.
    // Maul Nav's path costs less: Detour prices a way through portal
    // midpoints, and in the strip each meter it misjudges costs four. Maul
    // Nav's straight path weighs the costs as well, where Detour's pulls
    // its corridor by length and may cut across a dear polygon.
    {"world+costs", 2, false, 74.6239, 91.0277},
    {"world+costs", 4, false, 61.3062, 69.0138},
    {"world+costs", 9, false, 52.0473, 119.7944},
    {"world+costs", 14, false, 27.1217, 47.1202},
    {"world+costs", 19, false, 63.5245, 129.1839},
    {"world+costs", 23, false, 48.1136, 80.0463},
    {"world+costs", 28, false, 33.2665, 60.0193},
    {"world+costs", 30, false, 30.8228, 32.6879},
    {"world+costs", 32, false, 22.1734, 57.6612},
    {"world+costs", 43, false, 37.6067, 70.7329},
    {"world+costs", 52, false, 39.7411, 53.7046},
    {"world+costs", 64, false, 64.9158, 70.8311},
    {"world+costs", 72, false, 46.9458, 90.9543},
    {"world+costs", 73, false, 38.2206, 44.3929},
    {"world+costs", 81, false, 11.0262, 52.1762},
    {"world+costs", 83, false, 71.0645, 76.3748},
    {"world+costs", 87, false, 45.5328, 101.9849},
    {"world+costs", 91, false, 19.6379, 28.171},
    {"world+costs", 106, false, 33.3508, 150.6848},
    {"world+costs", 108, false, 65.3083, 157.501},
    {"world+costs", 121, false, 64.8714, 86.7122},
    {"world+costs", 133, false, 31.9499, 59.8144},
    {"world+costs", 141, false, 79.8067, 147.0619},
    {"world+costs", 142, false, 25.2546, 28.2574},
    {"world+costs", 146, false, 60.4872, 176.4523},
    {"world+costs", 151, false, 52.6337, 117.9208},
    {"world+costs", 152, false, 21.1386, 35.3616},
    {"world+costs", 162, false, 64.7713, 79.0799},
    {"world+costs", 165, false, 56.8936, 98.4885},
    {"world+costs", 174, false, 42.1475, 48.7432},
    {"world+costs", 176, false, 43.6606, 65.0913},
    {"world+costs", 178, false, 35.0407, 59.2195},
    {"world+costs", 180, false, 28.0074, 35.9746},
    {"world+costs", 181, false, 42.6368, 73.752},
    {"world+costs", 183, false, 63.4587, 71.5868},
    {"world+costs", 186, false, 12.9995, 25.2768},
    {"world+costs", 192, false, 58.0063, 64.8751},
    {"world+costs", 199, false, 10.5914, 12.4899},
    {"building+costs", 2, false, 23.6011, 28.9157},
    {"building+costs", 6, false, 36.3754, 40.5402},
    {"building+costs", 7, false, 34.3192, 37.2635},
    {"building+costs", 8, false, 22.8282, 34.8423},
    {"building+costs", 15, false, 31.0588, 34.2336},
    {"building+costs", 16, false, 22.6467, 25.2146},
    {"building+costs", 28, false, 19.5828, 29.477},
    {"building+costs", 42, false, 33.2971, 36.1016},
    {"building+costs", 48, false, 39.3062, 42.5333},
    {"building+costs", 68, false, 16.4107, 19.6966},
    {"building+costs", 71, false, 25.8051, 28.0334},
    {"building+costs", 76, false, 34.409, 36.2273},
    {"building+costs", 78, false, 18.4998, 22.7146},
    {"building+costs", 87, false, 23.0012, 31.1319},
    {"building+costs", 88, false, 9.1423, 10.244},
    {"building+costs", 102, false, 28.2048, 42.609},
    {"building+costs", 104, false, 21.0388, 33.1265},
    {"building+costs", 113, false, 22.9497, 26.7572},
    {"building+costs", 115, false, 11.7127, 16.8224},
    {"building+costs", 120, false, 32.4773, 41.9353},
    {"building+costs", 123, false, 15.3974, 16.2311},
    {"building+costs", 125, false, 33.7039, 37.289},
    {"building+costs", 133, false, 23.0902, 26.1746},
    {"building+costs", 134, false, 11.808, 29.809},
    {"building+costs", 135, false, 34.4761, 51.959},
    {"building+costs", 139, false, 34.718, 37.8112},
    {"building+costs", 143, false, 15.111, 34.0469},
    {"building+costs", 144, false, 34.0416, 38.4548},
    {"building+costs", 153, false, 19.1996, 24.1577},
    {"building+costs", 162, false, 15.7511, 19.0384},
    {"building+costs", 163, false, 30.5372, 36.7378},
    {"building+costs", 164, false, 6.0299, 6.8425},
    {"building+costs", 165, false, 28.2538, 32.3404},
    {"building+costs", 172, false, 26.3367, 47.3965},
    {"building+costs", 174, false, 24.8939, 51.9751},
    {"building+costs", 178, false, 33.4802, 56.5844},
    {"building+costs", 185, false, 16.4517, 17.8931},
    {"building+costs", 191, false, 14.2402, 16.7101},
    {"bowl+costs", 3, false, 92.8701, 145.0741},
    {"bowl+costs", 4, false, 128.5933, 165.0721},
    {"bowl+costs", 5, false, 96.7909, 102.0403},
    {"bowl+costs", 6, false, 116.8377, 126.0487},
    {"bowl+costs", 7, false, 74.6138, 88.0933},
    {"bowl+costs", 12, false, 81.6756, 86.395},
    {"bowl+costs", 16, false, 118.4628, 140.0463},
    {"bowl+costs", 17, false, 114.4, 149.645},
    {"bowl+costs", 25, false, 107.7408, 122.7451},
    {"bowl+costs", 27, false, 86.8382, 124.3214},
    {"bowl+costs", 33, false, 149.1066, 186.8926},
    {"bowl+costs", 40, false, 96.6908, 127.9913},
    {"bowl+costs", 42, false, 127.9802, 135.0434},
    {"bowl+costs", 50, false, 150.7012, 180.4475},
    {"bowl+costs", 54, false, 72.8809, 172.449},
    {"bowl+costs", 56, false, 76.538, 93.4819},
    {"bowl+costs", 58, false, 120.8017, 291.3326},
    {"bowl+costs", 67, false, 120.1475, 186.296},
    {"bowl+costs", 71, false, 73.1521, 109.0506},
    {"bowl+costs", 72, false, 109.8654, 131.8191},
    {"bowl+costs", 79, false, 82.517, 98.761},
    {"bowl+costs", 80, false, 127.4066, 136.939},
    {"bowl+costs", 83, false, 102.7719, 119.2997},
    {"bowl+costs", 84, false, 111.2828, 185.1871},
    {"bowl+costs", 97, false, 113.74, 121.5743},
    {"bowl+costs", 102, false, 51.0049, 56.293},
    {"bowl+costs", 103, false, 35.3223, 54.8428},
    {"bowl+costs", 105, false, 115.4423, 161.0055},
    {"bowl+costs", 109, false, 114.0474, 154.6133},
    {"bowl+costs", 110, false, 108.2214, 149.6699},
    {"bowl+costs", 112, false, 56.5398, 92.942},
    {"bowl+costs", 115, false, 61.1969, 79.8614},
    {"bowl+costs", 123, false, 37.2331, 40.3915},
    {"bowl+costs", 131, false, 63.7318, 106.8469},
    {"bowl+costs", 135, false, 46.4284, 49.0854},
    {"bowl+costs", 137, false, 93.6156, 98.7853},
    {"bowl+costs", 138, false, 104.0649, 152.0335},
    {"bowl+costs", 148, false, 96.8241, 114.6013},
    {"bowl+costs", 152, false, 162.3662, 185.353},
    {"bowl+costs", 154, false, 146.5795, 162.3052},
    {"bowl+costs", 157, false, 99.2729, 134.2209},
    {"bowl+costs", 159, false, 120.9195, 166.2626},
    {"bowl+costs", 162, false, 78.3991, 126.0252},
    {"bowl+costs", 163, false, 96.4388, 114.8359},
    {"bowl+costs", 164, false, 45.597, 58.9183},
    {"bowl+costs", 166, false, 113.3891, 141.8344},
    {"bowl+costs", 168, false, 59.8914, 96.0119},
    {"bowl+costs", 177, false, 65.3956, 70.2152},
    {"bowl+costs", 183, false, 137.8386, 168.7481},
    {"bowl+costs", 184, false, 115.9351, 154.6774},
    {"bowl+costs", 185, false, 110.7766, 208.9755},
    {"bowl+costs", 190, false, 93.8429, 115.537},
    {"bowl+costs", 191, false, 97.6362, 135.6939},
    {"bowl+costs", 193, false, 132.4292, 156.8637},
    {"bowl+costs", 195, false, 101.0258, 136.482},
    {"bowl+costs", 197, false, 69.0977, 78.5728},
};
constexpr int kPathAllowedCount = static_cast<int>(sizeof(kPathAllowed) / sizeof(kPathAllowed[0]));

struct Tally
{
    int snapped = 0;
    int unsnapped = 0;
    int reachAgree = 0;
    int bothReached = 0;
    int lengthAgree = 0;
    int notLonger = 0;
    int apart = 0;
    int listed = 0;
    int stale = 0;
    double maulSum = 0.0;
    double detourSum = 0.0;
};

// A path's corners, on a line of their own.
void SayCorners(const char* scene, int i, const char* who, const DiffRoute& route)
{
    Say("path %s %d %s:", scene, i, who);
    for (int k = 0; k < route.cornerCount && k < route.capacity; ++k)
    {
        const float* c = &route.corners[k * 3];
        Say(" (%.4f %.4f %.4f)", static_cast<double>(c[0]), static_cast<double>(c[1]),
            static_cast<double>(c[2]));
    }
    Say("%s\n", route.cornerCount > route.capacity ? " and more" : "");
}

// What a straight path costs when the ground within strip costs cost per
// meter and the rest 1: its corners' segments walked in steps of at most
// 0.05 m, each step at the cost of the place at its middle. The same
// measure for both libraries' paths, from the scene's own strip rather
// than either navmesh's areas. Both bakes mark the cells whose middles
// lie within the strip, so an area's edge lies up to half a cell inside
// it, and a path that runs along that edge, outside the area, runs
// within the strip: the strip is measured kStripInset smaller on each
// side. A path with more corners than the route keeps costs -1.
constexpr double kStripInset = 0.125 + 0.01;

double RouteCost(const DiffRoute& route, const DiffArea& strip, double cost)
{
    if (route.cornerCount > route.capacity)
    {
        return -1.0;
    }
    double sum = 0.0;
    for (int i = 0; i + 1 < route.cornerCount; ++i)
    {
        const float* p = &route.corners[i * 3];
        const float* q = &route.corners[(i + 1) * 3];
        double dx = static_cast<double>(q[0]) - p[0];
        double dy = static_cast<double>(q[1]) - p[1];
        double dz = static_cast<double>(q[2]) - p[2];
        double length = std::sqrt(dx * dx + dy * dy + dz * dz);
        int steps = static_cast<int>(std::ceil(length / 0.05));
        for (int k = 0; k < steps; ++k)
        {
            double f = (k + 0.5) / steps;
            double x = p[0] + f * dx;
            double z = p[2] + f * dz;
            bool in = x > strip.x0 + kStripInset && x < strip.x1 - kStripInset &&
                      z > strip.z0 + kStripInset && z < strip.z1 - kStripInset;
            sum += length / steps * (in ? cost : 1.0);
        }
    }
    return sum;
}

// Every pair both reach whose lengths lie apart is printed, with both
// paths' corners, as longer when Maul Nav's is the longer one and shorter
// otherwise, and passes only as kPathAllowed lists it; a listed pair whose
// lengths no longer lie apart fails, as with the rays. Given a strip, the
// paths are compared by what they cost instead.
void Compare(const char* scene, DiffMaul* maul, const Detour& d, Tally& t,
             const DiffArea* strip = nullptr, double cost = 1.0)
{
    bool seen[kPathAllowedCount] = {};
    for (int i = 0; i < kPairs; ++i)
    {
        float a[3];
        float b[3];
        if (!DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 1u, a) ||
            !DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 2u, b))
        {
            continue;
        }
        double ml = 0.0;
        double dl = 0.0;
        float mc[kCorners * 3];
        float dc[kCorners * 3];
        DiffRoute mr = {mc, kCorners, 0, 0};
        DiffRoute dr = {dc, kCorners, 0, 0};
        int m = DiffMaulPath(maul, a, b, &ml, nullptr, &mr);
        int r = DetourPath(d, a, b, &dl, nullptr, &dr);
        // Under a strip's cost, the paths are compared by what they cost.
        if (strip != nullptr && m == 1 && r == 1)
        {
            double mc2 = RouteCost(mr, *strip, cost);
            double dc2 = RouteCost(dr, *strip, cost);
            if (mc2 >= 0.0 && dc2 >= 0.0)
            {
                ml = mc2;
                dl = dc2;
            }
        }
        if (m < 0 || r < 0)
        {
            t.unsnapped += 1;
            continue;
        }
        t.snapped += 1;
        t.reachAgree += m == r ? 1 : 0;
        if (m == 1 && r == 1)
        {
            t.bothReached += 1;
            double gap = std::fabs(ml - dl);
            double bound = std::fmax(0.05 * std::fmax(ml, dl), 0.25);
            t.lengthAgree += gap <= bound ? 1 : 0;
            t.notLonger += ml - dl <= bound ? 1 : 0;
            if (gap > bound)
            {
                bool longer = ml - dl > bound;
                int k = -1;
                for (int j = 0; j < kPathAllowedCount; ++j)
                {
                    if (kPathAllowed[j].pair == i && std::strcmp(kPathAllowed[j].scene, scene) == 0)
                    {
                        k = j;
                        seen[j] = true;
                    }
                }
                bool listed = k >= 0 && kPathAllowed[k].longer == longer &&
                              std::fabs(ml - kPathAllowed[k].maul) <= kWallMatch &&
                              std::fabs(dl - kPathAllowed[k].detour) <= kWallMatch;
                t.apart += 1;
                t.listed += listed ? 1 : 0;
                const char* verdict = listed   ? (longer ? "longer, listed" : "shorter, listed")
                                      : k >= 0 ? "listed with other lengths or kind"
                                      : longer ? "longer, not listed"
                                               : "shorter, not listed";
                auto D = [](float v) { return static_cast<double>(v); };
                Say("path %s %d: (%.4f %.4f %.4f) to (%.4f %.4f %.4f): maul %.4f m, %d corners, "
                    "%d polygons, detour %.4f m, %d corners, %d polygons, ratio %.4f, %s\n",
                    scene, i, D(a[0]), D(a[1]), D(a[2]), D(b[0]), D(b[1]), D(b[2]), ml,
                    mr.cornerCount, mr.polygonCount, dl, dr.cornerCount, dr.polygonCount,
                    dl > 0.0 ? ml / dl : 0.0, verdict);
                SayCorners(scene, i, "maul", mr);
                SayCorners(scene, i, "detour", dr);
            }
            t.maulSum += ml;
            t.detourSum += dl;
        }
    }
    for (int k = 0; k < kPathAllowedCount; ++k)
    {
        if (!seen[k] && std::strcmp(kPathAllowed[k].scene, scene) == 0)
        {
            Say("path %s %d: the lengths no longer lie apart; remove it from kPathAllowed\n", scene,
                kPathAllowed[k].pair);
            t.stale += 1;
        }
    }
}

// User-space instructions retired by this thread, where perf_event_open
// allows; otherwise unavailable, and only time is measured.
class Counter
{
  public:
    Counter()
    {
#if defined(__linux__)
        perf_event_attr attr;
        std::memset(&attr, 0, sizeof(attr));
        attr.type = PERF_TYPE_HARDWARE;
        attr.size = sizeof(attr);
        attr.config = PERF_COUNT_HW_INSTRUCTIONS;
        attr.exclude_kernel = 1;
        attr.exclude_hv = 1;
        fd_ = static_cast<int>(syscall(SYS_perf_event_open, &attr, 0, -1, -1, 0));
#endif
    }
    ~Counter()
    {
#if defined(__linux__)
        if (fd_ >= 0)
        {
            close(fd_);
        }
#endif
    }
    Counter(const Counter&) = delete;
    Counter& operator=(const Counter&) = delete;
    bool available() const
    {
        return fd_ >= 0;
    }
    uint64_t read() const
    {
        uint64_t count = 0;
#if defined(__linux__)
        if (fd_ >= 0 && ::read(fd_, &count, sizeof(count)) != static_cast<ssize_t>(sizeof(count)))
        {
            count = 0;
        }
#endif
        return count;
    }

  private:
    int fd_ = -1;
};

// The best of five runs of a piece of work: instructions and seconds.
struct Cost
{
    double instructions = 0.0;
    double seconds = 0.0;
};

template <typename Work> Cost Measure(const Counter& counter, Work work)
{
    Cost best{1e300, 1e300};
    for (int run = 0; run < 5; ++run)
    {
        uint64_t before = counter.read();
        auto start = std::chrono::steady_clock::now();
        work();
        std::chrono::duration<double> spent = std::chrono::steady_clock::now() - start;
        double instructions = static_cast<double>(counter.read() - before);
        best.instructions = std::fmin(best.instructions, instructions);
        best.seconds = std::fmin(best.seconds, spent.count());
    }
    return best;
}

// The pairs both libraries snap, as Compare counts them: a pair either
// side finds no polygon near is left out, so that both sides search every
// pair measured.
std::vector<std::vector<float>> Pairs(DiffMaul* maul, const Detour& d)
{
    std::vector<std::vector<float>> pairs;
    for (int i = 0; i < kPairs; ++i)
    {
        std::vector<float> p(6);
        double length = 0.0;
        if (DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 1u, p.data()) &&
            DiffMaulPoint(maul, 2u * static_cast<uint64_t>(i) + 2u, p.data() + 3) &&
            DiffMaulPath(maul, p.data(), p.data() + 3, &length, nullptr, nullptr) >= 0 &&
            DetourPath(d, p.data(), p.data() + 3, &length, nullptr) >= 0)
        {
            pairs.push_back(p);
        }
    }
    return pairs;
}

void Row(const char* scene, const char* what, double maul, double detour, double scale,
         const char* unit)
{
    Say("%-10s %-12s %12.2f %12.2f %-6s %6.2f\n", scene, what, maul / scale, detour / scale, unit,
        detour > 0.0 ? maul / detour : 0.0);
}

// A pair made ready for Detour's stages, as DiffMaulPrepare makes it for
// Maul Nav's: both ends snapped, and the corridor between them.
struct DetourPair
{
    dtPolyRef start = 0;
    dtPolyRef end = 0;
    float from[3] = {};
    float to[3] = {};
    float target[3] = {};
    std::vector<dtPolyRef> corridor;
};

std::vector<DetourPair> DetourPrepare(const Detour& d, const std::vector<std::vector<float>>& pairs)
{
    const float extents[3] = {0.5f, 2.0f, 0.5f};
    std::vector<DetourPair> made;
    static dtPolyRef path[4096];
    for (const std::vector<float>& p : pairs)
    {
        DetourPair pair;
        d.query->findNearestPoly(p.data(), extents, &d.filter, &pair.start, pair.from);
        d.query->findNearestPoly(p.data() + 3, extents, &d.filter, &pair.end, pair.to);
        std::memcpy(pair.target, p.data() + 3, sizeof(pair.target));
        int count = 0;
        d.query->findPath(pair.start, pair.end, pair.from, pair.to, &d.filter, path, &count, 4096);
        pair.corridor.assign(path, path + count);
        made.push_back(pair);
    }
    return made;
}

// Detour's stages, each over every pair, as DiffMaulTimeNearest and the
// rest time Maul Nav's.
int DetourTimeNearest(const Detour& d, const std::vector<std::vector<float>>& pairs)
{
    const float extents[3] = {0.5f, 2.0f, 0.5f};
    int found = 0;
    for (const std::vector<float>& p : pairs)
    {
        for (int k = 0; k < 2; ++k)
        {
            dtPolyRef ref = 0;
            float point[3];
            d.query->findNearestPoly(p.data() + 3 * k, extents, &d.filter, &ref, point);
            found += ref != 0 ? 1 : 0;
        }
    }
    return found;
}

int DetourTimeSearch(const Detour& d, const std::vector<DetourPair>& pairs)
{
    static dtPolyRef path[4096];
    int found = 0;
    for (const DetourPair& pair : pairs)
    {
        int count = 0;
        d.query->findPath(pair.start, pair.end, pair.from, pair.to, &d.filter, path, &count, 4096);
        found += count > 0 && path[count - 1] == pair.end ? 1 : 0;
    }
    return found;
}

int DetourTimeStraight(const Detour& d, const std::vector<DetourPair>& pairs)
{
    static float points[256 * 3];
    int corners = 0;
    for (const DetourPair& pair : pairs)
    {
        int count = 0;
        d.query->findStraightPath(pair.from, pair.to, pair.corridor.data(),
                                  static_cast<int>(pair.corridor.size()), points, nullptr, nullptr,
                                  &count, 256);
        corners += count;
    }
    return corners;
}

int DetourTimeRaycast(const Detour& d, const std::vector<DetourPair>& pairs)
{
    static dtPolyRef path[4096];
    int walls = 0;
    for (const DetourPair& pair : pairs)
    {
        float hit = 0.0f;
        float normal[3];
        int count = 0;
        d.query->raycast(pair.start, pair.from, pair.target, &d.filter, &hit, normal, path, &count,
                         4096);
        walls += hit != FLT_MAX ? 1 : 0;
    }
    return walls;
}

// The pairs as one array of six floats each, as Maul Nav's side takes them.
std::vector<float> Flat(const std::vector<std::vector<float>>& pairs)
{
    std::vector<float> flat;
    for (const std::vector<float>& p : pairs)
    {
        flat.insert(flat.end(), p.begin(), p.end());
    }
    return flat;
}

// Measures one scene's costs on both sides, Detour's tiled as Maul Nav's,
// and prints them.
void Costs(const Counter& counter, const DiffScene& scene, DiffMaul* maul, const Detour& d,
           int64_t detourBytes)
{
    int64_t maulBytes = 0;
    Cost maulBake = Measure(counter, [&] { maulBytes = DiffMaulBake(&scene); });
    std::vector<TileAt> tiles = Tiles(scene);
    Cost detourBake = Measure(counter,
                              [&]
                              {
                                  for (const TileAt& tile : tiles)
                                  {
                                      unsigned char* data = nullptr;
                                      int size = 0;
                                      if (Bake(scene, &data, &size, nullptr, &tile))
                                      {
                                          dtFree(data);
                                      }
                                  }
                              });
    std::vector<std::vector<float>> pairs = Pairs(maul, d);
    double n = pairs.empty() ? 1.0 : static_cast<double>(pairs.size());
    double maulNodes = 0.0;
    double detourNodes = 0.0;
    for (const std::vector<float>& p : pairs)
    {
        double length = 0.0;
        int32_t mn = 0;
        int dn = 0;
        DiffMaulPath(maul, p.data(), p.data() + 3, &length, &mn, nullptr);
        DetourPath(d, p.data(), p.data() + 3, &length, &dn);
        maulNodes += mn;
        detourNodes += dn;
    }
    Cost maulPaths =
        Measure(counter,
                [&]
                {
                    double length = 0.0;
                    for (const std::vector<float>& p : pairs)
                    {
                        DiffMaulPath(maul, p.data(), p.data() + 3, &length, nullptr, nullptr);
                    }
                });
    Cost detourPaths = Measure(counter,
                               [&]
                               {
                                   double length = 0.0;
                                   for (const std::vector<float>& p : pairs)
                                   {
                                       DetourPath(d, p.data(), p.data() + 3, &length, nullptr);
                                   }
                               });
    std::vector<float> flat = Flat(pairs);
    int32_t count = static_cast<int32_t>(pairs.size());
    DiffMaulPairs* ready = DiffMaulPrepare(maul, flat.data(), count);
    std::vector<DetourPair> detourReady = DetourPrepare(d, pairs);
    // Each stage's count is summed, so that no work is dropped as unused.
    int64_t sink = 0;
    Cost maulNearest =
        Measure(counter, [&] { sink += DiffMaulTimeNearest(maul, flat.data(), count); });
    Cost detourNearest = Measure(counter, [&] { sink += DetourTimeNearest(d, pairs); });
    Cost maulSearch = Measure(counter, [&] { sink += DiffMaulTimeSearch(maul, ready); });
    Cost detourSearch = Measure(counter, [&] { sink += DetourTimeSearch(d, detourReady); });
    Cost maulStraight = Measure(counter, [&] { sink += DiffMaulTimeStraight(maul, ready); });
    Cost detourStraight = Measure(counter, [&] { sink += DetourTimeStraight(d, detourReady); });
    Cost maulRay = Measure(counter, [&] { sink += DiffMaulTimeRaycast(maul, ready); });
    Cost detourRay = Measure(counter, [&] { sink += DetourTimeRaycast(d, detourReady); });
    DiffMaulPairsDestroy(ready);
    double t = tiles.empty() ? 1.0 : static_cast<double>(tiles.size());
    auto Both = [&](const char* what, const Cost& m, const Cost& r, double per, double insScale,
                    const char* insUnit, double timeScale, const char* timeUnit)
    {
        if (counter.available())
        {
            Row(scene.name, what, m.instructions / per, r.instructions / per, insScale, insUnit);
        }
        Row(scene.name, what, m.seconds / per, r.seconds / per, timeScale, timeUnit);
    };
    Both("bake", maulBake, detourBake, 1.0, 1e6, "M ins", 1e-3, "ms");
    Both("tile", maulBake, detourBake, t, 1e6, "M ins", 1e-3, "ms");
    Both("path", maulPaths, detourPaths, n, 1e3, "k ins", 1e-6, "us");
    Both("nearest", maulNearest, detourNearest, n, 1e3, "k ins", 1e-6, "us");
    Both("search", maulSearch, detourSearch, n, 1e3, "k ins", 1e-6, "us");
    Both("straight", maulStraight, detourStraight, n, 1e3, "k ins", 1e-6, "us");
    Both("raycast", maulRay, detourRay, n, 1e3, "k ins", 1e-6, "us");
    Row(scene.name, "nodes", maulNodes / n, detourNodes / n, 1.0, "");
    Row(scene.name, "bytes", static_cast<double>(maulBytes), static_cast<double>(detourBytes), 1e3,
        "kB");
    if (ready == nullptr || sink < 0)
    {
        Say("%s: the stages could not be made ready\n", scene.name);
    }
}

// The machine's load over the last minute, where Linux reports it.
double Load()
{
    double load = -1.0;
#if defined(__linux__)
    if (std::FILE* f = std::fopen("/proc/loadavg", "r"))
    {
        if (std::fscanf(f, "%lf", &load) != 1)
        {
            load = -1.0;
        }
        std::fclose(f);
    }
#endif
    return load;
}

} // namespace

// The comparison of costs, --compare: the plaza and the open terrain,
// baked and searched by both libraries at the same settings, each measure
// run in rounds that alternate which library goes first, the median of
// each side kept. With --callgrind, each measure runs once on each side
// between a zeroing and a dump of callgrind's counts, labeled with the
// scene, the measure and the side, so that callgrind's totals give the
// instructions of exactly that work. With --profile, each measure runs
// once on each side with no dump, for a profiler that collects only
// within one function.
int Compare(bool callgrind, bool profile)
{
    constexpr int kRounds = 9;
    Counter counter;
    if (!callgrind)
    {
        Say("comparison, median of %d alternated rounds; both in 32 m tiles; %s; load average "
            "%.2f\n",
            kRounds,
            counter.available() ? "instructions are user space's, retired"
                                : "no instruction counter here, time only",
            Load());
    }
    for (int32_t i = 0; i < DiffCompareSceneCount(); ++i)
    {
        DiffScene scene = DiffGetCompareScene(i);
        Detour d;
        int64_t detourBytes = 0;
        DiffMaul* maul = DiffMaulBuild(&scene);
        if (maul == nullptr || !BuildTiled(scene, d, &detourBytes))
        {
            Say("%s: a build failed\n", scene.name);
            DiffMaulDestroy(maul);
            return 1;
        }
        std::vector<TileAt> tiles = Tiles(scene);
        std::vector<std::vector<float>> pairs = Pairs(maul, d);
        double n = pairs.empty() ? 1.0 : static_cast<double>(pairs.size());
        // The paths' shapes, where both reach the end.
        static float maulCorners[256 * 3];
        static float detourCorners[256 * 3];
        int both = 0;
        int shorter = 0;
        int longer = 0;
        double maulLength = 0.0;
        double detourLength = 0.0;
        double maulTurns = 0.0;
        double detourTurns = 0.0;
        double maulNodes = 0.0;
        double detourNodes = 0.0;
        for (const std::vector<float>& p : pairs)
        {
            DiffRoute mr = {maulCorners, 256, 0, 0};
            DiffRoute dr = {detourCorners, 256, 0, 0};
            double ml = 0.0;
            double dl = 0.0;
            int32_t mn = 0;
            int dn = 0;
            int32_t mf = DiffMaulPath(maul, p.data(), p.data() + 3, &ml, &mn, &mr);
            int df = DetourPath(d, p.data(), p.data() + 3, &dl, &dn, &dr);
            maulNodes += mn;
            detourNodes += dn;
            if (mf == 1 && df == 1)
            {
                both += 1;
                maulLength += ml;
                detourLength += dl;
                maulTurns += mr.cornerCount;
                detourTurns += dr.cornerCount;
                shorter += ml < dl * 0.995 ? 1 : 0;
                longer += ml > dl * 1.005 ? 1 : 0;
            }
        }
        std::vector<float> flat = Flat(pairs);
        int32_t count = static_cast<int32_t>(pairs.size());
        DiffMaulPairs* ready = DiffMaulPrepare(maul, flat.data(), count);
        std::vector<DetourPair> detourReady = DetourPrepare(d, pairs);
        int64_t sink = 0;
        int64_t maulBytes = 0;
        struct Work
        {
            const char* name;
            double per;
            std::function<void()> maul;
            std::function<void()> detour;
        };
        const std::vector<Work> works = {
            {"bake", 1.0, [&] { maulBytes = DiffMaulBake(&scene); },
             [&]
             {
                 for (const TileAt& tile : tiles)
                 {
                     unsigned char* data = nullptr;
                     int size = 0;
                     if (Bake(scene, &data, &size, nullptr, &tile))
                     {
                         dtFree(data);
                     }
                 }
             }},
            {"path", n,
             [&]
             {
                 double length = 0.0;
                 for (const std::vector<float>& p : pairs)
                 {
                     sink += DiffMaulPath(maul, p.data(), p.data() + 3, &length, nullptr, nullptr);
                 }
             },
             [&]
             {
                 double length = 0.0;
                 for (const std::vector<float>& p : pairs)
                 {
                     sink += DetourPath(d, p.data(), p.data() + 3, &length, nullptr);
                 }
             }},
            {"nearest", n, [&] { sink += DiffMaulTimeNearest(maul, flat.data(), count); },
             [&] { sink += DetourTimeNearest(d, pairs); }},
            {"search", n, [&] { sink += DiffMaulTimeSearch(maul, ready); },
             [&] { sink += DetourTimeSearch(d, detourReady); }},
            {"straight", n, [&] { sink += DiffMaulTimeStraight(maul, ready); },
             [&] { sink += DetourTimeStraight(d, detourReady); }},
            {"raycast", n, [&] { sink += DiffMaulTimeRaycast(maul, ready); },
             [&] { sink += DetourTimeRaycast(d, detourReady); }},
        };
        if (profile)
        {
            for (const Work& w : works)
            {
                w.maul();
                w.detour();
            }
            DiffMaulPairsDestroy(ready);
            DiffMaulDestroy(maul);
            continue;
        }
        if (callgrind)
        {
            char label[96];
            for (const Work& w : works)
            {
                CALLGRIND_ZERO_STATS;
                w.maul();
                std::snprintf(label, sizeof(label), "%s %s maul %.0f", scene.name, w.name, w.per);
                CALLGRIND_DUMP_STATS_AT(label);
                w.detour();
                std::snprintf(label, sizeof(label), "%s %s detour %.0f", scene.name, w.name, w.per);
                CALLGRIND_DUMP_STATS_AT(label);
            }
        }
        Say("\n%s: %d vertices, %d triangles, %zu tiles, %zu pairs, %d reached by both\n",
            scene.name, scene.vertexCount, scene.triangleCount, tiles.size(), pairs.size(), both);
        Say("%-10s %-12s %12s %12s %-6s %6s\n", "scene", "measure", "maul nav", "detour", "unit",
            "ratio");
        auto Median = [](std::vector<double> v)
        {
            std::sort(v.begin(), v.end());
            return v.empty() ? 0.0 : v[v.size() / 2];
        };
        for (const Work& w : works)
        {
            if (callgrind)
            {
                break;
            }
            std::vector<double> ms;
            std::vector<double> ds;
            std::vector<double> mi;
            std::vector<double> di;
            for (int round = 0; round < kRounds; ++round)
            {
                for (int side = 0; side < 2; ++side)
                {
                    bool maulSide = (side == 0) == (round % 2 == 0);
                    uint64_t before = counter.read();
                    auto start = std::chrono::steady_clock::now();
                    (maulSide ? w.maul : w.detour)();
                    std::chrono::duration<double> spent = std::chrono::steady_clock::now() - start;
                    double instructions = static_cast<double>(counter.read() - before);
                    (maulSide ? ms : ds).push_back(spent.count());
                    (maulSide ? mi : di).push_back(instructions);
                }
            }
            bool bake = std::strcmp(w.name, "bake") == 0;
            if (counter.available())
            {
                Row(scene.name, w.name, Median(mi) / w.per, Median(di) / w.per, bake ? 1e6 : 1e3,
                    bake ? "M ins" : "k ins");
            }
            Row(scene.name, w.name, Median(ms) / w.per, Median(ds) / w.per, bake ? 1e-3 : 1e-6,
                bake ? "ms" : "us");
        }
        double t = tiles.empty() ? 1.0 : static_cast<double>(tiles.size());
        double b = both == 0 ? 1.0 : static_cast<double>(both);
        Row(scene.name, "bytes", static_cast<double>(maulBytes), static_cast<double>(detourBytes),
            1e3, "kB");
        Row(scene.name, "bytes/tile", static_cast<double>(maulBytes) / t,
            static_cast<double>(detourBytes) / t, 1e3, "kB");
        Row(scene.name, "nodes", maulNodes / n, detourNodes / n, 1.0, "");
        Row(scene.name, "length", maulLength / b, detourLength / b, 1.0, "m");
        Row(scene.name, "corners", maulTurns / b, detourTurns / b, 1.0, "");
        Say("%-10s maul nav shorter by more than 0.5%%: %d, longer: %d, of %d\n", scene.name,
            shorter, longer, both);
        DiffMaulPairsDestroy(ready);
        DiffMaulDestroy(maul);
        if (sink < 0)
        {
            Say("%s: a measured call failed\n", scene.name);
        }
    }
    return 0;
}

int main(int argc, char** argv)
{
    if (argc > 1 && std::strcmp(argv[1], "--compare") == 0)
    {
        return Compare(argc > 2 && std::strcmp(argv[2], "--callgrind") == 0,
                       argc > 2 && std::strcmp(argv[2], "--profile") == 0);
    }
    OpenSummary();
    bool pass = true;
    Say("%-10s %6s %6s %8s %6s %8s %9s %8s %6s %6s\n", "scene", "pairs", "fringe", "reach", "both",
        "length", "notlonger", "sums", "apart", "listed");
    for (int32_t i = 0; i < DiffSceneCount(); ++i)
    {
        DiffScene scene = DiffGetScene(i);
        Detour d;
        DiffMaul* maul = DiffMaulBuild(&scene);
        bool built = maul != nullptr && Build(scene, d);
        if (!built)
        {
            Say("%s: %s build failed\n", scene.name, maul == nullptr ? "Maul Nav's" : "Recast's");
            DiffMaulDestroy(maul);
            CloseSummary();
            return 1;
        }
        Tally t;
        Compare(scene.name, maul, d, t);
        DiffMaulDestroy(maul);
        double reach = t.snapped > 0 ? static_cast<double>(t.reachAgree) / t.snapped : 0.0;
        double both = t.bothReached > 0 ? static_cast<double>(t.bothReached) : 1.0;
        double length = t.lengthAgree / both;
        double notLonger = t.notLonger / both;
        double sums = t.detourSum > 0.0 ? t.maulSum / t.detourSum - 1.0 : 0.0;
        Say("%-10s %6d %6d %7.1f%% %6d %7.1f%% %8.1f%% %+7.2f%% %6d %6d\n", scene.name, t.snapped,
            t.unsnapped, 100.0 * reach, t.bothReached, 100.0 * length, 100.0 * notLonger,
            100.0 * sums, t.apart, t.listed);
        pass = pass && t.snapped >= kPairs * 9 / 10 && reach >= kReachFloor &&
               length >= kLengthFloor && notLonger >= kNotLongerFloor &&
               std::fabs(sums) <= kSumBound && t.listed == t.apart && t.stale == 0;
    }
    Say(pass ? "agreement within the floors, lengths apart as listed\n"
             : "agreement below a floor, or lengths apart not as listed\n");
    // The same pairs over each scene baked again with a strip of area 2
    // across its middle, short of its far side: with area 2 at 4 per
    // meter, the paths compared by what they cost, and left out, so that
    // the ways round it are compared.
    bool costs = true;
    Say("\n%-16s %6s %6s %8s %6s %8s %9s %8s %6s %6s\n", "scene", "pairs", "fringe", "reach",
        "both", "length", "notlonger", "sums", "apart", "listed");
    for (int32_t i = 0; i < DiffSceneCount(); ++i)
    {
        DiffScene scene = DiffGetScene(i);
        float lo[3];
        float hi[3];
        rcCalcBounds(scene.vertices, scene.vertexCount, lo, hi);
        const DiffArea strip = {lo[0] + 0.40f * (hi[0] - lo[0]), lo[2] + 0.05f * (hi[2] - lo[2]),
                                lo[0] + 0.55f * (hi[0] - lo[0]), lo[2] + 0.75f * (hi[2] - lo[2])};
        for (int excluded = 0; excluded < 2; ++excluded)
        {
            char label[32];
            std::snprintf(label, sizeof(label), "%s+%s", scene.name,
                          excluded != 0 ? "without" : "costs");
            scene = DiffGetScene(i);
            Detour d;
            DiffMaul* maul = DiffMaulBuildAreas(&scene, &strip);
            if (maul == nullptr || !Build(scene, d, &strip))
            {
                Say("%s: a build failed\n", label);
                DiffMaulDestroy(maul);
                costs = false;
                continue;
            }
            DiffMaulSetArea2(maul, 4.0f, excluded != 0);
            d.filter.setAreaCost(2, 4.0f);
            d.filter.setIncludeFlags(excluded != 0 ? 1 : 0xffff);
            Tally t;
            Compare(label, maul, d, t, excluded != 0 ? nullptr : &strip, 4.0);
            DiffMaulDestroy(maul);
            double reach = t.snapped > 0 ? static_cast<double>(t.reachAgree) / t.snapped : 0.0;
            double both = t.bothReached > 0 ? static_cast<double>(t.bothReached) : 1.0;
            double length = t.lengthAgree / both;
            double notLonger = t.notLonger / both;
            double sums = t.detourSum > 0.0 ? t.maulSum / t.detourSum - 1.0 : 0.0;
            Say("%-16s %6d %6d %7.1f%% %6d %7.1f%% %8.1f%% %+7.2f%% %6d %6d\n", label, t.snapped,
                t.unsnapped, 100.0 * reach, t.bothReached, 100.0 * length, 100.0 * notLonger,
                100.0 * sums, t.apart, t.listed);
            bool costed = excluded == 0;
            costs = costs && t.snapped >= kPairs * 3 / 4 && reach >= kReachFloor &&
                    length >= (costed ? kCostLengthFloor : kLengthFloor) &&
                    notLonger >= kNotLongerFloor &&
                    (costed ? sums : std::fabs(sums)) <= kSumBound && t.listed == t.apart &&
                    t.stale == 0;
        }
    }
    Say(costs ? "with area costs and exclusion, agreement within the floors, lengths apart as "
                "listed\n"
              : "with area costs and exclusion, agreement below a floor, or lengths apart not as "
                "listed\n");
    pass = pass && costs;
    // Rays: each pair agrees, or is banded or grazed as kRayAllowed lists
    // it, and every ray that stopped crosses its own wall near its stop.
    bool rays = true;
    Say("\n%-10s %6s %8s %6s %8s %8s %6s %6s %6s %6s %7s\n", "scene", "rays", "ends", "hits",
        "close", "differ", "banded", "grazed", "listed", "stops", "crossed");
    for (int32_t i = 0; i < DiffSceneCount(); ++i)
    {
        DiffScene scene = DiffGetScene(i);
        Detour d;
        DiffMaul* maul = DiffMaulBuild(&scene);
        if (maul != nullptr && Build(scene, d))
        {
            RayTally t;
            CompareRays(scene.name, maul, d, t);
            double cast = t.cast > 0 ? static_cast<double>(t.cast) : 1.0;
            double hits = t.bothHit > 0 ? static_cast<double>(t.bothHit) : 1.0;
            Say("%-10s %6d %7.1f%% %6d %7.1f%% %8d %6d %6d %6d %6d %7d\n", scene.name, t.cast,
                100.0 * t.endAgree / cast, t.bothHit, 100.0 * t.hitClose / hits, t.disagree,
                t.banded, t.grazed, t.listed, t.stops, t.crossed);
            rays = rays && t.listed == t.disagree && t.stale == 0 && t.crossed == t.stops;
        }
        DiffMaulDestroy(maul);
    }
    Say(rays ? "rays agree, or differ as listed within the wall band\n"
             : "rays differ past the wall band or the list\n");
    pass = pass && rays;
    // Walls: each point agrees, or differs as kWallAllowed lists it.
    bool walls = true;
    Say("\n%-10s %6s %8s %6s %8s %8s %6s\n", "scene", "points", "found", "both", "close", "differ",
        "listed");
    for (int32_t i = 0; i < DiffSceneCount(); ++i)
    {
        DiffScene scene = DiffGetScene(i);
        Detour d;
        DiffMaul* maul = DiffMaulBuild(&scene);
        if (maul != nullptr && Build(scene, d))
        {
            WallTally t;
            CompareWalls(scene.name, maul, d, t);
            double searched = t.searched > 0 ? static_cast<double>(t.searched) : 1.0;
            double both = t.bothFound > 0 ? static_cast<double>(t.bothFound) : 1.0;
            Say("%-10s %6d %7.1f%% %6d %7.1f%% %8d %6d\n", scene.name, t.searched,
                100.0 * t.foundAgree / searched, t.bothFound, 100.0 * t.close / both, t.differ,
                t.listed);
            walls = walls && t.listed == t.differ && t.stale == 0;
        }
        DiffMaulDestroy(maul);
    }
    Say(walls ? "walls agree, or differ as listed\n" : "walls differ past the list\n");
    pass = pass && walls;
    // Moves: each pair's moves end together, or apart as kMoveAllowed
    // lists it.
    bool moves = true;
    Say("\n%-10s %6s %8s %6s %8s %8s %6s %6s %6s\n", "scene", "moves", "ends", "stops", "close",
        "differ", "banded", "wider", "listed");
    for (int32_t i = 0; i < DiffSceneCount(); ++i)
    {
        DiffScene scene = DiffGetScene(i);
        Detour d;
        DiffMaul* maul = DiffMaulBuild(&scene);
        if (maul != nullptr && Build(scene, d))
        {
            MoveTally t;
            CompareMoves(scene.name, maul, d, t);
            double moved = t.moved > 0 ? static_cast<double>(t.moved) : 1.0;
            double stops = t.bothStopped > 0 ? static_cast<double>(t.bothStopped) : 1.0;
            Say("%-10s %6d %7.1f%% %6d %7.1f%% %8d %6d %6d %6d\n", scene.name, t.moved,
                100.0 * t.endAgree / moved, t.bothStopped, 100.0 * t.close / stops, t.differ,
                t.banded, t.wider, t.listed);
            moves = moves && t.listed == t.differ && t.stale == 0;
        }
        DiffMaulDestroy(maul);
    }
    Say(moves ? "moves end together, or apart as listed\n" : "moves end apart past the list\n");
    pass = pass && moves;
    // Nearest points: each agrees, or differs as kNearAllowed lists it.
    bool nearest = true;
    Say("\n%-10s %6s %8s %6s %6s %8s %8s %6s\n", "scene", "points", "found", "both", "over",
        "close", "differ", "listed");
    for (int32_t i = 0; i < DiffSceneCount(); ++i)
    {
        DiffScene scene = DiffGetScene(i);
        Detour d;
        DiffMaul* maul = DiffMaulBuild(&scene);
        if (maul != nullptr && Build(scene, d))
        {
            NearTally t;
            CompareNearest(scene.name, maul, d, t);
            double queried = t.queried > 0 ? static_cast<double>(t.queried) : 1.0;
            double both = t.bothFound > 0 ? static_cast<double>(t.bothFound) : 1.0;
            Say("%-10s %6d %7.1f%% %6d %6d %7.1f%% %8d %6d\n", scene.name, t.queried,
                100.0 * t.foundAgree / queried, t.bothFound, t.bothOver, 100.0 * t.close / both,
                t.differ, t.listed);
            nearest = nearest && t.listed == t.differ && t.stale == 0;
        }
        DiffMaulDestroy(maul);
    }
    Say(nearest ? "nearest points agree, or differ as listed\n"
                : "nearest points differ past the list\n");
    pass = pass && nearest;
    Counter counter;
    Say("\ncosts, best of five, reported and not gated; both in 32 m tiles; %s; load average "
        "%.2f\n",
        counter.available() ? "instructions are user space's, retired"
                            : "no instruction counter here, time only",
        Load());
    Say("%-10s %-12s %12s %12s %-6s %6s\n", "scene", "measure", "maul nav", "detour", "unit",
        "ratio");
    for (int32_t i = 0; i < DiffSceneCount(); ++i)
    {
        DiffScene scene = DiffGetScene(i);
        Detour d;
        int64_t bytes = 0;
        DiffMaul* maul = DiffMaulBuild(&scene);
        if (maul != nullptr && BuildTiled(scene, d, &bytes))
        {
            Costs(counter, scene, maul, d, bytes);
        }
        DiffMaulDestroy(maul);
    }
    CloseSummary();
    return pass ? 0 : 1;
}
