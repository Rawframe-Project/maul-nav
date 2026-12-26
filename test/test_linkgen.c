// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Link generation: drops off a platform, jumps across a gap,
// none past a pillar one walks round, the clearance test, the buffer, and
// a path through the links staged.

#include "defs_for.h"
#include "stored_tiles.h"
#include "test_harness.h"
#include "trench.h"

#include "maul-nav/bake.h"
#include "maul-nav/base.h"
#include "maul-nav/linkgen.h"
#include "maul-nav/navmesh.h"
#include "maul-nav/query.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

// The hash of the links generated, the same on every platform.
#define LINKS_HASH 0x768644e0f96be61bull

enum
{
    LINKS = 512,
    TILE_CAPACITY = 1 << 14
};

static mnavLinkDef s_links[LINKS];

// The trench from its stored tiles (test/trench.h, written by test_stored
// --write), so that a change to the bake leaves the links' hash alone.
static mnavNavmesh* Load(void)
{
    const uint8_t* const tiles[2] = {s_trench0, s_trench1};
    const size_t sizes[2] = {sizeof(s_trench0), sizeof(s_trench1)};
    mnavBakeDef def = mnavDefaultBakeDef();
    mnavNavmesh* navmesh = nullptr;
    mnavNavmeshDef meshDef = NavmeshDefFor(&def);
    meshDef.tier = mnav_tierModifiers;
    CHECK(mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success, "navmesh");
    for (int32_t t = 0; t < 2; ++t)
    {
        CHECK(mnavNavmesh_StageTile(navmesh, tiles[t], sizes[t]).result == mnav_success, "staged");
    }
    CHECK(mnavNavmesh_Commit(navmesh) == mnav_success, "committed");
    return navmesh;
}

static mnavQuery* Query(void)
{
    mnavQueryDef def = mnavDefaultQueryDef();
    mnavQuery* query = nullptr;
    CHECK(mnavCreateQuery(&def, &query) == mnav_success, "query");
    return query;
}

static mnavLinkGenDef Def(void)
{
    mnavLinkGenDef def = mnavDefaultLinkGenDef();
    def.jumpMax = 3.0f;
    return def;
}

static bool Refuse(void* context, mnavPos3 from, mnavPos3 to)
{
    (void)from;
    (void)to;
    *(int32_t*)context += 1;
    return false;
}

// Whether the first count links of two lists are the same, field by
// field: the def has padding.
static bool SameLinks(const mnavLinkDef* a, const mnavLinkDef* b, int32_t count)
{
    for (int32_t i = 0; i < count; ++i)
    {
        if (memcmp(&a[i].start, &b[i].start, sizeof(a[i].start)) != 0 ||
            memcmp(&a[i].end, &b[i].end, sizeof(a[i].end)) != 0 || a[i].radius != b[i].radius ||
            a[i].cost != b[i].cost || a[i].kind != b[i].kind || a[i].twoWay != b[i].twoWay ||
            a[i].width != b[i].width)
        {
            return false;
        }
    }
    return true;
}

static void TestKinds(const mnavNavmesh* navmesh)
{
    mnavQuery* query = Query();
    mnavLinkGenDef def = Def();
    int32_t count = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success,
          "generated");
    int32_t drops = 0;
    int32_t across = 0;
    int32_t back = 0;
    int32_t wrong = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        const mnavLinkDef* l = &s_links[i];
        bool onPlatform = l->start.y > 1.2 && l->start.x > 9.0 && l->start.x < 21.0;
        if (l->kind == mnav_linkDrop && onPlatform && fabs(l->end.y) < 0.3 && !l->twoWay)
        {
            drops += 1;
        }
        else if (l->kind == mnav_linkJump && l->start.x < 30.0 && l->end.x > 31.2)
        {
            across += 1;
        }
        else if (l->kind == mnav_linkJump && l->start.x > 31.2 && l->end.x < 30.0)
        {
            back += 1;
        }
        else
        {
            wrong += 1;
            printf("unexpected link (%.2f %.2f %.2f) -> (%.2f %.2f %.2f) kind %d\n", l->start.x,
                   l->start.y, l->start.z, l->end.x, l->end.y, l->end.z, l->kind);
        }
    }
    printf("links %d: drops %d, jumps across %d and back %d\n", count, drops, across, back);
    CHECK(drops > 20 && across > 10 && back > 10 && wrong == 0,
          "drops off the platform and jumps both ways across the gap, nothing else");
    // Field by field: the def has padding.
    uint64_t hash = MNAV_HASH_INIT;
    for (int32_t i = 0; i < count; ++i)
    {
        const mnavLinkDef* l = &s_links[i];
        const uint8_t small[2] = {l->kind, l->twoWay ? 1u : 0u};
        hash = mnavHash64(hash, &l->start, (int64_t)sizeof(l->start));
        hash = mnavHash64(hash, &l->end, (int64_t)sizeof(l->end));
        hash = mnavHash64(hash, &l->radius, (int64_t)sizeof(l->radius));
        hash = mnavHash64(hash, &l->cost, (int64_t)sizeof(l->cost));
        hash = mnavHash64(hash, small, 2);
        hash = mnavHash64(hash, &l->width, (int64_t)sizeof(l->width));
    }
    printf("LINKS_HASH=%016llx\n", (unsigned long long)hash);
    CHECK(hash == LINKS_HASH, "the pinned hash");
    // Without the walking rule, links past the pillar appear.
    def.detour = 0.0f;
    int32_t loose = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &loose) == mnav_success &&
              loose > count,
          "the walking rule drops links");
    mnavDestroyQuery(query);
}

static void TestClimbAndAreas(mnavNavmesh* navmesh)
{
    // Drops of 1.5 m go both ways when the agent climbs 2 m.
    mnavQuery* query = Query();
    mnavLinkGenDef def = Def();
    def.climbMax = 2.0f;
    int32_t count = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success,
          "generated");
    int32_t both = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        both += s_links[i].kind == mnav_linkDrop && s_links[i].twoWay ? 1 : 0;
    }
    CHECK(both > 20, "drops both ways");
    // Drops up to 8 m reach both the slab and the trench below the
    // platform's edges; they land on the slab, the highest.
    def = Def();
    def.dropMax = 8.0f;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success,
          "generated");
    int32_t onSlab = 0;
    int32_t deep = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        const mnavLinkDef* l = &s_links[i];
        if (l->kind == mnav_linkDrop && l->start.y > 1.2)
        {
            onSlab += fabs(l->end.y) < 0.3 ? 1 : 0;
            deep += fabs(l->end.y) < 0.3 ? 0 : 1;
        }
    }
    CHECK(onSlab > 20 && deep == 0, "the highest surface below");
    // The platform painted with an area the filter leaves out: no drops
    // start on it.
    mnavPolygonId top[64];
    mnavFound found;
    CHECK(mnavNavmesh_FindPolygons(navmesh, (mnavPos3){15.0, 1.5, 16.0},
                                   (mnavVec3){5.0f, 0.3f, 6.0f}, nullptr, top, 64,
                                   &found) == mnav_success &&
              found.polygonCount > 0,
          "the platform's polygons");
    for (int32_t i = 0; i < found.polygonCount; ++i)
    {
        CHECK(mnavPolygon_StageArea(navmesh, top[i], 3) == mnav_success, "painted");
    }
    CHECK(mnavNavmesh_Commit(navmesh) == mnav_success, "committed");
    mnavQueryFilter without = mnavDefaultQueryFilter();
    without.areas &= ~((uint64_t)1 << 3);
    def = Def();
    int32_t drops = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, &without,
                                  s_links, LINKS, &count) == mnav_success,
          "generated");
    for (int32_t i = 0; i < count; ++i)
    {
        drops += s_links[i].kind == mnav_linkDrop ? 1 : 0;
    }
    CHECK(drops == 0 && count > 0, "no drops from the left-out platform");
    for (int32_t i = 0; i < found.polygonCount; ++i)
    {
        CHECK(mnavPolygon_StageArea(navmesh, top[i], mnav_areaWalkable) == mnav_success,
              "painted back");
    }
    CHECK(mnavNavmesh_Commit(navmesh) == mnav_success, "committed");
    mnavDestroyQuery(query);
}

static void TestChecksAndBuffer(const mnavNavmesh* navmesh)
{
    mnavQuery* query = Query();
    mnavLinkGenDef def = Def();
    int32_t all = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &all) == mnav_success,
          "generated");
    static mnavLinkDef full[LINKS];
    memcpy(full, s_links, sizeof(full));
    // Links past a short buffer are not filtered against each other: the
    // count is room enough, more than are kept here.
    int32_t count = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, 3, &count) == mnav_errorCapacity &&
              count > all && count <= LINKS && SameLinks(s_links, full, 3),
          "a short buffer: the first links, and a count past them");
    int32_t again = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, count, &again) == mnav_success &&
              again == all && SameLinks(s_links, full, all),
          "the count as the capacity: every link");
    count = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  nullptr, 0, &count) == mnav_errorCapacity &&
              count > all,
          "no buffer, counted");
    // Tile 1 holds the pillar and none of the edges that make links.
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){1, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success &&
              count == 0,
          "only the tiles asked for");
    int32_t asked = 0;
    def.clearance = Refuse;
    def.context = &asked;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success &&
              count == 0 && asked > 0,
          "the host refuses every way");
    def = Def();
    def.dropMax = 0.0f;
    def.jumpMax = 0.0f;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success &&
              count == 0,
          "both kinds off");
    def = Def();
    def.spacing = 0.0f;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_errorInvalid,
          "no spacing");
    float cell = mnavDefaultBakeDef().cellSize;
    def.spacing = nextafterf(cell, 0.0f);
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_errorInvalid,
          "a spacing just below a cell");
    def.spacing = cell;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success,
          "a spacing of one cell");
    def = Def();
    def.dropMax = MNAV_MAX_LINK_REACH * 2.0f;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_errorLimit,
          "a drop past the reach");
    def.dropMax = INFINITY;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_errorLimit,
          "an infinite drop");
    // A NaN or a value below 0 in each distance and cost.
    bool refused = true;
    for (int32_t k = 0; k < 8; ++k)
    {
        for (int32_t bad = 0; bad < 2; ++bad)
        {
            def = Def();
            float* values[8] = {&def.spacing,        &def.dropMax, &def.jumpMax,  &def.climbMax,
                                &def.filterDistance, &def.radius,  &def.dropCost, &def.jumpCost};
            *values[k] = bad == 0 ? NAN : -1.0f;
            refused = refused &&
                      mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0},
                                              nullptr, s_links, LINKS, &count) == mnav_errorInvalid;
        }
    }
    CHECK(refused, "a def value NaN or below 0");
    // Kinds past the last, and negative ones, which a signed comparison
    // would let through.
    const mnavLinkKind kinds[3] = {MNAV_LINK_KINDS, -1, INT32_MIN};
    for (int32_t i = 0; i < 3; ++i)
    {
        def = Def();
        def.dropKind = kinds[i];
        CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                      s_links, LINKS, &count) == mnav_errorInvalid,
              "no such drop kind");
        def = Def();
        def.jumpKind = kinds[i];
        CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                      s_links, LINKS, &count) == mnav_errorInvalid,
              "no such jump kind");
    }
    def = Def();
    def.detour = 0.5f;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_errorInvalid,
          "a detour under 1");
    def = Def();
    def.cookie = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_errorInvalid,
          "not a def");
    def = Def();
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){1, 0, 0, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_errorInvalid &&
              mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                      nullptr, 4, &count) == mnav_errorInvalid,
          "bad arguments");
    mnavDestroyQuery(query);
}

static void TestPathThroughLinks(mnavNavmesh* navmesh)
{
    // From the platform to the far slab: down a drop, then across a jump.
    mnavQuery* query = Query();
    mnavLinkGenDef def = Def();
    int32_t count = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, &(mnavTileRange){0, 0, 1, 0}, nullptr,
                                  s_links, LINKS, &count) == mnav_success,
          "generated");
    for (int32_t i = 0; i < count; ++i)
    {
        mnavLinkId id;
        CHECK(mnavStageLink(navmesh, &s_links[i], &id) == mnav_success, "staged");
    }
    CHECK(mnavNavmesh_Commit(navmesh) == mnav_success, "committed");
    mnavNearest a;
    mnavNearest b;
    CHECK(mnavNavmesh_FindNearest(navmesh, (mnavPos3){15.0, 1.5, 16.0},
                                  (mnavVec3){1.0f, 1.0f, 1.0f}, nullptr, &a) == mnav_success &&
              mnavNavmesh_FindNearest(navmesh, (mnavPos3){55.0, 0.0, 16.0},
                                      (mnavVec3){1.0f, 1.0f, 1.0f}, nullptr, &b) == mnav_success &&
              a.polygon.slot != 0 && b.polygon.slot != 0,
          "ends");
    mnavPath path;
    CHECK(mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, nullptr,
                             &path) == mnav_success &&
              path.end == mnav_pathFound && path.linkCount == 2,
          "a drop and a jump");
    mnavDestroyQuery(query);
}

// With no agent radius the walkable area reaches the gap's sides, and the
// first jump box lies on the takeoff's own edge. The trench baked so
// (fresh, so checked exactly and not hashed) still jumps the gap both
// ways, and every jump crosses it.
static void TestNoRadius(void)
{
    mnavBakeDef bake = mnavDefaultBakeDef();
    bake.agent.radius = 0.0f;
    mnavNavmeshDef meshDef = NavmeshDefFor(&bake);
    mnavBaker* baker = nullptr;
    mnavNavmesh* navmesh = nullptr;
    CHECK(mnavCreateBaker(&bake, &baker).result == mnav_success &&
              mnavCreateNavmesh(&meshDef, &navmesh).result == mnav_success,
          "a baker and a navmesh with no radius");
    const mnavTriangleMesh trench = Trench();
    const mnavBakeInput input = {&trench, 1, nullptr, 0, nullptr, 0, nullptr};
    static uint8_t bytes[TILE_CAPACITY];
    for (int32_t t = 0; t < 2; ++t)
    {
        size_t size = 0;
        CHECK(mnavBaker_BakeTile(baker, &input, t, 0, nullptr) == mnav_success &&
                  mnavBaker_CopyTile(baker, bytes, TILE_CAPACITY, &size) == mnav_success &&
                  mnavNavmesh_StageTile(navmesh, bytes, size).result == mnav_success,
              "a tile baked and staged");
    }
    CHECK(mnavNavmesh_Commit(navmesh) == mnav_success, "committed");
    mnavQuery* query = Query();
    mnavLinkGenDef def = Def();
    int32_t count = 0;
    CHECK(mnavQuery_GenerateLinks(query, navmesh, &def, nullptr, nullptr, s_links, LINKS, &count) ==
              mnav_success,
          "generated");
    int32_t across = 0;
    int32_t back = 0;
    int32_t wrong = 0;
    for (int32_t i = 0; i < count; ++i)
    {
        const mnavLinkDef* l = &s_links[i];
        if (l->kind != mnav_linkJump)
        {
            continue;
        }
        // Slab A ends at x = 30 and slab B starts at 31.2.
        if (l->start.x < 30.1 && l->end.x > 31.1)
        {
            across += 1;
        }
        else if (l->start.x > 31.1 && l->end.x < 30.1)
        {
            back += 1;
        }
        else
        {
            wrong += 1;
        }
    }
    printf("no radius: jumps across %d and back %d, others %d\n", across, back, wrong);
    CHECK(across > 10 && back > 10 && wrong == 0, "jumps both ways across the gap, nothing else");
    mnavDestroyQuery(query);
    mnavDestroyNavmesh(navmesh);
    mnavDestroyBaker(baker);
}

// Two platforms 4 m up over two 16 m tiles along X, z from 2 to 14, the
// near one's ledge at x = ledge and the far one from 2 m past it. A bridge
// fills the gap from z = 2 to the one given, 0 for none.
static mnavTriangleMesh Ledges(float ledge, float bridge)
{
    static mnavVec3 vertices[12];
    static const int32_t indices[18] = {0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7, 8, 9, 10, 8, 10, 11};
    const float x[3][2] = {{2.0f, ledge}, {ledge + 2.0f, 30.0f}, {ledge, ledge + 2.0f}};
    for (int32_t q = 0; q < 3; ++q)
    {
        float far = q == 2 ? bridge : 14.0f;
        vertices[4 * q] = (mnavVec3){x[q][0], 4.0f, 2.0f};
        vertices[4 * q + 1] = (mnavVec3){x[q][0], 4.0f, far};
        vertices[4 * q + 2] = (mnavVec3){x[q][1], 4.0f, far};
        vertices[4 * q + 3] = (mnavVec3){x[q][1], 4.0f, 2.0f};
    }
    return (mnavTriangleMesh){vertices, 12, indices, bridge > 0.0f ? 6 : 4, nullptr};
}

typedef struct LedgeWorld
{
    mnavBaker* baker;
    mnavNavmesh* navmesh;
    mnavQuery* query;
} LedgeWorld;

static LedgeWorld LedgeBegin(void)
{
    mnavBakeDef bake = mnavDefaultBakeDef();
    bake.tileCells = 64;
    mnavNavmeshDef meshDef = NavmeshDefFor(&bake);
    meshDef.tier = mnav_tierDynamic;
    LedgeWorld w = {nullptr, nullptr, Query()};
    CHECK(mnavCreateBaker(&bake, &w.baker).result == mnav_success &&
              mnavCreateNavmesh(&meshDef, &w.navmesh).result == mnav_success,
          "a baker and a navmesh");
    return w;
}

static void LedgeEnd(LedgeWorld* w)
{
    mnavDestroyQuery(w->query);
    mnavDestroyNavmesh(w->navmesh);
    mnavDestroyBaker(w->baker);
}

static void LedgeTile(LedgeWorld* w, int32_t x, mnavTriangleMesh mesh)
{
    static uint8_t bytes[TILE_CAPACITY];
    const mnavBakeInput input = {&mesh, 1, nullptr, 0, nullptr, 0, nullptr};
    size_t size = 0;
    CHECK(mnavBaker_BakeTile(w->baker, &input, x, 0, nullptr) == mnav_success &&
              mnavBaker_CopyTile(w->baker, bytes, TILE_CAPACITY, &size) == mnav_success &&
              mnavNavmesh_StageTile(w->navmesh, bytes, size).result == mnav_success,
          "a tile baked and staged");
}

// Commits what is staged and generates over the whole navmesh: the links
// out from the near ledge and back from the far one.
typedef struct LedgeLinks
{
    int32_t out;
    int32_t back;
} LedgeLinks;

static LedgeLinks LedgeGenerate(LedgeWorld* w, const mnavLinkGenDef* def)
{
    LedgeLinks links = {0, 0};
    int32_t count = 0;
    CHECK(mnavNavmesh_Commit(w->navmesh) == mnav_success &&
              mnavQuery_GenerateLinks(w->query, w->navmesh, def, nullptr, nullptr, s_links, LINKS,
                                      &count) == mnav_success,
          "committed and generated");
    for (int32_t i = 0; i < count; ++i)
    {
        CHECK(s_links[i].kind == mnav_linkJump, "a jump");
        links.out += s_links[i].start.x < s_links[i].end.x ? 1 : 0;
        links.back += s_links[i].start.x > s_links[i].end.x ? 1 : 0;
    }
    return links;
}

// The walkable ground ends an agent's radius, 0.5 m, inside a ledge. At
// 16.75 what reaches past the tile side at x = 16 is too thin to keep, so
// the ground ends exactly on that side, where the tile across joins
// nothing. The jumps out are those of a ledge short of it.
static void TestLedgeOnTileSide(void)
{
    mnavLinkGenDef def = mnavDefaultLinkGenDef();
    def.jumpMax = 4.0f;
    const float ledges[3] = {16.25f, 16.5f, 16.75f};
    LedgeLinks found[3];
    for (int32_t i = 0; i < 3; ++i)
    {
        LedgeWorld w = LedgeBegin();
        LedgeTile(&w, 0, Ledges(ledges[i], 0.0f));
        LedgeTile(&w, 1, Ledges(ledges[i], 0.0f));
        found[i] = LedgeGenerate(&w, &def);
        printf("ledge at %.2f: jumps out %d, back %d\n", (double)ledges[i], found[i].out,
               found[i].back);
        LedgeEnd(&w);
    }
    CHECK(found[1].out > 5 && found[1].out == found[1].back && found[0].out == found[1].out &&
              found[2].out == found[1].out,
          "as many jumps out as back, wherever the tile side is");
}

// The same ledge as the tile across comes and goes: open only while a tile
// is there that joins nothing, and only where it joins nothing.
static void TestLedgeAsTilesChange(void)
{
    mnavLinkGenDef def = mnavDefaultLinkGenDef();
    def.jumpMax = 4.0f;
    // The bridge is a short way round; every jump is kept.
    def.detour = 0.0f;
    LedgeWorld w = LedgeBegin();
    LedgeTile(&w, 0, Ledges(16.75f, 0.0f));
    LedgeLinks links = LedgeGenerate(&w, &def);
    CHECK(links.out == 0 && links.back == 0, "no tile across: not known to be open");
    LedgeTile(&w, 1, Ledges(16.75f, 0.0f));
    LedgeLinks apart = LedgeGenerate(&w, &def);
    CHECK(apart.out > 5 && apart.back > 5, "a tile across that joins nothing");
    LedgeTile(&w, 1, Ledges(16.75f, 8.0f));
    links = LedgeGenerate(&w, &def);
    printf("a tile that joins a part of the side: jumps out %d, back %d\n", links.out, links.back);
    CHECK(links.out > 0 && links.out < apart.out, "a tile that joins a part of the side");
    for (int32_t i = 0; i < links.out + links.back; ++i)
    {
        CHECK(s_links[i].start.x > 16.0 || s_links[i].start.z > 7.0, "none out where it joins");
    }
    LedgeTile(&w, 1, Ledges(16.75f, 14.0f));
    links = LedgeGenerate(&w, &def);
    CHECK(links.out == 0 && links.back == 0, "a tile that joins the whole side");
    CHECK(mnavNavmesh_StageTileRemoval(w.navmesh, 1, 0) == mnav_success, "staged");
    links = LedgeGenerate(&w, &def);
    CHECK(links.out == 0 && links.back == 0, "the tile taken away");
    LedgeTile(&w, 1, Ledges(16.75f, 0.0f));
    links = LedgeGenerate(&w, &def);
    CHECK(links.out == apart.out && links.back == apart.back, "and built anew");
    LedgeEnd(&w);
}

// The same two tiles built in different orders, so in different slots:
// the same links, bit for bit.
static void TestLedgeInAnyOrder(void)
{
    mnavLinkGenDef def = mnavDefaultLinkGenDef();
    def.jumpMax = 4.0f;
    const float bridges[2] = {0.0f, 8.0f};
    static mnavLinkDef first[LINKS];
    for (int32_t b = 0; b < 2; ++b)
    {
        // Together; tile 0 first; tile 1 first; and tile 0 taken away and
        // built anew beside a tile 1 that joined the whole side before.
        LedgeLinks expected = {0, 0};
        for (int32_t order = 0; order < 4; ++order)
        {
            LedgeWorld w = LedgeBegin();
            if (order == 3)
            {
                LedgeTile(&w, 1, Ledges(16.75f, 14.0f));
                LedgeTile(&w, 0, Ledges(16.75f, 14.0f));
                (void)LedgeGenerate(&w, &def);
                CHECK(mnavNavmesh_StageTileRemoval(w.navmesh, 0, 0) == mnav_success, "staged");
                (void)LedgeGenerate(&w, &def);
            }
            // The scene has one set of vertices: made after the one above.
            const mnavTriangleMesh mesh = Ledges(16.75f, bridges[b]);
            LedgeTile(&w, order < 2 ? 0 : 1, mesh);
            if (order != 0)
            {
                (void)LedgeGenerate(&w, &def);
            }
            LedgeTile(&w, order < 2 ? 1 : 0, mesh);
            LedgeLinks links = LedgeGenerate(&w, &def);
            if (order == 0)
            {
                expected = links;
                memcpy(first, s_links, sizeof(first));
            }
            CHECK(links.out > 0 && links.out == expected.out && links.back == expected.back &&
                      SameLinks(s_links, first, links.out + links.back),
                  "the same links in any order of building");
            LedgeEnd(&w);
        }
    }
}

int main(void)
{
    mnavNavmesh* navmesh = Load();
    TestKinds(navmesh);
    TestClimbAndAreas(navmesh);
    TestChecksAndBuffer(navmesh);
    TestPathThroughLinks(navmesh);
    mnavDestroyNavmesh(navmesh);
    TestNoRadius();
    TestLedgeOnTileSide();
    TestLedgeAsTilesChange();
    TestLedgeInAnyOrder();
    return s_failures == 0 ? 0 : 1;
}
