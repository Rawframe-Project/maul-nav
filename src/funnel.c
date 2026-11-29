// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// From a search's last node to its corridor and straight path: the funnel
// algorithm, stretch by stretch between off-mesh links, and within a
// stretch run by run where the cost per meter changes.

#include "funnel.h"

#include "invariant.h"
#include "navmesh.h"
#include "query.h"

#include "maul-nav/base.h"
#include "maul-nav/navmesh.h"
#include "maul-nav/query.h"

#include <math.h>
#include <stdint.h>

// The golden-section steps that place a point between two runs on its
// portal, and the most sweeps over those points: 40 steps narrow a portal
// to 0.618^40 of its length, under 1e-8; each sweep lowers the cost or
// keeps it, and the sweeps stop once none moves a point WEIGH_SETTLED
// meters or more on the ground.
#define WEIGH_STEPS   40
#define WEIGH_SWEEPS  16
#define WEIGH_SETTLED 1e-6

// Writes the polygons from the start to node last into the corridor.
int32_t mnavPathPolygons(mnavQuery* query, const mnavNavmesh* navmesh, int32_t last)
{
    int32_t count = 0;
    // Nodes in one polygon are one visit, except across an off-mesh link:
    // a link landing on the polygon it took off from leaves it and comes
    // back, two visits the corridor keeps apart.
    bool crossed = false;
    for (int32_t n = last; n != MNAV_NO_NODE; n = query->nodes[n].parent)
    {
        const mnavSearchNode* node = &query->nodes[n];
        mnavPolygonId id = {(uint32_t)node->slot + 1, navmesh->slots[node->slot].generation,
                            (uint32_t)node->polygon};
        const mnavPolygonId* previous = count > 0 ? &query->corridor[count - 1] : nullptr;
        if (previous == nullptr || crossed || previous->slot != id.slot ||
            previous->polygon != id.polygon)
        {
            // A node is a visit, so the corridor fits the node limit.
            MNAV_ASSERT(count < query->limits.nodes);
            query->corridor[count++] = id;
        }
        crossed = node->tag == MNAV_TAG_OFFMESH;
    }
    for (int32_t i = 0; i < count / 2; ++i)
    {
        mnavPolygonId swap = query->corridor[i];
        query->corridor[i] = query->corridor[count - 1 - i];
        query->corridor[count - 1 - i] = swap;
    }
    return count;
}

const mnavQueryFilter* mnavWeighing(const mnavQueryFilter* filter)
{
    return filter == nullptr || filter->pullByLength ? nullptr : filter;
}

float mnavPortalCost(const mnavNavmesh* navmesh, const mnavQueryFilter* filter, mnavPolygonId id)
{
    if (filter == nullptr)
    {
        return 0.0f;
    }
    const mnavTile* tile = nullptr;
    return filter->costs[mnavPolygonOf(navmesh, id, &tile)->area];
}

// Writes the portals from the start point to node last, and the end point
// or, short of it, the point the search stood at on the last portal as a
// portal of one point; each with the cost per meter of the polygon it
// leads into, under a filter that weighs costs.
static int32_t Portals(mnavQuery* query, const mnavNavmesh* navmesh, int32_t last,
                       const mnavQueryFilter* filter)
{
    int32_t count = 0;
    for (int32_t n = last; n != MNAV_NO_NODE; n = query->nodes[n].parent)
    {
        // A portal's ends are in the order of the polygon walked out of,
        // whose inside lies to the right of each edge: the first end is on
        // the walker's left. An off-mesh link gives its takeoff point, then
        // its landing point; written backward here.
        const mnavSearchNode* node = &query->nodes[n];
        float cost =
            filter != nullptr
                ? filter->costs[navmesh->slots[node->slot].tile->mesh.polygons[node->polygon].area]
                : 0.0f;
        // Two portals a node at most, and room for the end's.
        MNAV_ASSERT(count + 2 < 2 * query->limits.nodes + 1);
        if (node->tag == MNAV_TAG_OFFMESH)
        {
            query->portals[count++] = (mnavPortal){node->b, node->b, -1, cost, 0.0};
            query->portals[count++] = (mnavPortal){node->a, node->a, node->low, cost, 0.0};
            continue;
        }
        query->portals[count++] = (mnavPortal){node->a, node->b, -1, cost, 0.0};
    }
    for (int32_t i = 0; i < count / 2; ++i)
    {
        mnavPortal swap = query->portals[i];
        query->portals[i] = query->portals[count - 1 - i];
        query->portals[count - 1 - i] = swap;
    }
    const mnavSearchNode* node = &query->nodes[last];
    if (node->tag != MNAV_TAG_END)
    {
        MNAV_ASSERT(count < 2 * query->limits.nodes + 1);
        query->portals[count++] = (mnavPortal){node->at, node->at, -1, 0.0f, 0.0};
    }
    return count;
}

// Twice the signed area of triangle abc on the ground: positive when c lies
// to the left of the way from a to b.
static double Area2(mnavPos3 a, mnavPos3 b, mnavPos3 c)
{
    return (b.x - a.x) * (c.z - a.z) - (b.z - a.z) * (c.x - a.x);
}

MNAV_NODISCARD static bool Same(mnavPos3 a, mnavPos3 b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

static double Distance(mnavPos3 a, mnavPos3 b)
{
    double dx = b.x - a.x;
    double dy = b.y - a.y;
    double dz = b.z - a.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

// Where a pull goes: into the context's points from count on, or, when
// measuring, nowhere, only its length summed.
typedef struct Way
{
    mnavQuery* query;
    int32_t count;
    bool measure;
    // Whether a point is written yet: the first is kept as it is, as the
    // start or a landing point; later ones are kept unless they repeat the
    // last.
    bool begun;
    double length;
    mnavPos3 last;
} Way;

static void Emit(Way* w, mnavPos3 p)
{
    if (w->measure)
    {
        w->length += w->begun ? Distance(w->last, p) : 0.0;
    }
    else if (!w->begun)
    {
        // A point a portal at most, and the portals fit their buffer.
        MNAV_ASSERT(w->count < 2 * w->query->limits.nodes + 1);
        w->query->points[w->count++] = p;
    }
    else if (!Same(w->query->points[w->count - 1], p))
    {
        MNAV_ASSERT(w->count < 2 * w->query->limits.nodes + 1);
        w->query->points[w->count++] = p;
    }
    w->begun = true;
    w->last = p;
}

// The funnel: its apex and two sides, each with the portal it came from.
typedef struct Funnel
{
    mnavPos3 apex;
    mnavPos3 left;
    mnavPos3 right;
    int32_t apexAt;
    int32_t leftAt;
    int32_t rightAt;
} Funnel;

// Whether a point lies on a portal, within a millimeter on the ground.
MNAV_NODISCARD static bool OnPortal(mnavPos3 p, const mnavPortal* portal)
{
    double dx = portal->right.x - portal->left.x;
    double dz = portal->right.z - portal->left.z;
    double length2 = dx * dx + dz * dz;
    double t =
        length2 > 0.0 ? ((p.x - portal->left.x) * dx + (p.z - portal->left.z) * dz) / length2 : 0.0;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    double ex = portal->left.x + dx * t - p.x;
    double ez = portal->left.z + dz * t - p.z;
    return ex * ex + ez * ez < 1e-6;
}

// Makes a side's point the funnel's new apex, a corner of the path.
static void Corner(Way* w, Funnel* f, mnavPos3 p, int32_t at)
{
    // A corner lies past the apex, so the scan that restarts from it ends.
    MNAV_ASSERT(at > f->apexAt);
    Emit(w, p);
    *f = (Funnel){p, p, p, at, at, at};
}

// Pulls portals first to last tight, the first and the last each a
// portal of one point: a portal end on or inside a side of the funnel
// narrows it; one on or past the other side makes that side's point a
// corner, and the scan goes on from there. The first point is always
// kept. A portal the apex lies on, as at a seam or a vertex, is crossed
// already and constrains nothing: it is passed over, as Detour passes
// over the first when the start lies on it.
static void Pull(Way* w, const mnavPortal* p, int32_t first, int32_t last)
{
    Emit(w, p[first].left);
    Funnel f = {p[first].left, p[first].left, p[first].right, first, first, first};
    for (int32_t i = first + 1; i <= last; ++i)
    {
        if (OnPortal(f.apex, &p[i]))
        {
            continue;
        }
        if (Area2(f.apex, f.right, p[i].right) >= 0.0)
        {
            if (!Same(f.apex, f.right) && Area2(f.apex, f.left, p[i].right) >= 0.0)
            {
                Corner(w, &f, f.left, f.leftAt);
                i = f.apexAt;
                continue;
            }
            f.right = p[i].right;
            f.rightAt = i;
        }
        if (Area2(f.apex, f.left, p[i].left) <= 0.0)
        {
            if (!Same(f.apex, f.left) && Area2(f.apex, f.right, p[i].left) <= 0.0)
            {
                Corner(w, &f, f.right, f.rightAt);
                i = f.apexAt;
                continue;
            }
            f.left = p[i].left;
            f.leftAt = i;
        }
    }
    Emit(w, p[last].left);
}

// The point a fraction t of the way along a portal from its left end.
static mnavPos3 PinAt(const mnavPortal* portal, double t)
{
    return (mnavPos3){portal->left.x + t * (portal->right.x - portal->left.x),
                      portal->left.y + t * (portal->right.y - portal->left.y),
                      portal->left.z + t * (portal->right.z - portal->left.z)};
}

// The fraction of the way along a portal, on the ground, of the point on
// it nearest p.
static double FractionOf(const mnavPortal* portal, mnavPos3 p)
{
    double dx = portal->right.x - portal->left.x;
    double dz = portal->right.z - portal->left.z;
    double length2 = dx * dx + dz * dz;
    double t =
        length2 > 0.0 ? ((p.x - portal->left.x) * dx + (p.z - portal->left.z) * dz) / length2 : 0.0;
    return t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
}

mnavPos3 mnavCrossing(const mnavPos3* points, int32_t count, const mnavPortal* portal,
                      int32_t* corner)
{
    const double eps = 1e-9;
    double rx = portal->right.x - portal->left.x;
    double rz = portal->right.z - portal->left.z;
    for (int32_t c = *corner; c + 1 < count; ++c)
    {
        mnavPos3 a = points[c];
        mnavPos3 b = points[c + 1];
        double sx = b.x - a.x;
        double sz = b.z - a.z;
        double qx = portal->left.x - a.x;
        double qz = portal->left.z - a.z;
        double denominator = sx * rz - sz * rx;
        double reach = rx * rx + rz * rz;
        if (fabs(denominator) <= eps * (sx * sx + sz * sz + reach))
        {
            // Along the portal's line: crossed where the segment starts,
            // when that is on the portal, within its ends.
            double side = qx * rz - qz * rx;
            double w = reach > 0.0 ? -(qx * rx + qz * rz) / reach : 0.0;
            if (side * side <= 1e-6 * reach && w >= -eps && w <= 1.0 + eps)
            {
                *corner = c;
                return a;
            }
            continue;
        }
        double t = (qx * rz - qz * rx) / denominator;
        double u = (qx * sz - qz * sx) / denominator;
        if (t >= -eps && t <= 1.0 + eps && u >= -eps && u <= 1.0 + eps)
        {
            t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
            *corner = c;
            return (mnavPos3){a.x + t * sx, a.y + t * (b.y - a.y), a.z + t * sz};
        }
    }
    return points[*corner];
}

// What a run from portal from to portal to costs, pulled tight: from the
// stretch's first point or the pin on portal from, to the stretch's last
// point or the pin on portal to, at the cost per meter of portal from.
// Each pin stands in for its portal while the run is pulled, as a portal
// of one point.
static double RunCost(mnavQuery* query, int32_t first, int32_t last, int32_t from, int32_t to,
                      const double* tFrom, const double* tTo)
{
    mnavPortal* p = query->portals;
    mnavPortal keptFrom = p[from];
    mnavPortal keptTo = p[to];
    if (from != first)
    {
        p[from].left = PinAt(&keptFrom, tFrom != nullptr ? *tFrom : keptFrom.pin);
        p[from].right = p[from].left;
    }
    if (to != last)
    {
        p[to].left = PinAt(&keptTo, tTo != nullptr ? *tTo : keptTo.pin);
        p[to].right = p[to].left;
    }
    Way w = {query, 0, true, false, 0.0, p[from].left};
    Pull(&w, p, from, to);
    p[from] = keptFrom;
    p[to] = keptTo;
    return (double)keptFrom.cost * w.length;
}

// The next portal after i up to last where the cost per meter changes, or
// last.
static int32_t NextChange(const mnavPortal* p, int32_t i, int32_t last)
{
    int32_t j = i + 1;
    while (j < last && p[j].cost == p[j - 1].cost)
    {
        ++j;
    }
    return j;
}

// The point between two runs on portal b, from portal a to portal c, that
// costs least with its neighbours kept: the cost of the two runs is convex
// along the portal, and a golden-section search narrows it. The pin moves
// only when the cost falls; returns how far it moved on the ground.
static double Place(mnavQuery* query, int32_t first, int32_t last, int32_t a, int32_t b, int32_t c)
{
    const double r = 0.6180339887498949;
    double kept = RunCost(query, first, last, a, b, nullptr, nullptr) +
                  RunCost(query, first, last, b, c, nullptr, nullptr);
    double lo = 0.0;
    double hi = 1.0;
    double x1 = hi - r * (hi - lo);
    double x2 = lo + r * (hi - lo);
    double f1 = RunCost(query, first, last, a, b, nullptr, &x1) +
                RunCost(query, first, last, b, c, &x1, nullptr);
    double f2 = RunCost(query, first, last, a, b, nullptr, &x2) +
                RunCost(query, first, last, b, c, &x2, nullptr);
    for (int32_t step = 0; step < WEIGH_STEPS; ++step)
    {
        if (f1 <= f2)
        {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - r * (hi - lo);
            f1 = RunCost(query, first, last, a, b, nullptr, &x1) +
                 RunCost(query, first, last, b, c, &x1, nullptr);
        }
        else
        {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + r * (hi - lo);
            f2 = RunCost(query, first, last, a, b, nullptr, &x2) +
                 RunCost(query, first, last, b, c, &x2, nullptr);
        }
    }
    double best = f1 <= f2 ? f1 : f2;
    if (!(best < kept))
    {
        return 0.0;
    }
    mnavPortal* portal = &query->portals[b];
    double moved = fabs((f1 <= f2 ? x1 : x2) - portal->pin) *
                   sqrt((portal->right.x - portal->left.x) * (portal->right.x - portal->left.x) +
                        (portal->right.z - portal->left.z) * (portal->right.z - portal->left.z));
    portal->pin = f1 <= f2 ? x1 : x2;
    return moved;
}

// Pulls a stretch, portals first to last, tight: in one run when its cost
// per meter never changes; otherwise run by run, each pulled tight between
// points on the portals where the cost changes, those points placed where
// the way costs least. They start where the plain pull crosses those
// portals, so the way never costs more than the plain pull's.
static int32_t PullStretch(mnavQuery* query, int32_t first, int32_t last, int32_t count)
{
    mnavPortal* p = query->portals;
    Way w = {query, count, false, false, 0.0, p[first].left};
    Pull(&w, p, first, last);
    if (NextChange(p, first, last) == last)
    {
        return w.count;
    }
    int32_t corner = count;
    for (int32_t b = NextChange(p, first, last); b < last; b = NextChange(p, b, last))
    {
        p[b].pin = FractionOf(&p[b], mnavCrossing(query->points, w.count, &p[b], &corner));
    }
    double moved = WEIGH_SETTLED;
    for (int32_t sweep = 0; sweep < WEIGH_SWEEPS && moved >= WEIGH_SETTLED; ++sweep)
    {
        moved = 0.0;
        int32_t a = first;
        for (int32_t b = NextChange(p, first, last); b < last;)
        {
            int32_t c = NextChange(p, b, last);
            double step = Place(query, first, last, a, b, c);
            moved = step > moved ? step : moved;
            a = b;
            b = c;
        }
    }
    // Each pin stands in for its portal, a portal of one point the path
    // passes through, pulled tight between them.
    for (int32_t b = NextChange(p, first, last); b < last; b = NextChange(p, b, last))
    {
        p[b].left = PinAt(&p[b], p[b].pin);
        p[b].right = p[b].left;
    }
    Way out = {query, count, false, false, 0.0, p[first].left};
    Pull(&out, p, first, last);
    return out.count;
}

// The straight path, stretch by stretch between off-mesh links: each
// stretch ends at a takeoff point, the next begins at its landing point.
int32_t mnavStraighten(mnavQuery* query, const mnavNavmesh* navmesh, int32_t last,
                       const mnavQueryFilter* filter, int32_t* linkCount)
{
    return mnavPullPortals(query, navmesh, Portals(query, navmesh, last, mnavWeighing(filter)),
                           linkCount);
}

int32_t mnavPullPortals(mnavQuery* query, const mnavNavmesh* navmesh, int32_t portals,
                        int32_t* linkCount)
{
    int32_t count = 0;
    int32_t first = 0;
    *linkCount = 0;
    for (int32_t i = 0; i < portals; ++i)
    {
        int32_t crossed = query->portals[i].link;
        if (crossed < 0 && i + 1 < portals)
        {
            continue;
        }
        count = PullStretch(query, first, i, count);
        first = i + 1;
        if (crossed >= 0)
        {
            // An edge link's crossing is reported as the link its id names.
            const mnavOffLink* link = &navmesh->links[navmesh->links[crossed / 2].parent];
            MNAV_ASSERT(*linkCount < query->limits.nodes);
            query->links[(*linkCount)++] =
                (mnavPathLink){{(uint32_t)navmesh->links[crossed / 2].parent + 1, link->generation},
                               link->def.kind,
                               count - 1};
        }
    }
    return count;
}
