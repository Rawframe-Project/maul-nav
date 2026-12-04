# Paths and queries

Queries read a committed navmesh. A query context holds a search's scratch memory, sized by its limits (8,192 nodes and paths up to 1,000 m by default); each thread that queries uses a context of its own, and any number of contexts read one navmesh at once between commits.

```c
mnavQueryDef queryDef = mnavDefaultQueryDef();
mnavQuery* query = NULL;
mnavResult opened = mnavCreateQuery(&queryDef, &query);

mnavNearest a, b;
const mnavVec3 box = {1.0f, 2.0f, 1.0f};      // half extents of the search
mnavResult nearA = mnavNavmesh_FindNearest(navmesh, (mnavPos3){8.0, 0.0, 8.0}, box, NULL, &a);
mnavResult nearB = mnavNavmesh_FindNearest(navmesh, (mnavPos3){8.0, 0.0, 56.0}, box, NULL, &b);
// a.polygon.slot is 0 when no polygon lies in the box

mnavPath path;
mnavResult searched =
    mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, NULL, &path);
// path.end: found, partial (out of nodes or too long), no path, not loaded
// path.points: the straight path; path.polygons: the corridor; path.links
```

- **Ends.** Every search starts and ends on a polygon, so snap both ends with `mnavNavmesh_FindNearest` first. A point found with `incomplete` set may have a nearer polygon on a tile not yet loaded.
- **How a search ended.** `path.end` is `mnav_pathFound`, `mnav_pathOutOfNodes` or `mnav_pathTooLong` (a partial path toward the polygon nearest the end), `mnav_pathNotLoaded` (it ran into a place with no tile) or `mnav_pathNone`. A partial path is a useful start: walk it and search again from its end.
- **Memory.** The polygons, points and links a query returns live in the context until its next query. Copy what must outlive it.
- **Range.** Every point, end, center and radius a navmesh query takes must be finite and within `MNAV_MAX_QUERY_DISTANCE` (1e100 m) of the navmesh's origin on each axis, which keeps every difference and its square a finite double. Past it, the query is refused with `mnav_errorLimit`, and so is a corridor whose position or target lies past it.

## Filters

`mnavQueryFilter`, from `mnavDefaultQueryFilter`, is an agent's capabilities: a cost per meter for each area type, the area types it may enter, and the link kinds it may cross. `NULL` uses every walkable area at cost 1 and every link kind. Keep one filter per kind of agent; it is plain data and can be shared by any number of queries.

`enterCosts` adds a cost paid once whenever a path steps from one area into another, for the area it enters, and never for staying in it: a door that takes time to open, water to wade into. It is 0 by default, up to `MNAV_MAX_ENTER_COST`. The area a path starts in is never paid; an area left and entered again is paid again. The path, grid and graph searches and the flow fields pay it; on a graph, whose start is a point, the first edge pays for its area. `mnavQuery_FindShortestPath` refuses a filter that makes entering an included area cost anything.

`kindCosts` weighs off-mesh links per agent: crossing a link costs the cost its def declares times its kind's factor, 1 by default, from `MNAV_MIN_AREA_COST` to `MNAV_MAX_AREA_COST`. One ladder can cost a slow climber four times what it costs a light one, from the same link, without staging the link again. The path searches, the hierarchy (with the filter it was built with) and the navmesh flow fields weigh links this way; `kinds` still decides whether the agent may cross a kind at all.

## The shortest way

`mnavQuery_FindPath` picks its corridor by costs through points on the polygon edges, each chosen toward the end, then pulls the path tight within it. The path comes out close to the shortest, not always the shortest: on a terrain of hills and boxes less than 1% longer, and on a world of long walls with gaps 4% longer on average and up to 9%. Since the points are chosen toward the end, the way from a to b and the way back may differ in cost. `mnavQuery_FindShortestPath` takes the same arguments and gives the same kind of result, but its path is the shortest the ground allows, and it often costs fewer instructions. It needs every area the filter includes at one cost and none of them costing anything to enter (`mnav_errorInvalid` otherwise), so use it for agents with no area preferences.

The straight path weighs the filter's costs per meter too. Where the corridor passes from one cost to another, the path is pulled tight run by run and crosses into the next run where the way costs least, bending there as light bends between water and air: from a road onto mud it takes the mud on the short side, and out of a dear polygon it starts in, it leaves by the near edge rather than cutting across. It never costs more than the corridor pulled tight by length, and where every area it crosses costs the same per meter it is that path. A filter's `pullByLength` pulls by length alone, as Detour does, so a path may cut across a dear polygon the search chose to walk round.

## Spreading searches over frames

- **Sliced searches.** `mnavQuery_BeginPath`, then `mnavQuery_ContinuePath` with a budget of nodes each frame, then `mnavQuery_FinishPath`. The result is the one `mnavQuery_FindPath` gives, bit for bit, for any budgets. A commit in between leaves the search out of date (`mnav_errorState`); begin it again.
- **Bounded searches.** `mnavQuery_SetSearchLimits` gives a context tighter bounds, at most its limits: fewer nodes and a shorter path length for the path searches that follow (navmesh, exact, reachability, corridor replans, grid, graph and flight), each ending out of nodes or too long as under the context's own limits. A guard that looks only 20 m for the player, or a search cut to a frame's budget, shares one context with the full searches, and nothing is allocated. A sliced search keeps the bounds it began with; a hierarchy's build, updates and paths and link generation keep the full limits. `mnavQuery_GetSearchLimits` reads them back.
- **Long paths.** On a large world a long search needs many nodes. A hierarchy groups tiles into clusters and keeps the costs between their entrances: `mnavCreateHierarchy` and `mnavHierarchy_Build` once, `mnavHierarchy_Update` after commits (it redoes only what an area change touched), and `mnavQuery_FindHierarchicalPath` with a small node budget. The query def's `limits.transitions` must hold the hierarchy's transitions (the build's report counts them). The search only reads the hierarchy, so threads with a query context each share one. Its paths are close to the cheapest, not always the cheapest; on test worlds most come within 2% of the plain search's, and some are shorter.

## Spatial queries

| Question | Function |
|---|---|
| Is the way straight to a point clear? | `mnavQuery_Raycast`, which stops at a wall (with its normal), a place with no tile, or the end. |
| Where does a move along the surface end? | `mnavQuery_MoveAlongSurface`, which slides along the walls it meets. |
| How high is the ground here? | `mnavPolygon_GetHeight`, on a polygon's detail surface. |
| How far is the nearest wall? | `mnavQuery_FindWallDistance`. |
| Which walls are near, for avoidance? | `mnavQuery_FindWalls`, nearest first, into a caller buffer. |
| Which polygons lie in a box? | `mnavNavmesh_FindPolygons`. |
| Where can something spawn? | `mnavNavmesh_FindRandomPoint` over the whole navmesh, `mnavQuery_FindRandomPointAround` within a circle, both from a seed. |
| Can a point be reached at all? | `mnavQuery_CheckReachable`, a path search without the straight path. |

## Grids

For tile maps, `mnavQuery_FindGridPath` searches an `mnavGrid` of area types in a query context, under the same filters. The grid's `moves` choose the neighbors: eight (`mnav_gridMovesEight`, the default when left zeroed), no corner cut past a blocked cell, or four across a side (`mnav_gridMovesFour`) for games with no diagonal movement. On eight neighbors it runs jump point search when every included area costs the same and A* otherwise; on four, A*.

## Graphs

For waypoints, road or rail networks and level graphs of rooms and doors, an `mnavGraph` holds points and edges the host lays out itself, with no navmesh. Make one with the most points and edges it will hold, give it its points and edges with `mnavGraph_Set` as often as they change, and search it with `mnavQuery_FindGraphPath` in a query context, under the same filters. Each edge has an area, whose cost per meter the filter applies and which the filter may leave out, a length that defaults to the distance between its points, and may be one-way. A length below that distance, as of a lift or a teleport, is allowed and the path found stays a cheapest one. The path gives its points by index, its cost and its length, and ends as a navmesh search does: found, or the way to the point nearest the end when the context's search limits (nodes or path length) stop it or no way exists. Any number of contexts may search one graph at once.

## Following a path

A path corridor keeps an agent's path valid as the agent and its target move. It is a plain struct over a polygon buffer the caller owns.

```c
mnavPolygonId buffer[256];
mnavCorridor corridor;
mnavResult reset = mnavResetCorridor(&corridor, buffer, 256, a.polygon, a.point);
mnavResult set = mnavSetCorridor(&corridor, &path);   // mnav_errorCapacity past 256

// Each tick:
mnavCorners corners;
mnavResult cornered = mnavQuery_FindCorridorCorners(query, &corridor, navmesh, &corners);
// head for corners.points[1]
mnavResult moved = mnavQuery_MoveCorridor(query, &corridor, navmesh, wanted, NULL, NULL);
```

- `mnavSteer` turns the corners into the velocity the agent wants: at the def's speed toward the next corner, swinging wide of a turn, slowing near the target, and stopped on arriving or at a link's takeoff (`mnav_steerAtLink`, with the link's index among the corners' links). It keeps no state; feed its velocity to [avoidance](crowds.md) as the agent's preferred one, and limit acceleration in the host.
- `mnavQuery_MoveCorridorTarget` moves the target. To give an agent a new target, find its polygon and load a new path with `mnavSetCorridor`, or move it with `mnavQuery_MoveCorridorTarget`: setting `corridor.target` by hand leaves the corridor's last polygon where it was, and a replan goes there.
- `mnavQuery_ShortcutCorridor` straightens the corridor where a ray toward a point the host picks gets through.
- After a commit, `mnavNavmesh_CheckCorridor` counts the polygons still valid from the start, and `mnavQuery_ReplanCorridor` searches again from where the corridor breaks.
- The corners carry the off-mesh links ahead with their kinds. At a link, play the traversal, move the agent to the landing point, and move the corridor on with `mnavQuery_MoveCorridor`.
- `mnavQuery_FindCorridorAreas` gives the corners with the runs of area along them: where the path enters mud, water or a road, and where it lands from a link, so the agent can change gait or sound there.
- `mnavQuery_FindCorridorCorners` pulls the corridor by length. For an agent whose filter has costs, `mnavQuery_FindCorridorCornersFiltered` with that filter weighs them as the path search did, and gives the straight path `mnavQuery_FindPath` gave for the same corridor; `mnavQuery_FindCorridorAreasFiltered` gives its runs of area.

A buffer too small for a path is refused, never cut: `mnavSetCorridor` returns `mnav_errorCapacity` and leaves the corridor as it was. A path's arrays live in its context's memory until that context's next search; the context's other calls, such as corners, raycasts and moves, leave them whole. Load it before the next search with the same context: a path a later search has replaced is refused with `mnav_errorStale`, and a path whose arrays or counts were changed with `mnav_errorInvalid`.

The library never moves an agent. It returns where to go, and the host applies it.
