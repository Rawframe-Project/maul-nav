# Changelog

All notable changes to this project are recorded here, grouped as
Added, Changed, Fixed, Removed and Security. The project uses
[Semantic Versioning](https://semver.org/). Before 1.0.0, any release
may change the API, the ABI and the tile formats.

## [1.8.1](https://github.com/Rawframe-Project/maul-nav/compare/v1.8.0...v1.8.1) (2026-12-27)

**If you pass the library on, as source or inside a program, pass on two
more license texts beside `LICENSE`:** `LICENSES/Apache-2.0-rvo2.txt` and
`LICENSES/Zlib-recastnavigation.txt`. This goes for every earlier release
too. None of them contains the texts, and the two files of this release
fit them all.

24 source files are altered versions of code from RVO2 and RVO2-3D
(Apache License 2.0) and from Recast and Detour (zlib license). All but
one have been in the library since 0.0.1; `polygon_tree.c` came with
1.6.1. They carried only this library's copyright line, and the README
said that the library uses no outside code. That was false. Both licenses
allow such use and ask for the notices that were missing.

No code changes: every tile, path, corridor, field and velocity is the
same as 1.8.0's, bit for bit, and a program built against 1.8.0 needs no
change.

### Fixed

* Each of the 24 files opens with both copyright lines, both licenses,
  and what is theirs and what is ours. `LICENSES/` holds the two texts,
  with RVO2's authors as its source files name them
  ([#459](https://github.com/Rawframe-Project/maul-nav/issues/459),
  [#458](https://github.com/Rawframe-Project/maul-nav/issues/458)).
* `cmake --install` puts `LICENSE` and both texts in
  `share/licenses/maul-nav/`. It installed no license text before
  ([#459](https://github.com/Rawframe-Project/maul-nav/issues/459)).
* The README says what comes from where, and the
  [overview](https://github.com/Rawframe-Project/maul-nav/blob/v1.8.1/docs/internals/overview.md#where-the-code-comes-from)
  lists the files
  ([#459](https://github.com/Rawframe-Project/maul-nav/issues/459)).

## [1.8.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.7.2...v1.8.0) (2026-12-26)

This release generates links from ledges that end on a tile side, and
makes path searches and corridor corners cheaper. Generated links are
the one change of results: a navmesh whose ground ends exactly on a tile
side may give more of them. Every tile, path, corridor, field and
velocity is the same as 1.7.2's, bit for bit, and tiles and flight tiles
baked by 1.7.2 still load, as do links a host stored. No header type
changes, but a program built against 1.7.2's headers must be rebuilt, as
for any minor release.

Three limits to look at when updating:

- More generated links can fill a buffer that was just large enough, and
  `mnavQuery_GenerateLinks` then returns `mnav_errorCapacity`. Staged,
  they can pass a navmesh's `limits.links` that was just large enough.
- A loaded tile takes 6 more bytes a polygon, counted against the
  navmesh's memory limit.
- A query context takes 4 more bytes a node of its limit, 32 KB at the
  default 8,192 nodes.

On the plaza and the open country of the differential harness, the
search behind a path (`mnavQuery_CheckReachable`) retires 20% and 23%
fewer instructions on x86-64 than in 1.7.2, and the corners of a
corridor 33% and 35% fewer. A whole `mnavQuery_FindPath`, which also
pulls the path tight, retires about 14% fewer on the plaza. On Apple
silicon the search is faster on the open country too, and on the plaza
takes about the time it took.

### Fixed

- The crowd guide, the comment of `mnavSteer` and the `navcrowd` sample
  limit an agent's acceleration on its preferred velocity, before
  avoidance. They limited the velocity avoidance gave, which in a dense
  crossing let agents 0.8 m wide overlap by more than 0.7 m; limited
  before, they stay within 0.15 m. A host that followed the guide should
  move its limit
  ([#456](https://github.com/Rawframe-Project/maul-nav/pull/456)).
- The guides give what was measured: rebuilding a cached tile takes half
  to two thirds of a bake's time, not a third, and fliers among obstacles
  need more search nodes than the default. They also say that the bake
  makes walkable ground inside a closed mesh tall enough to stand in, and
  how to build on Windows
  ([#456](https://github.com/Rawframe-Project/maul-nav/pull/456)).

### Changed

- `mnavQuery_GenerateLinks` samples the parts of a tile side that no
  polygon of the tile across joins. It skipped every edge on a tile
  side, so a ledge whose walkable ground ends exactly there got no jumps
  or drops out, only the ones back. A side with no tile across it still
  gives none, since what lies past it is not known. When a tile comes,
  goes or is replaced, remove the links generated around it and commit
  before generating again
  ([#456](https://github.com/Rawframe-Project/maul-nav/pull/456)).
- `mnavQuery_FindPath`, its sliced form, `mnavQuery_CheckReachable` and
  every search built on them do less work for each node: a tile notes its
  polygons' shared edges and its place when it is staged, and a side edge
  looks its neighbor tile up only when no link leads there
  ([#445](https://github.com/Rawframe-Project/maul-nav/pull/445)); a
  navmesh with no off-mesh links is not searched for them
  ([#447](https://github.com/Rawframe-Project/maul-nav/pull/447)); a
  search takes its nodes out of the context again without finding each
  one, so the next search has nothing to clear
  ([#448](https://github.com/Rawframe-Project/maul-nav/pull/448)); and a
  way to a node already closed is measured only near the length limit,
  which saves time on x86-64 and costs some on Apple silicon
  ([#452](https://github.com/Rawframe-Project/maul-nav/pull/452)).
- `mnavQuery_FindCorridorCorners` finds each portal of the corridor once.
  It used to find every portal twice, to check the corridor and then to
  pull it ([#443](https://github.com/Rawframe-Project/maul-nav/pull/443)).

## [1.7.2](https://github.com/Rawframe-Project/maul-nav/compare/v1.7.1...v1.7.2) (2026-12-05)

This release fixes two more refusals that left state their
documentation says they drop. Every tile, flight tile, graph, path,
corridor, field, velocity and generated link that a call which succeeds
gives is the same as 1.7.1's, bit for bit. Tiles and flight tiles baked
by 1.7.1 still load. No header type changes, so a program built against
1.7.1's headers runs unchanged.

### Fixed

- `mnavHierarchy_Build` and `mnavHierarchy_Update` leave the hierarchy
  with no graph on every failure except a busy refusal, as their
  documentation says. A NULL context or navmesh, and an update given
  another navmesh, used to keep the old graph, and a hierarchical path
  then still searched it. After such a refusal the hierarchy needs a
  build again: an update gives `mnav_errorState`.
  ([#435](https://github.com/Rawframe-Project/maul-nav/pull/435))
- `mnavFlightBaker_BakeTile` drops the tile the baker held on every bake
  except a busy refusal, a NULL input included. A bake refused for a NULL
  input used to keep the last tile, and `mnavFlightBaker_CopyTile` still
  copied it rather than give `mnav_errorState`.
  ([#438](https://github.com/Rawframe-Project/maul-nav/pull/438))

## [1.7.1](https://github.com/Rawframe-Project/maul-nav/compare/v1.7.0...v1.7.1) (2026-12-05)

This release fixes refusals that did not follow their documentation:
the order of checks, which outputs a failure leaves, and what a failed
cached bake leaves in the tile cache. Every tile, path, corridor, field,
velocity and generated link a call that succeeds gives is the same as
1.7.0's, bit for bit, and tiles baked by 1.7.0 still load. No header
type changes, so a program built against 1.7.0's headers runs unchanged.

### Fixed

- `mnavGraph_Set` refuses more points or edges than the graph's limits
  with `mnav_errorCapacity` before it reads either array, as its
  documentation now says. It used to check every point and edge first,
  so the same call could give `mnav_errorInvalid` or `mnav_errorLimit`.
  ([#422](https://github.com/Rawframe-Project/maul-nav/pull/422))
- A cached bake that fails leaves nothing cached for the tile, whether
  the failure is a NULL argument or anything else. Only a busy refusal
  keeps the cache as it was. A NULL input or a NULL baker used to keep
  the tile's old entry, so the tile still rebuilt from it, while any
  other failure dropped the entry. With no baker and no input, the call
  now counts its misuse on the cache.
  ([#429](https://github.com/Rawframe-Project/maul-nav/pull/429))
- `mnavNavmesh_StageTile` refuses NULL bytes with `mnav_errorInvalid`,
  one misuse counted, before it allocates. When the navmesh's allocator
  failed or its memory was full, it gave `mnav_errorCapacity` and counted
  nothing. `mnavFlightVolume_StageTile` already did this.
  ([#431](https://github.com/Rawframe-Project/maul-nav/pull/431))
- `mnavQuery_GenerateLinks` zeroes the links buffer when it refuses a def
  value or a filter cost past its bound. It used to keep an earlier
  call's links there. A generation that stops at a bound still keeps the
  links it found, as before.
  ([#433](https://github.com/Rawframe-Project/maul-nav/pull/433))

## [1.7.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.6.1...v1.7.0) (2026-12-04)

This release adds what the engine's navigation reaches first: link costs
per agent and bounds per search, and fixes grid paths that end short of
their goal. Until a filter sets link factors or a context sets search
bounds, every navmesh path, corridor, field and tile is the same as
1.6.1's, bit for bit; a grid path under jump point search that does not
reach its end now ends at the cell nearest the end, as documented,
rather than at the nearest jump point, which was the start alone when
the search was walled off before any. Tiles baked by 1.6.1 still load.
The query filter grows by one field, so a program built against 1.6.1's
headers must be rebuilt, as for any minor release.

### Added

- `mnavQueryFilter.kindCosts` weighs off-mesh links per agent: crossing
  a link costs the cost its def declares times its kind's factor, 1 by
  default, from `MNAV_MIN_AREA_COST` to `MNAV_MAX_AREA_COST`. One ladder
  can cost a slow climber four times what it costs a light one, from
  the same link. The path searches, the exact shortest path, the
  hierarchy (with the filter it was built with) and the navmesh flow
  fields weigh links this way, and the heuristic takes the factor in,
  so a factor below 1 keeps the searches exact. Every call that takes a
  filter refuses a NaN factor with `mnav_errorInvalid` and one out of
  range with `mnav_errorLimit`.
  ([#415](https://github.com/Rawframe-Project/maul-nav/pull/415))
- `mnavQuery_SetSearchLimits` gives a query context tighter bounds,
  within the limits it was made with: fewer nodes and a shorter path
  length for the path searches a host calls (navmesh, exact,
  reachability, corridor replans, grid, graph and flight), each ending
  out of nodes or too long as under the context's own limits. A guard
  that looks only 20 m for the player shares one context with the full
  searches, and nothing is allocated. A sliced search keeps the bounds
  it began with; a hierarchy's build, updates and paths and link
  generation keep the full limits. `mnavQuery_GetSearchLimits` reads
  them back.
  ([#416](https://github.com/Rawframe-Project/maul-nav/pull/416))

### Fixed

- A grid path under jump point search (8 moves, every included area at
  one cost, no entering costs) that ends short of its end, with no path,
  out of nodes or too long, now runs to the cell nearest the end, as
  `mnavQuery_FindGridPath` documents and as A* already did. Before, a
  search walled off before any jump point returned the start alone.
  Partial grid paths under jump point search change; found paths do not.
  ([#414](https://github.com/Rawframe-Project/maul-nav/pull/414))

### Changed

- The bake's region, contour and erosion passes walk columns row by row
  instead of recovering each column's place by division, and the height
  patch's flood queues columns by place. Every tile's bytes are the
  same. On the world scene erosion takes about 30% less time and
  regions about 20% less, and the whole bake went from 1.10 to 1.30
  times Recast's time to 0.94 to 1.14 times in the same runs.
  ([#409](https://github.com/Rawframe-Project/maul-nav/pull/409))

## [1.6.1](https://github.com/Rawframe-Project/maul-nav/compare/v1.6.0...v1.6.1) (2026-11-29)

This release makes path searches and nearest-point queries faster.
Every node, corridor, cost, path and nearest point is the same as
1.6.0's, bit for bit.

### Changed

- `mnavNavmesh_FindNearest` walks a tree of each tile's polygon bounds
  instead of scanning every polygon in its box and working out each
  one's bounds on every call. On the differential's scenes it takes
  0.18 to 0.22 us per pair of calls where it took 0.33 to 0.49 us, and
  0.95 to 1.11 times Detour's instructions where it took 1.16 to 2.39
  times. The tree is made when a tile is staged and freed with it:
  2n - 1 nodes of 16 bytes for a tile of n polygons, from the navmesh's
  memory, so staging a tile can now also fail for memory there. The
  tile format does not change.
  ([#408](https://github.com/Rawframe-Project/maul-nav/pull/408))
- A path search that ended (`mnavQuery_FindPath`,
  `mnavQuery_FinishPath`, `mnavQuery_CheckReachable`) takes its nodes
  out of the context's node table again, so the next search no longer
  clears the whole table first; a search too large for that to pay
  leaves the table to be cleared as before. The search's heuristic also
  looks only at the off-mesh link kinds that have an attached link.
  Between random points of the world's stored tiles, with no filter,
  `mnavQuery_CheckReachable` takes 0.54 us where it took 0.91 us, and
  `mnavQuery_FindPath` 0.64 us where it took 1.01 us.
  ([#406](https://github.com/Rawframe-Project/maul-nav/pull/406))

## [1.6.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.5.0...v1.6.0) (2026-11-29)

This release makes straight paths weigh the filter's area costs, and
makes the queries that take a filter cheaper. Under a filter whose
included areas all cost the same per meter, and with no filter, every
path, corner, field and tile is the same as 1.5.0's, bit for bit; where
a corridor crosses areas of different costs per meter, its straight
path changes, as described below. Tiles baked by 1.5.0 still load. The
query filter grows by one field, so a program built against 1.5.0's
headers must be rebuilt, as for any minor release.

### Added

- Straight paths weigh the filter's cost per meter of each area. Where
  a corridor passes from one cost to another, the straight path is
  pulled tight run by run and crosses into the next run where the way
  costs least, so that it never costs more than the corridor pulled
  tight by length; under one cost it is that path. Before, the path
  could cut across a dear polygon the search had chosen to walk round,
  and cost up to 1.6 times what Detour's did on the differential's
  scenes; now none costs more than Detour's.
  `mnavQueryFilter.pullByLength`, false by default, pulls by length
  alone, as Detour does. `mnavQuery_FindCorridorCornersFiltered` and
  `mnavQuery_FindCorridorAreasFiltered` take a filter and give the
  straight path `mnavQuery_FindPath` gave for the same corridor;
  `mnavQuery_FindCorridorCorners` and `mnavQuery_FindCorridorAreas`
  pull by length, as before. `mnavPath.length`'s promise that the
  straight path is never longer than the way searched now holds only
  where every area the corridor crosses costs the same per meter, or
  under `pullByLength`; with costs, the straight path never costs more
  than the corridor pulled tight by length.
  ([#398](https://github.com/Rawframe-Project/maul-nav/pull/398))

### Changed

- Checking a query filter takes one pass with no branch per area, and
  falls back to finding which status to give only when a value is
  wrong; the same filters pass and the same statuses refuse the rest.
  A raycast with a filter retires 25% to 44% fewer instructions, a
  path 11% to 15% fewer.
  ([#405](https://github.com/Rawframe-Project/maul-nav/pull/405))
- Paths under one cost per meter pay almost nothing for the weighing:
  the funnel that writes them is the one before it, and a path with no
  filter reads no area's cost.
  ([#400](https://github.com/Rawframe-Project/maul-nav/pull/400))

## [1.5.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.4.0...v1.5.0) (2026-11-28)

This release adds a filter cost paid once on entering an area. With
every such cost at its default of 0, every path, field and tile is the
same as 1.4.0's, bit for bit. Tiles baked by 1.4.0 still load.

### Added

- `mnavQueryFilter.enterCosts`: a cost per area type, 0 by default and
  up to the new `MNAV_MAX_ENTER_COST`, paid once whenever a way steps
  from one area into another, for the area it enters, and never for
  staying in it: a door to open, water to wade into. The area a path
  starts in is never paid; on a graph, whose start is a point, the
  first edge pays for its area. The path searches (sliced searches,
  reachability, corridor replans, link generation and hierarchical
  paths with them), grid and graph paths and both kinds of flow field
  pay it. Grid paths run A* instead of jump point search while an
  included area has one, and `mnavQuery_FindShortestPath` refuses such
  a filter with `mnav_errorInvalid`, as it does areas of different
  costs. Every call that takes a filter refuses a NaN entering cost
  with `mnav_errorInvalid`, and one below 0 or past the bound, an
  infinity included, with `mnav_errorLimit`.
  ([#391](https://github.com/Rawframe-Project/maul-nav/pull/391))

## [1.4.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.3.0...v1.4.0) (2026-11-28)

This release adds paths over a graph the host lays out itself, with no
navmesh, and lets grid paths and grid flow fields move on four
neighbours. Nothing else changes: a grid left at its default still
moves on eight, and every path, field and tile is the same as 1.3.0's.
Tiles baked by 1.3.0 still load.

### Added

- Graphs (`maul-nav/graph.h`): waypoints, a road or rail network or a
  level graph of rooms and doors, searched with no navmesh. An
  `mnavGraph`, made by `mnavCreateGraph` from `mnavDefaultGraphDef`
  with its memory for up to `limits.points` points and `limits.edges`
  edges (`MNAV_MAX_GRAPH_POINTS`, `MNAV_MAX_GRAPH_EDGES`), takes its
  points and edges from `mnavGraph_Set`, which checks them whole and
  leaves the graph as it was when it refuses them. An edge
  (`mnavGraphEdge`) joins two points, one way or both, with an area and
  a length that defaults to the distance between its points and may be
  shorter, as of a lift. `mnavQuery_FindGraphPath` finds the cheapest
  path under a query filter with A* in a query context: ties go to the
  node made first and each point's edges are tried in the order given,
  so the same graph gives the same path everywhere. It keeps the
  context's node limit and path length and ends as
  `mnavQuery_FindPath` does. Any number of contexts may search one
  graph at once.
  ([#388](https://github.com/Rawframe-Project/maul-nav/pull/388))
- `mnavGrid.moves` (`mnavGridMoves`): `mnav_gridMovesEight`, the value
  of a zeroed field and the behavior of every earlier release, or
  `mnav_gridMovesFour`, steps across a side only. Any other value is
  refused with `mnav_errorInvalid`. On four neighbours
  `mnavQuery_FindGridPath` runs A* with the Manhattan distance; jump
  point search stays for eight. Grid flow fields build and repair on
  the grid's moves, and `mnavGridFlow_Continue` and
  `mnavGridFlow_Update` refuse a grid of other moves than the work
  began on. A host that initializes `mnavGrid` positionally still
  builds and moves on eight neighbours, though `-Wextra` warns of the
  missing field.
  ([#387](https://github.com/Rawframe-Project/maul-nav/pull/387))

## [1.3.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.2.0...v1.3.0) (2026-11-27)

This release makes `mnavQuery_FindPath` find paths much closer to the
shortest, and fixes the bake's wall split for very long
`maxEdgeLength` values. Paths, corridors and path costs change, and
every baked tile's bytes and fingerprint change with the new bake
generation, so a host that keeps tiles by their fingerprint rebakes
them. Tiles baked by 1.2.0 still load.

### Changed

- `mnavQuery_FindPath`, the sliced path search and the corridor's
  replanning stand each search node where the shortest way from the
  node before it toward the end crosses the portal, instead of at the
  portal's midpoint. The corridor they choose is much closer to the
  one the shortest way crosses: on the benchmark's terrain, straight
  paths were up to 17.6% longer than `mnavQuery_FindShortestPath`'s
  and are now within 0.8% (0.02% on average), and on the Recast
  differential's scenes no path is longer than Detour's by more than
  5% of the longer path or 0.25 m, whichever is more, where 16 of 800
  were. Searches also reach the end with fewer
  nodes: the benchmark runs about 2.6 times as many path queries a
  second. Paths,
  corridors and `mnavPath.cost` change; the cost is now the cost
  through the points where the way crossed the corridor's edges, and
  may differ between a to b and b to a. A path that stops short of
  its end ends at the search's point on the last portal crossed, no
  longer at that portal's midpoint. `mnavQuery_FindHierarchicalPath`
  may now return a shorter path than `FindPath` for the same ends,
  since neither is exact. Tile bytes, flow fields, avoidance and
  `mnavQuery_FindShortestPath` do not change.
  ([#375](https://github.com/Rawframe-Project/maul-nav/pull/375))
- `MNAV_BAKE_GENERATOR` rises from 6 to 7, so every baked tile's
  generation and fingerprint change, and a host that skips rebaking
  tiles whose fingerprint has not changed rebakes them once. Beyond
  the generation, tile bytes change only for a def whose
  `maxEdgeLength` is 46,341 cells or more (see Fixed). Flight tiles do
  not change.
  ([#380](https://github.com/Rawframe-Project/maul-nav/pull/380))
- The paths guide (`docs/user/paths.md`) says how close `FindPath`
  comes to the shortest path.

### Fixed

- A `maxEdgeLength` of 46,341 cells or more (11,585.25 m or more at the
  default 0.25 m cells), which the def accepts up to 2^30 cells,
  overflowed the bake's wall split. With such a limit, a value a host
  may pass to mean "no limit", the bake could split every wall as if
  the limit were one cell. Such a limit now splits no wall shorter
  than it, as a limit is meant to.
  ([#380](https://github.com/Rawframe-Project/maul-nav/pull/380))

## [1.2.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.1.3...v1.2.0) (2026-11-05)

This release makes `mnavQuery_GenerateLinks` find jumps across gaps on
a navmesh baked with an agent radius of 0. Links change only on such a
navmesh; at any radius above 0 they are the same.

### Changed

- `mnavQuery_GenerateLinks` lands neither a drop nor a jump on the
  polygon it starts from. On a navmesh baked with an agent radius of 0,
  which `mnavAgentProfile` allows, the jump search's first landing box
  lay on the edge itself, where only the takeoff's polygon is, so the
  search stopped there and never reached the far side of a gap: with
  `detour` on, the link was dropped, and with `detour` 0 it was kept as
  a jump of two cells onto the polygon it starts from. On the trench of
  the link generation tests (a 1.2 m gap), baked with radius 0, there
  were no jumps across the gap, or 105 jumps onto the slab they start
  from with `detour` 0; there are now 16 jumps across and 18 back. At
  any radius above 0, the links are the same as 1.1.3's.
  ([#365](https://github.com/Rawframe-Project/maul-nav/pull/365))

## [1.1.3](https://github.com/Rawframe-Project/maul-nav/compare/v1.1.2...v1.1.3) (2026-11-05)

This release gives the navmesh queries a range: a point, end, center or
radius more than `MNAV_MAX_QUERY_DISTANCE` (1e100 m) from the navmesh's
origin is now refused with `mnav_errorLimit`. Such input used to give
wrong results. Results within the range do not change.

### Fixed

- The navmesh queries took any finite point, end, center or radius,
  and far from the navmesh their arithmetic overflowed:
  `mnavQuery_MoveAlongSurface` toward an end near ±1e308 reported
  `mnav_moveReached` at the end itself, off the navmesh;
  `mnavQuery_FindWallDistance` and `mnavQuery_FindWalls` found no wall
  from a center 1e154 m away with a radius that covers every wall; and
  `mnavQuery_FindRandomPointAround` from a center 1e155 m or more away
  returned the center itself, off the navmesh. The queries now have a
  range, as the bake has an extent. `MNAV_MAX_QUERY_DISTANCE`, 1e100 m,
  is how far a query's points, ends, centers and radii may reach from
  the navmesh's origin (its bake def's origin) on each axis; within it,
  no query's arithmetic overflows. Every navmesh query that takes a
  point, end, center or radius refuses one past it with
  `mnav_errorLimit`, after its checks for NULL and non-finite input, and
  every corridor call that takes the navmesh refuses a corridor whose
  position or target lies past it. The end of `mnavQuery_Raycast` and
  `mnavQuery_MoveAlongSurface` is measured by its x and z.
  ([#359](https://github.com/Rawframe-Project/maul-nav/pull/359))

## [1.1.2](https://github.com/Rawframe-Project/maul-nav/compare/v1.1.1...v1.1.2) (2026-11-05)

This release stops `mnavQuery_FindShortestPath` from opening nodes past
its path length toward an end far away. No result changes for a caller
that keeps the contract.

### Changed

- `mnavSetCorridor`'s documented failures no longer list a path whose
  first or last point is not finite. A path's points lie in its
  context's memory, and only the context's searches write them, so a
  path handed back as the contract allows never has one. A path whose
  points are an array of the caller's own is still refused with
  `mnav_errorInvalid`. No result changes for a caller that keeps the
  contract.
  ([#350](https://github.com/Rawframe-Project/maul-nav/pull/350))

### Fixed

- `mnavQueryLimits.pathLength` promises that no node is opened whose way
  from the start and on to the end is longer, but
  `mnavQuery_FindShortestPath` opened such nodes toward a finite end
  past about 1e308 m. Its estimate of the way through an interval
  overflowed to NaN there, and a NaN estimate passed the length test.
  The estimate is now infinite for a root or end more than about 1e154 m
  from the interval's end. That is past `MNAV_MAX_PATH_LENGTH`, which
  caps every search's length, so no node within a limit is turned away.
  No result changes: the path given was already right.
  ([#354](https://github.com/Rawframe-Project/maul-nav/pull/354))

## [1.1.1](https://github.com/Rawframe-Project/maul-nav/compare/v1.1.0...v1.1.1) (2026-11-05)

This release makes `MNAV_NODISCARD` the `[[nodiscard]]` attribute in
GCC 14's C23 mode, so that a C program built with GCC 14 is warned
when it drops a status the library returns.

### Fixed

- `MNAV_NODISCARD` is meant to make every function that returns a
  status warn when its result is dropped. In C, it expanded to
  `[[nodiscard]]` only when `__STDC_VERSION__` was at least `202311L`.
  GCC 14 has the attribute in its C23 mode but reports
  `__STDC_VERSION__` as `202000L` there, so under GCC the macro was
  empty, and a program built with GCC 14 could drop any status from
  the library without a warning. Clang 20 reports `202311L`. In C,
  the macro is now the attribute in any dialect after C17 whose
  compiler defines `__has_c_attribute` and reports `nodiscard`. C17
  and older dialects keep the empty expansion, and C++ is unchanged.
  ([#346](https://github.com/Rawframe-Project/maul-nav/pull/346))

## [1.1.0](https://github.com/Rawframe-Project/maul-nav/compare/v1.0.1...v1.1.0) (2026-11-04)

This release changes which walls the wall queries report on a navmesh
with floors over each other, and makes a query context keep the last
path a search gave, so that `mnavSetCorridor` checks a path against it.
A query context holds 76 bytes more per node. Wall distances and lists
change only where a wall of another floor was reported, and steering
changes only where a corner lies past 2^500 of the origin.

### Added

- `mnavPath` gains two fields at its end, which the search that gives
  the path sets: `query`, the context that keeps it, and `generation`,
  which of that context's paths it is.
  ([#334](https://github.com/Rawframe-Project/maul-nav/pull/334))

### Changed

- `mnavQuery_FindWallDistance` and `mnavQuery_FindWalls` count a wall
  only on the center's floor. They no longer report a wall whose
  nearest point is more than the agent's step height below, or more
  than the agent's height above, the center's height on its polygon,
  for the agent the navmesh's tiles are baked for. There is no new
  setting, and a center off its polygon is taken at its own height.
  Both calls keep the whole radius and one search, so
  `mnavQuery_FindWalls` still lists every wall it counts, nearest
  first, and its first is `mnavQuery_FindWallDistance`'s. On a two-floor
  building, a point on the ground under the upper floor's edge was
  given that edge, 0.60 m away on the ground and 3 m overhead, where
  its nearest ground wall is 1.38 m away; it now gets the ground wall.
  ([#340](https://github.com/Rawframe-Project/maul-nav/pull/340))
- A query context holds 76 bytes more per node of `limits.nodes`, plus
  24 bytes, for the kept path's arrays: about 23% more than the 332
  bytes per node it held, 623 KB more at the default 8192 nodes. Hosts
  that size their contexts by memory should allow for it.
  ([#334](https://github.com/Rawframe-Project/maul-nav/pull/334))
- The headers of `mnavDebugPath`, `mnavDebugFlightPath` and `mnavSteer`
  say the value they take may be the caller's own: its arrays are the
  caller's memory, read only within the counts given, every point
  checked; `mnavSteer` compares a link's `point` and never follows it.
  ([#335](https://github.com/Rawframe-Project/maul-nav/pull/335))

### Fixed

- `mnavSetCorridor` trusted the pointers and counts of a path handed
  back to it. A count copied from a longer path read past the
  context's buffer: a path from a context of 4 nodes given the polygon
  count of a 10-polygon path read 120 bytes past it. A path's arrays
  also did not last until the context's next search as documented:
  `mnavQuery_FindCorridorCorners` and `mnavQuery_FindCorridorAreas`
  wrote their corners over a path's points and links, and
  `mnavQuery_Raycast` and `mnavQuery_MoveAlongSurface` their polygons
  over its corridor, so a path loaded after a raycast with the same
  context gave `mnav_success` with the ray's polygons, and a flight
  path's points changed when the same context then found a corridor's
  corners. A query context now keeps the last path a search gave in
  arrays only a search writes, and `mnavSetCorridor` checks the path
  against its context before reading any array: `mnav_errorStale` when
  a later search of the context has replaced it, and
  `mnav_errorInvalid` for a path with no context, arrays other than the
  ones the context keeps, or more polygons, points or links than it
  kept. The corridor is unchanged on any failure.
  ([#334](https://github.com/Rawframe-Project/maul-nav/pull/334))
- `mnavDebugPath` and `mnavDebugFlightPath` are documented to refuse a
  path with no points with `mnav_errorInvalid`, but a path whose
  `pointCount` was 0 drew nothing and returned `mnav_success`. They
  now refuse a path with fewer than one point, and with no array.
  ([#335](https://github.com/Rawframe-Project/maul-nav/pull/335))
- `mnavSteer` accepts any finite corner, but the ground distance
  between two finite corners could overflow: with corners
  `(-1e308, 0, 0)` then `(1e308, 0, 0)` it returned `mnav_steerMoving`
  with a velocity whose x was NaN, and with corners around 1e200 a zero
  velocity, still reported as moving. Each pair of corners is now
  measured on its own, a far pair by half its difference scaled by a
  power of two, so no two finite corners overflow. Every result where
  all corners lie within 2^500 of the origin is bit for bit unchanged.
  Distances between near corners no longer depend on a far corner
  elsewhere in the list. Anticipating a turn toward a corner past about
  1e154 m, where the turn was lost to the overflow, now swings wide as
  it does for the same turn nearer.
  ([#337](https://github.com/Rawframe-Project/maul-nav/pull/337))

## [1.0.1](https://github.com/Rawframe-Project/maul-nav/compare/v1.0.0...v1.0.1) (2026-11-03)

This release fixes the corridor of a shortest path that ran straight
through a corner where polygons meet. Only such a path's polygons
change; its points, cost and length do not, and no other result
changes.

### Changed

- The doc comments of `mnavAvoidance_Avoid` and
  `mnavAvoidance_Avoid3D` state the fixed exit of an agent exactly on
  an obstacle's center: along -Y (ground -Z) on a circle's center, and
  along -Z on a sphere's. No velocities change.
  ([#306](https://github.com/Rawframe-Project/maul-nav/pull/306))

### Fixed

- `mnavPath` promises its polygons as "The polygons from the start
  polygon on, each visit once", but `mnavQuery_FindShortestPath`
  could give a corridor that circled a corner before going on. On a
  flat floor of the default def over four tiles, the way from
  (28.8, 30.4) to (35.2, 33.6) through the corner (32, 32) had the
  right points and length but listed 7 polygons, where
  `mnavQuery_FindPath` gives 3. Rounding made the way that turns at
  the corner a little cheaper than the straight one, and that way
  reaches the end polygon again only by going round the corner. The
  corridor now cuts a polygon visited again back to its first visit,
  but never across an off-mesh link's landing, since a link may
  genuinely land back in a polygon it left. Only such paths change:
  their corridors drop the loop, and their points, cost and length
  stay as they were.
  ([#308](https://github.com/Rawframe-Project/maul-nav/pull/308))

## [1.0.0](https://github.com/Rawframe-Project/maul-nav/compare/v0.8.6...v1.0.0) (2026-11-03)

This release settles the API: from 1.0.0 there is no 2.0.0. Tile
format 4 and flight tile format 3 keep their version, and a later
1.z library reads every tile a 1.y wrote. No code, tile bytes,
fingerprints or results change from 0.8.6.

### Changed

- From 1.0.0, `MNAV_ABI_VERSION` encodes the major and minor version,
  and the shared library's SOVERSION is major.minor instead of the
  whole version. The CMake package accepts any later 1.z of the same
  major version (`SameMajorVersion`).
  ([#301](https://github.com/Rawframe-Project/maul-nav/pull/301))
- The tile and flight tile formats keep their version. New data is a
  new field with a new tag, never required, and a reader gives an
  absent field its default, so a later 1.z library reads every tile a
  1.y wrote. A tag the reader does not know is refused with
  `mnav_errorVersion`, and a field whose meaning changes gets a new
  tag.
  ([#301](https://github.com/Rawframe-Project/maul-nav/pull/301))
- The troubleshooting page's `mnav_errorVersion` row covers a tile
  carrying a field that a later 1.y release added.
  ([#301](https://github.com/Rawframe-Project/maul-nav/pull/301))

## [0.8.6](https://github.com/Rawframe-Project/maul-nav/compare/v0.8.5...v0.8.6) (2026-11-03)

This release fixes what an audit of the debug draws found: a path with
a point that is not finite was drawn instead of refused. No results
change.

### Fixed

- `mnavDebugPath` and `mnavDebugFlightPath` checked a path's count and
  its `points` pointer, but not the points themselves. A path with a
  point that has a NaN or an infinity was drawn, and the call returned
  `mnav_success` with NaN and infinite vertices in the buffer. Such a
  path is now refused with `mnav_errorInvalid` before anything is
  written, so the buffer is left as it was. Paths with finite points
  draw as before.
  ([#294](https://github.com/Rawframe-Project/maul-nav/pull/294))

## [0.8.5](https://github.com/Rawframe-Project/maul-nav/compare/v0.8.4...v0.8.5) (2026-11-03)

This release fixes what an audit of the corridor code found: a path
with NULL arrays crashed `mnavSetCorridor`, and corridors with a
position or target that is not finite were used instead of refused.
No results change.

### Fixed

- `mnavSetCorridor` checked that a path has a polygon and a point,
  but never checked its `polygons` and `points` pointers or the points
  it copies. A path with a count of 1 or more and a NULL `polygons` or
  `points` crashed it. A path whose first or last point has a NaN was
  loaded with `mnav_success`, leaving the corridor's position or
  target NaN. Such a path is now refused with `mnav_errorInvalid`
  before the corridor is touched. Paths from `mnavQuery_FindPath` and
  `mnavQuery_FinishPath` load as before.
  ([#290](https://github.com/Rawframe-Project/maul-nav/pull/290))
- No corridor call checked a corridor's `position` and `target`. With
  a NaN position or target, `mnavQuery_FindCorridorCorners` and
  `mnavQuery_FindCorridorAreas` returned `mnav_success` with a NaN
  corner and a NaN area run, and some moves and shortcuts succeeded and
  kept the NaN. A well-formed corridor now has a finite position and
  target, so every call that checks for a well-formed corridor refuses
  one whose position or target is not finite with `mnav_errorInvalid`.
  `mnavSetCorridor` replaces both ends, so it does not check them.
  ([#291](https://github.com/Rawframe-Project/maul-nav/pull/291))

## [0.8.4](https://github.com/Rawframe-Project/maul-nav/compare/v0.8.3...v0.8.4) (2026-11-02)

This release fixes what a coverage pass found: a query context made
with an allocator that sets only one of its two functions released
memory to the wrong allocator. Paths, tiles and their formats are
unchanged.

### Fixed

- `mnavCreateQuery` took a def whose allocator sets only `alloc` or
  only `free`, which every other creation refuses. The context then
  gave blocks from the host's `alloc` to the C library's `free`, or
  blocks from `malloc` to the host's `free`, which corrupts the host's
  heap. Such a def is now refused with `mnav_errorInvalid` before
  anything is allocated. A def with both functions or neither works
  as before.
  ([#283](https://github.com/Rawframe-Project/maul-nav/pull/283))

## [0.8.3](https://github.com/Rawframe-Project/maul-nav/compare/v0.8.2...v0.8.3) (2026-11-02)

This release fixes what an audit of the steering code found: corners
with a link count below 0 were steered instead of refused. Paths,
velocities, tiles and their formats are unchanged.

### Fixed

- `mnavSteer` refused corners with no points, or with links counted
  but no `links` pointer, but steered corners whose `linkCount` is
  below 0 as if they had no links and returned `mnav_success`. Such
  corners are now refused with `mnav_errorInvalid`, and `steeringOut`
  is left as it was, as for its other refusals.
  ([#277](https://github.com/Rawframe-Project/maul-nav/pull/277))

## [0.8.2](https://github.com/Rawframe-Project/maul-nav/compare/v0.8.1...v0.8.2) (2026-11-02)

This release fixes what an audit of the flow fields found: a repair
given two very long lists skipped its check that their cells lie in
the grid. Paths, flow fields, tiles and their formats are unchanged.

### Fixed

- `mnavGridFlow_Update` checked its goals and changed cells in one
  loop bounded by `goalCount + changedCount`, a sum taken in 32 bits.
  When the two counts summed past `INT32_MAX`, a sanitizer build
  trapped on the overflow and a Release build checked no cell, so a
  cell outside the grid was accepted instead of refused with
  `mnav_errorInvalid` as `flow.h` promises. Each list is now checked
  by its own count. Counts whose sum fits behave as before.
  ([#274](https://github.com/Rawframe-Project/maul-nav/pull/274))

## [0.8.1](https://github.com/Rawframe-Project/maul-nav/compare/v0.8.0...v0.8.1) (2026-11-02)

This release fixes what an audit of the corridor calls found: a
replan took a broken search box whenever it did not need the box.
Paths, tiles and their formats are unchanged.

### Fixed

- `mnavQuery_ReplanCorridor` checked its `halfExtents` box only when an
  end's polygon was no longer current and had to be found again, so
  while both ends were current a box with a half size below 0, a NaN
  or an infinity was accepted, and refused only once a commit replaced
  the tile under an end. The box is now checked on every call, as
  `mnavNavmesh_FindNearest` checks it, and a bad one is refused with
  `mnav_errorInvalid`, the corridor left as it was.
  ([#269](https://github.com/Rawframe-Project/maul-nav/pull/269))

## [0.8.0](https://github.com/Rawframe-Project/maul-nav/compare/v0.7.0...v0.8.0) (2026-11-02)

This release fixes what an audit of the detail mesh and of the flight
tile loader found. A polygon edge took at most 20 height samples, and
a slanted edge's samples could snap to a gap wider than
`detailSampleDistance`, so long edges and tile sides were sampled more
widely than asked, silently. Now an edge takes up to 41 samples and a
segment more where snapping leaves a gap, and every edge still sampled
more widely is counted in the bake report. The flight loader refuses a
tile at a place no bake writes.

The tile format rises to 4, so tiles baked by 0.7.0 are refused with
`mnav_errorVersion` and must be rebaked. The bake generation rises to
6. Polygons and their links are unchanged, so paths cross the same
polygons; heights read from the detail surface change along edges that
now carry more samples. Tiles grow by about 4% at the default def, and
more with a small `detailSampleDistance` and a `detailMaxError` near 0.
Flight tiles and their format are unchanged.

### Fixed

- **Breaking:** an edge's detail samples were capped at 20, because
  DPRT stored a polygon's detail triangle count in one byte, and the
  samples snapped to whole sixteenths of a cell could leave a gap
  wider than `detailSampleDistance`. `maxEdgeLength` cuts walls but
  not edges between polygons or along a tile side, so even the default
  def sampled a tile side of 128 cells more widely than asked. DPRT
  now stores the triangle count in 2 bytes, so a polygon's detail
  holds up to 255 vertices (`MNAV_MAX_DETAIL_VERTICES`) and an edge up
  to 41 samples (`MNAV_MAX_DETAIL_EDGE_SAMPLES`), and an edge takes a
  segment more while its widest snapped gap passes the distance.
  `MNAV_TILE_FORMAT` is 4 and `MNAV_BAKE_GENERATOR` is 6.
  ([#261](https://github.com/Rawframe-Project/maul-nav/pull/261))
- **Breaking:** an edge sampled more widely than `detailSampleDistance`
  went unreported. `mnavBakeReport.coarseEdgeCount` now counts each
  such edge once, before `regionsDropped`, which changes the struct's
  layout. `bake.h` names the detail caps, and `detailSampleDistance`
  says what an edge takes and what is counted.
  ([#259](https://github.com/Rawframe-Project/maul-nav/pull/259))
- `mnavFlightVolume_StageTile` took a flight tile's place as any 32-bit
  value, and `mnavFlightVolume_FindNearestPoint` then overflowed a
  32-bit product for a tile placed far enough. The loader now refuses,
  with `mnav_errorFormat` in the header, a place whose frame the bake
  refuses, as a navmesh tile's place is checked.
  ([#263](https://github.com/Rawframe-Project/maul-nav/pull/263))

## [0.7.0](https://github.com/Rawframe-Project/maul-nav/compare/v0.6.0...v0.7.0) (2026-11-01)

This release fixes what an audit of the status codes and a differential
check of tile sides found. A walkable region one cell thin is no longer
dropped by the bake, so neighboring tiles agree on their shared side;
this raises the bake generation to 5. A debug buffer counts triangles
and lines, not indices, and link generation gives a measuring call room
at the link limit instead of a refusal.

No tile format rises, so tiles baked by 0.6.0 load as they are. Every
tile's fingerprint differs from a new bake's, so a host that keeps
tiles by fingerprint rebakes them once. Paths, corridors, flow fields,
links and velocities are unchanged, except on tiles with a walkable
region one cell thin, which now gets a polygon where it had none.

### Fixed

- **Breaking:** a walkable region one cell thin, which simplification
  within `maxEdgeError` left with two vertices, was dropped by the
  contour stage without a count. On a tile side, the neighboring tile
  kept the same cells in a wider region, so its side edge faced nothing
  and acted as a wall. Now such a region keeps the outline of its
  cells, and the walls round it are simplified within 0 where they meet
  it. `MNAV_BAKE_GENERATOR` is 5, so every tile's bytes and fingerprint
  change.
  ([#254](https://github.com/Rawframe-Project/maul-nav/pull/254))
- **Breaking:** `mnavDebugBuffer`'s `triangleCapacity` and
  `triangleCount` counted indices, three a triangle, and `lineCapacity`
  and `lineCount` two a line, while their names and
  `mnavTriangleMesh.triangleCount` count triangles. Now they count
  triangles and lines: a host gives room for `3 * triangleCapacity` and
  `2 * lineCapacity` indices and draws `3 * triangleCount` and
  `2 * lineCount`. The geometry drawn is unchanged.
  ([#237](https://github.com/Rawframe-Project/maul-nav/pull/237))
- **Breaking:** `mnavQuery_GenerateLinks` with a buffer too short could
  stop with `mnav_errorLimit` at `MNAV_MAX_LINKS` while a call with room
  for every link succeeds, since the count past a short buffer also
  holds near duplicates. Now such a call gives `mnav_errorCapacity` with
  a count of `MNAV_MAX_LINKS`, and `mnav_errorLimit` comes only with a
  buffer that holds every link counted.
  ([#248](https://github.com/Rawframe-Project/maul-nav/pull/248))
- `mnavQuery_GenerateLinks` promised its count past a short buffer was
  the number of links generated. The `filterDistance` rule compares a
  link only with those held in the buffer, so that count may be more
  than a long enough buffer keeps. `linkgen.h` and the navmesh guide
  now say the count is room enough for a second call, which then holds
  every link a long buffer keeps.
  ([#239](https://github.com/Rawframe-Project/maul-nav/pull/239))

## [0.6.0](https://github.com/Rawframe-Project/maul-nav/compare/v0.5.0...v0.6.0) (2026-11-01)

This release brings maul-nav in line with the family rulings of the
1.0.0 reviews. Every enumeration typedef is a 32-bit integer, and every
counter is named for what it counts. A bake now keeps a very short edge
length or sample distance in force, which raises the bake generation to
4. A commit or destroy no longer frees a tile while its ids are still
live.

No tile format rises, so tiles baked by 0.5.0 load as they are. Their
fingerprints differ from a new bake's, so a host that keeps tiles by
fingerprint rebakes them once. Paths, corridors, flow fields and
velocities are unchanged, except on tiles baked with a
`maxEdgeLength` below one cell or a `detailSampleDistance` below a
sixteenth of a cell, whose polygons or detail now differ.

### Changed

- **Breaking:** every enumeration typedef but `mnavAreaType` is
  `int32_t`, where it was `uint8_t` (`mnavDebugKind` was `uint16_t`).
  This changes the layout of every struct that holds one.
  ([#230](https://github.com/Rawframe-Project/maul-nav/pull/230))
  - The 17 typedefs are `mnavDebugKind`; `mnavBakeSetting`,
    `mnavVolumeKind`, `mnavInputElement`, `mnavInputKind` and
    `mnavBakeStage`; `mnavFlightSetting`, `mnavFlightVolumeSetting` and
    `mnavFlightStop`; `mnavTier`, `mnavNavmeshSetting`,
    `mnavTileSection` and `mnavLinkKind`; and `mnavPathEnd`,
    `mnavMoveEnd`, `mnavSteerState` and `mnavRayEnd`.
  - A negative kind or tier is refused with `mnav_errorInvalid`, like
    one past the last: the navmesh def's `tier`, `mnavLinkDef.kind`, the
    link generation def's `dropKind` and `jumpKind`, and
    `mnavBakeVolume.kind`. A query filter never lets a negative link
    kind through.
  - `mnavDebugVertex.value` is `uint32_t`, and the vertex is 20 bytes. A
    corridor polygon's value is its place, no longer modulo 65536, and a
    flight block's value is its side, no longer capped at 65535.
  - `mnavAreaType` stays `uint8_t`: it is a number the host chooses,
    from 0 to `MNAV_AREA_TYPES - 1`.
- **Breaking:** the counters of the reports and results are named
  `thingCount` or `thingDropped`. Measures (`tileBytes`, `memoryPeak`,
  `stageTicks`, `stageMemory`) and the def limits keep their names.
  ([#231](https://github.com/Rawframe-Project/maul-nav/pull/231))
  - `mnavBakeReport`: `triangleCount`, `spanCount`, `regionCount`,
    `polygonCount`, `vertexCount`, `detailVertexCount`,
    `detailTriangleCount`, `holesDropped`, `regionsDropped`,
    `partialRingCount`, `fallbackHeightCount` and `cappedDetailCount`.
  - `mnavFlightBakeReport`: `triangleCount`, `spanCount`, `cubeCount`,
    `nodeCount` and `leafCount`.
  - `mnavHierarchyReport`: `clusterCount`, `transitionCount`,
    `edgeCount` and `searchCount`.
  - `mnavLinkState.crossings` is `crossingCount`.
  - `mnavFound.count`, `mnavWallsFound.count` and `mnavCorridor.count`
    are `polygonCount`, `wallCount` and `polygonCount`.

### Fixed

- **Breaking:** a positive `maxEdgeLength` below one cell, or a positive
  `detailSampleDistance` below a sixteenth of a cell, rounded down to 0
  and turned the setting off. Now such a length limits walls to one
  cell, and such a distance samples every cell. `MNAV_BAKE_GENERATOR` is
  4, so every tile's fingerprint changes.
  ([#218](https://github.com/Rawframe-Project/maul-nav/pull/218))
  - `MNAV_MAX_EDGE_ERROR` names the bound on `maxEdgeError`, which was
    checked without a name.
  - Each field of `mnavBakeDef` states its range. `limits.tileTriangles`
    names `MNAV_MAX_INPUT_TRIANGLES` as its bound.
  - Apart from the generator byte, tile bytes change only for a def
    with such a setting.
- A navmesh commit freed the tiles it removed or replaced while their
  ids were still live, so an allocator's free hook that read one back
  read released memory. `mnavDestroyNavmesh`, and a flight volume's
  commit and destroy, did the same. Now each makes the ids stale first:
  a free hook reads `mnav_errorStale` for a navmesh polygon, and
  `mnav_errorNotLoaded` for a flight tile that is gone.
  ([#227](https://github.com/Rawframe-Project/maul-nav/pull/227))

## [0.5.0](https://github.com/Rawframe-Project/maul-nav/compare/v0.4.0...v0.5.0) (2026-10-30)

This release finishes the API review for 1.0.0. A call that fills a
caller's array now zeroes it over its capacity when it fails, and a
refused debug call leaves its buffer as it was. The bake def's setting
values carry the def's name, and the family's hash takes a 64-bit byte
count.

On success nothing changes: tile bytes, fingerprints, paths, debug
geometry and velocities are the same, and no tile format rises, so tiles
baked by 0.4.0 load as they are.

### Changed

- **Breaking:** a call that fills a caller's array zeroes it over its
  capacity on any failure that does not define its items. Before, it
  left the array as it was, so a failure could leave an earlier call's
  walls, links or tile bytes in it.
  ([#208](https://github.com/Rawframe-Project/maul-nav/pull/208))
  - The calls are `mnavNavmesh_FindPolygons`, `mnavQuery_FindWalls`,
    `mnavQuery_FindCorridorAreas`, `mnavQuery_GenerateLinks`,
    `mnavBaker_CopyTile` and `mnavFlightBaker_CopyTile`.
  - A buffer too small still keeps the first capacity items, and link
    generation that stops at a bound keeps the links found.
  - A call refused as busy, called back in from host code, still writes
    nothing.
  - A tile copy into a buffer too small for the tile now gets zeros, not
    the bytes that were there.
  - Each array's documentation says what a failure leaves in it. No
    output may overlap an input.
- **Breaking:** a debug call that fails leaves its buffer as it was,
  except when the buffer fills (`mnav_errorCapacity`), which writes what
  fits and counts what the whole needs.
  ([#209](https://github.com/Rawframe-Project/maul-nav/pull/209))
  - `mnavNavmesh_DebugCorridor` used to append the polygons before a
    malformed id and then refuse the run. It now checks every id before
    it draws.
  - `mnavNavmesh_CheckCorridor`'s count is named `validCountOut`; no
    call changes.
- **Breaking:** `mnavBakeSetting`'s values are named for the bake def,
  beside the navmesh's, flight's and flight volume's settings. Their
  numbers do not change.
  ([#211](https://github.com/Rawframe-Project/maul-nav/pull/211))
  - `mnav_settingCellSize` is `mnav_bakeSettingCellSize`, and so on for
    all 22: `mnav_bakeSettingNone`, `Cookie`, `Allocator`, `Origin`,
    `CellSize`, `CellHeight`, `TileCells`, `AgentRadius`, `AgentHeight`,
    `AgentStepHeight`, `AgentMaxSlope`, `InputTriangles`,
    `TileTriangles`, `TileSpans`, `TilePolygons`, `TileVertices`,
    `MemoryBytes`, `MinRegionArea`, `MaxEdgeError`, `MaxEdgeLength`,
    `DetailSampleDistance` and `DetailMaxError`.
- **Breaking:** `mnavHash64` takes its byte count as an `int64_t`, where
  it took an `int32_t`, so it hashes 2 GiB or more in one call. Its
  result for every count that fit in an `int32_t` is unchanged.
  ([#214](https://github.com/Rawframe-Project/maul-nav/pull/214))

## [0.4.0](https://github.com/Rawframe-Project/maul-nav/compare/v0.3.0...v0.4.0) (2026-10-30)

This release settles the last API changes planned before 1.0.0.
- Navmeshes and flight volumes are made from defs of their own.
- Any number of query contexts can search one hierarchy at once.
- A refused bake input is named by its kind and index.
- The grid flow field is `mnavGridFlow`.
- A call refused as busy from host code writes none of its outputs.

Tile bytes, fingerprints, paths, flow fields and velocities do not
change, and no tile format rises: tiles baked by 0.3.0 load as they are.

### Changed

- **Breaking:** a navmesh is made from an `mnavNavmeshDef`, from
  `mnavDefaultNavmeshDef()`, and a flight volume from an
  `mnavFlightVolumeDef`, from `mnavDefaultFlightVolumeDef()`. Before,
  each used its baker's def, whose allocator, memory budget, tier and
  limits it shared with the bakes.
  ([#191](https://github.com/Rawframe-Project/maul-nav/pull/191))
  - The navmesh def holds:
    - its own allocator;
    - `bake`, the def its tiles are baked with;
    - `tier`;
    - `limits` (`tiles`, `tileLinks`, `links` and `memoryBytes`).
  - Move these fields there:
    - `mnavBakeDef.tier`;
    - `tiles`, `tileLinks` and `links` from `mnavBakeLimits`.
  - Give the navmesh its own `memoryBytes`.
  - The flight volume def holds its own allocator, `flight` (the flight
    def), and `limits` (`tiles` and `memoryBytes`).
    `mnavFlightLimits.tiles` moves there.
  - `mnavCreateNavmesh` returns an `mnavNavmeshDefResult`: the status,
    the refused `mnav_navmeshSetting*`, and for
    `mnav_navmeshSettingBake` the bake def's setting.
    `mnavCreateFlightVolume` returns an `mnavFlightVolumeDefResult` the
    same way.
  - `mnavBakeSetting` loses the tier and the three limits, and the
    settings after them are renumbered. `mnavFlightSetting` loses
    `mnav_flightSettingTiles`.
  - `MNAV_MAX_TILES`, `MNAV_MAX_TILE_LINKS`, `MNAV_MAX_LINKS` and
    `mnavTier` move to `navmesh.h`.
- **Breaking:** a bake report names the refused input by its kind and
  its index in that kind's array, not by one index counted across
  meshes, terrains and volumes.
  ([#185](https://github.com/Rawframe-Project/maul-nav/pull/185))
  - `mnavInputResult` gains `kind`, an `mnavInputKind`
    (`mnav_inputMesh`, `_Terrain`, `_Volume`, `_Outline` or
    `_Obstacle`).
  - Its `index` is now the input's index, and the old `index`, the
    element within the input, is `elementIndex`.
  - `mnavBakeReport` and `mnavFlightBakeReport` lose `mesh`; read
    `input.kind` and `input.index`.
  - `mnavValidateTriangleMesh` and `mnavValidateOutline` are replaced by
    `mnavValidateBakeInput` and `mnavValidateBake2DInput`, which check a
    whole bake input as a bake does.
- **Breaking:** `mnavQuery_FindHierarchicalPath` takes a `const
  mnavHierarchy*`. Any number of contexts may search one hierarchy at
  once, as they search a navmesh, while no build or update runs on it
  and no commit on the navmesh.
  ([#198](https://github.com/Rawframe-Project/maul-nav/pull/198))
  - The search keeps its state in the query context, sized by the new
    `mnavQueryLimits.transitions`: 16,384 by default, 0 to
    `MNAV_MAX_HIERARCHY_TRANSITIONS`.
  - The default context grows by about 459 KB, and each hierarchy
    shrinks by as much.
  - A hierarchy of more transitions than the context's limit is
    `mnav_errorCapacity`. A host whose hierarchies have more transitions
    raises the limit.
- **Breaking:** the grid flow field is named for its grid, beside the
  navmesh flow field `mnavNavFlow`.
  ([#199](https://github.com/Rawframe-Project/maul-nav/pull/199))

| Old | New |
|---|---|
| `mnavFlowField` | `mnavGridFlow` |
| `mnavFlowFieldDef`, `mnavDefaultFlowFieldDef` | `mnavGridFlowDef`, `mnavDefaultGridFlowDef` |
| `MNAV_FLOW_FIELD_DEF_COOKIE` | `MNAV_GRID_FLOW_DEF_COOKIE` |
| `mnavCreateFlowField`, `mnavDestroyFlowField` | `mnavCreateGridFlow`, `mnavDestroyGridFlow` |
| `mnavFlowField_Begin`, `_Continue`, `_Update`, `_Build`, `_GetFlow`, `_Debug`, `_GetMisuse` | `mnavGridFlow_Begin`, `_Continue`, `_Update`, `_Build`, `_GetFlow`, `_Debug`, `_GetMisuse` |
| `mnavFlow` | `mnavCellFlow` |
| `MNAV_MAX_FLOW_CELLS` | `MNAV_MAX_GRID_FLOW_CELLS` |
| `MNAV_MAX_NAVFLOW_POLYGONS`, `_TILES`, `_LINKS` | `MNAV_MAX_NAV_FLOW_POLYGONS`, `_TILES`, `_LINKS` |

- **Breaking:** a call refused with `mnav_errorBusy` writes none of its
  outputs: they stay as they were, where 0.3.0 zeroed them. Only a call
  back in from host code the object runs can be refused as busy: an
  allocator, or a link generation's clearance test. An output may be one
  the call in progress is filling.
  ([#197](https://github.com/Rawframe-Project/maul-nav/pull/197),
  [#196](https://github.com/Rawframe-Project/maul-nav/pull/196))
  - This holds for:
    - the path, corridor, surface, wall, random point, ray, grid path
      and flight path searches of a query context;
    - `mnavQuery_CheckReachable` and `mnavQuery_GenerateLinks`;
    - `mnavGridFlow_Continue` and `mnavNavFlow_Continue`;
    - `mnavHierarchy_Build` and `mnavHierarchy_Update`;
    - `mnavAvoidance_Avoid` and `mnavAvoidance_Avoid3D`, whose
      velocities stay as given.
  - The link id `mnavStageLink` gives is a creation's: the null id on
    any failure, busy included.
- **Breaking:** `mnavFlightVolume_FindNearestPoint` zeroes `nearestOut`
  when no open point lies within the radius, as the other "not found"
  answers do. Before, it left the query point there.
  ([#190](https://github.com/Rawframe-Project/maul-nav/pull/190))
- The user guide (`docs/user/`) uses the new defs, names and report
  fields.

## [0.3.0](https://github.com/Rawframe-Project/maul-nav/compare/v0.2.0...v0.3.0) (2026-10-30)

The whole API takes the Maul family's naming rule, so most functions
have new names and 25 take their arguments in a new order (the table
under Changed). Avoidance velocities change: they are binary32 now, a
velocity held to the maximum speed no longer passes it, and an agent
that only its own speed holds back no longer steps aside. Tile bytes,
fingerprints and paths do not change, and no tile format rises: tiles
baked by 0.2.0 load as they are.

### Added

- `mnavLink_IsEnabled(navmesh, link, enabledOut)` reads whether a link
  is switched on, as committed: right after `mnavLink_StageEnable` it
  still gives the old state, and the new one after
  `mnavNavmesh_Commit`. A link staged and not yet committed is
  `mnav_errorState`, as with `mnavLink_GetState`.
  ([#181](https://github.com/Rawframe-Project/maul-nav/pull/181))

### Changed

- **Breaking:** functions are named by the family's naming rule.
  ([#181](https://github.com/Rawframe-Project/maul-nav/pull/181))
  - A call on one object is `mnavObject_Verb`: the object is the kind
    of the first id the call acts on (`mnavPolygon_GetArea`,
    `mnavLink_StageEnable`), or else the object it takes first
    (`mnavNavmesh_Commit`, `mnavQuery_FindPath`). Each object's misuse
    count is `mnav<Object>_GetMisuse`.
  - Creation, destruction, defaults, def validation, calls on a value
    such as a corridor (`mnavResetCorridor`, `mnavSetCorridor`,
    `mnavSteer`), `mnavGetVersion` and `mnavHash64` keep their names.
    `mnavResultName` is `mnavGetResultName`.
  - Every call that takes a query filter takes it after its inputs,
    just before its outputs, and the corridor calls take the corridor
    right after the query or navmesh. The table gives the new
    parameter list of each call that moves.
  - `mnavClearanceFn` is `mnavClearanceFunction`, a function type, and
    `mnavLinkGenDef.clear` is `mnavClearanceFunction* clearance`.
  - `mnavSteerDef.anticipateTurns` is `enableTurnAnticipation`, and
    `mnavFlightDef.groundBelow` is `enableGroundFill`.

| Old | New | Parameters |
|---|---|---|
| `mnavResultName` | `mnavGetResultName` |  |
| `mnavGetAvoidanceMisuse` | `mnavAvoidance_GetMisuse` |  |
| `mnavAvoid` | `mnavAvoidance_Avoid` |  |
| `mnavAvoid3D` | `mnavAvoidance_Avoid3D` |  |
| `mnavDebugAvoidance` | `mnavAvoidance_Debug` |  |
| `mnavDebugAvoidance3D` | `mnavAvoidance_Debug3D` |  |
| `mnavGetBakerMisuse` | `mnavBaker_GetMisuse` |  |
| `mnavBakeTile` | `mnavBaker_BakeTile` |  |
| `mnavBakeTile2D` | `mnavBaker_BakeTile2D` |  |
| `mnavCopyBakedTile` | `mnavBaker_CopyTile` |  |
| `mnavBakeTileCached` | `mnavBaker_BakeTileCached` |  |
| `mnavRebuildTile` | `mnavBaker_RebuildTile` |  |
| `mnavGetTileIndexMisuse` | `mnavTileIndex_GetMisuse` |  |
| `mnavGetTileCacheMisuse` | `mnavTileCache_GetMisuse` |  |
| `mnavDropCachedTile` | `mnavTileCache_DropTile` |  |
| `mnavGetTileCacheBytes` | `mnavTileCache_GetBytes` |  |
| `mnavDebugNavmesh` | `mnavNavmesh_Debug` |  |
| `mnavDebugLinks` | `mnavNavmesh_DebugLinks` |  |
| `mnavDebugCorridor` | `mnavNavmesh_DebugCorridor` |  |
| `mnavGetFlightBakerMisuse` | `mnavFlightBaker_GetMisuse` |  |
| `mnavBakeFlightTile` | `mnavFlightBaker_BakeTile` |  |
| `mnavCopyFlightTile` | `mnavFlightBaker_CopyTile` |  |
| `mnavGetFlightVolumeMisuse` | `mnavFlightVolume_GetMisuse` |  |
| `mnavStageFlightTile` | `mnavFlightVolume_StageTile` |  |
| `mnavStageFlightTileRemoval` | `mnavFlightVolume_StageTileRemoval` |  |
| `mnavCommitFlight` | `mnavFlightVolume_Commit` |  |
| `mnavGetFlightTile` | `mnavFlightVolume_GetTile` |  |
| `mnavIsFlightOpen` | `mnavFlightVolume_IsOpen` |  |
| `mnavFlightRaycast` | `mnavFlightVolume_Raycast` |  |
| `mnavCheckFlightPath` | `mnavFlightVolume_CheckPath` |  |
| `mnavFindNearestFlightPoint` | `mnavFlightVolume_FindNearestPoint` |  |
| `mnavDebugFlight` | `mnavFlightVolume_Debug` |  |
| `mnavFindFlightPath` | `mnavQuery_FindFlightPath` |  |
| `mnavBeginFlightPath` | `mnavQuery_BeginFlightPath` |  |
| `mnavContinueFlightPath` | `mnavQuery_ContinueFlightPath` |  |
| `mnavFinishFlightPath` | `mnavQuery_FinishFlightPath` |  |
| `mnavGetFlowFieldMisuse` | `mnavFlowField_GetMisuse` |  |
| `mnavBeginFlowField` | `mnavFlowField_Begin` | `(field, grid, region, goals, goalCount, filter)` |
| `mnavContinueFlowField` | `mnavFlowField_Continue` |  |
| `mnavUpdateFlowField` | `mnavFlowField_Update` |  |
| `mnavBuildFlowField` | `mnavFlowField_Build` | `(field, grid, goals, goalCount, filter)` |
| `mnavFlowAt` | `mnavFlowField_GetFlow` |  |
| `mnavDebugFlowField` | `mnavFlowField_Debug` |  |
| `mnavGetHierarchyMisuse` | `mnavHierarchy_GetMisuse` |  |
| `mnavBuildHierarchy` | `mnavHierarchy_Build` |  |
| `mnavUpdateHierarchy` | `mnavHierarchy_Update` |  |
| `mnavFindHierarchicalPath` | `mnavQuery_FindHierarchicalPath` |  |
| `mnavGenerateLinks` | `mnavQuery_GenerateLinks` | `(query, navmesh, def, tiles, filter, linksOut, capacity, countOut)` |
| `mnavClearanceFn` | `mnavClearanceFunction` | a function type (see above) |
| `mnavGetNavFlowMisuse` | `mnavNavFlow_GetMisuse` |  |
| `mnavBeginNavFlow` | `mnavNavFlow_Begin` | `(field, navmesh, region, goals, goalCount, filter)` |
| `mnavContinueNavFlow` | `mnavNavFlow_Continue` |  |
| `mnavBuildNavFlow` | `mnavNavFlow_Build` | `(field, navmesh, goals, goalCount, filter)` |
| `mnavNavFlowAt` | `mnavNavFlow_GetFlow` |  |
| `mnavDebugNavFlow` | `mnavNavFlow_Debug` |  |
| `mnavGetNavmeshMisuse` | `mnavNavmesh_GetMisuse` |  |
| `mnavStageTile` | `mnavNavmesh_StageTile` |  |
| `mnavStageTileRemoval` | `mnavNavmesh_StageTileRemoval` |  |
| `mnavCommit` | `mnavNavmesh_Commit` |  |
| `mnavGetTier` | `mnavNavmesh_GetTier` |  |
| `mnavGetTile` | `mnavNavmesh_GetTile` |  |
| `mnavStageArea` | `mnavPolygon_StageArea` |  |
| `mnavGetArea` | `mnavPolygon_GetArea` |  |
| `mnavStageLinkEnabled` | `mnavLink_StageEnable` |  |
| `mnavGetLink` | `mnavLink_GetState` |  |
| `mnavGetQueryMisuse` | `mnavQuery_GetMisuse` |  |
| `mnavFindPolygons` | `mnavNavmesh_FindPolygons` | `(navmesh, center, halfExtents, filter, polygonsOut, capacity, foundOut)` |
| `mnavFindNearest` | `mnavNavmesh_FindNearest` | `(navmesh, point, halfExtents, filter, nearestOut)` |
| `mnavFindRandomPoint` | `mnavNavmesh_FindRandomPoint` | `(navmesh, seed, filter, pointOut)` |
| `mnavCheckCorridor` | `mnavNavmesh_CheckCorridor` | `(navmesh, corridor, filter, validOut)` |
| `mnavGetHeight` | `mnavPolygon_GetHeight` |  |
| `mnavFindPath` | `mnavQuery_FindPath` | `(query, navmesh, startPolygon, start, endPolygon, end, filter, pathOut)` |
| `mnavFindShortestPath` | `mnavQuery_FindShortestPath` | `(query, navmesh, startPolygon, start, endPolygon, end, filter, pathOut)` |
| `mnavBeginPath` | `mnavQuery_BeginPath` | `(query, navmesh, startPolygon, start, endPolygon, end, filter)` |
| `mnavContinuePath` | `mnavQuery_ContinuePath` |  |
| `mnavFinishPath` | `mnavQuery_FinishPath` |  |
| `mnavMoveAlongSurface` | `mnavQuery_MoveAlongSurface` | `(query, navmesh, startPolygon, start, end, filter, moveOut)` |
| `mnavCorridorCorners` | `mnavQuery_FindCorridorCorners` | `(query, corridor, navmesh, cornersOut)` |
| `mnavCorridorAreas` | `mnavQuery_FindCorridorAreas` | `(query, corridor, navmesh, cornersOut, runsOut, capacity, countOut)` |
| `mnavMoveCorridor` | `mnavQuery_MoveCorridor` | `(query, corridor, navmesh, wanted, filter, moveOut)` |
| `mnavMoveCorridorTarget` | `mnavQuery_MoveCorridorTarget` | `(query, corridor, navmesh, wanted, filter, moveOut)` |
| `mnavShortcutCorridor` | `mnavQuery_ShortcutCorridor` | `(query, corridor, navmesh, toward, filter, shortenedOut)` |
| `mnavReplanCorridor` | `mnavQuery_ReplanCorridor` | `(query, corridor, navmesh, halfExtents, filter, pathOut)` |
| `mnavFindGridPath` | `mnavQuery_FindGridPath` | `(query, grid, start, end, filter, pathOut)` |
| `mnavFindWallDistance` | `mnavQuery_FindWallDistance` | `(query, navmesh, polygon, center, radius, filter, nearestOut)` |
| `mnavFindWalls` | `mnavQuery_FindWalls` | `(query, navmesh, polygon, center, radius, filter, wallsOut, capacity, foundOut)` |
| `mnavFindRandomPointAround` | `mnavQuery_FindRandomPointAround` | `(query, navmesh, polygon, center, radius, seed, filter, pointOut)` |
| `mnavCheckReachable` | `mnavQuery_CheckReachable` | `(query, navmesh, startPolygon, start, endPolygon, end, filter, endOut)` |
| `mnavRaycast` | `mnavQuery_Raycast` | `(query, navmesh, startPolygon, start, end, filter, rayOut)` |

- **Breaking:** velocities and directions are binary32 vectors, and
  positions stay binary64.
  ([#179](https://github.com/Rawframe-Project/maul-nav/pull/179))
  - `mnavAgent` and `mnavObstacle` take `velocity` and `preferred` as
    `mnavVec2`, and `mnavAvoidance_Avoid` writes `mnavVec2`;
    `mnavAgent3D` and `mnavSphere` take `mnavVec3`, and
    `mnavAvoidance_Avoid3D` writes `mnavVec3`.
  - `mnavSteering.velocity` and `mnavWall.normal` are `mnavVec3`, and
    `mnavRay`'s `normalX` and `normalZ` are one `mnavVec3 normal`.
  - `mnavVec2`, `mnavVec3`, `mnavPos2` and `mnavPos3` are all in
    `base.h`.
- **Breaking:** avoidance velocities change, so runs that feed them
  back differ from 0.2.0's.
  - Avoidance still computes in binary64 and rounds each velocity it
    gives back to binary32 once, never past the agent's maximum speed.
    `mnavSteer` rounds its velocity to binary32 too.
    ([#179](https://github.com/Rawframe-Project/maul-nav/pull/179))
  - A velocity scaled back to the maximum speed could pass it by a
    unit in the last place; it now stays within it, as documented.
    ([#177](https://github.com/Rawframe-Project/maul-nav/pull/177))
  - An agent whose preferred velocity is faster than its maximum speed,
    and that no neighbour, obstacle or sphere holds back, goes along its
    preferred direction. It used to aim 1% of its speed to the right of
    it, about 0.57 degrees.
    ([#178](https://github.com/Rawframe-Project/maul-nav/pull/178))
- **Breaking:** a call whose first parameter is an object zeroes its
  outputs on any failure. It keeps only what the failure defines: the
  size or count a buffer too small needed, the links counted when link
  generation stops at a bound, and bake reports. The outputs that
  `mnavPolygon_GetHeight`, `mnavFlowField_GetFlow`,
  `mnavNavFlow_GetFlow` and `mnavQuery_FindFlightPath` left as they
  were on `mnav_errorOutside` are now zeroed, and so are
  `mnavAvoidance_Avoid`'s and `mnavAvoidance_Avoid3D`'s velocities when
  the set's limit holds the agents.
  ([#168](https://github.com/Rawframe-Project/maul-nav/pull/168))
- **Breaking:** one type describes a wall.
  ([#169](https://github.com/Rawframe-Project/maul-nav/pull/169))
  - `mnavWallSegment` is removed. `mnavQuery_FindWalls` fills
    `mnavWall { start, end, point, normal, distance }`, which gains the
    point nearest the center.
  - `mnavQuery_FindWallDistance` fills an
    `mnavNearestWall { found, limited, wall }`, whose wall is, field
    for field, the first one `mnavQuery_FindWalls` lists. Its normal is
    the wall edge's normal toward the walkable side; it used to be the
    direction from the wall's point to the center, which differs at a
    corner and is `(center - point) / distance`. With no wall found,
    the wall is zeroed instead of holding the radius and the center.
- **Breaking:** one type gives a box of tiles, and one a box of cells.
  ([#170](https://github.com/Rawframe-Project/maul-nav/pull/170))
  - `mnavNavmesh_Debug` and `mnavQuery_GenerateLinks` take a
    `const mnavTileRange*` (NULL for every tile) instead of four tile
    coordinates, and `mnavTileRange { x0, z0, x1, z1 }` replaces
    `mnavNavFlowRegion`.
  - `mnavCellRange { x0, y0, x1, y1 }` replaces
    `mnavFlowRegion { x, y, width, height }`. Both corners of either
    range are included, so a region of no cells is a backward range.
- **Breaking:** `mnavBaker_CopyTile` and `mnavFlightBaker_CopyTile`
  refuse a baker that holds no tile (before its first bake, or after a
  failed one) with `mnav_errorState`, not `mnav_errorInvalid`, and
  count no misuse for it.
  ([#167](https://github.com/Rawframe-Project/maul-nav/pull/167))
- The user guide (`docs/user/`) uses the new names, types and argument
  orders, and the troubleshooting page says what a failed call leaves
  in its outputs.

### Fixed

- Removing a tile-border vertex could leave a triangle with no area
  where two vertices share a ground place at different heights. A
  Debug build then trapped, and a Release build could divide by zero
  in the detail stage. No known bake input reaches it, and an input
  that does not keeps its tile bytes.
  ([#154](https://github.com/Rawframe-Project/maul-nav/pull/154))
- The flight sample (`samples/flight.c`) no longer leaves fliers
  pressed against a pillar when their speed changes slightly: a flier
  moves on to the next route point only once it can see it, and
  searches its route again when it loses sight of it.
  ([#175](https://github.com/Rawframe-Project/maul-nav/pull/175))

## [0.2.0](https://github.com/Rawframe-Project/maul-nav/releases/tag/v0.2.0) (2026-10-28)

Tile bytes, fingerprints, paths and velocities do not change, and no
tile format rises: tiles baked by 0.1.0 load as they are. Flow fields
change for one call sequence (see Fixed).

### Added

- A misuse count on every object, read with `mnavGetNavmeshMisuse`,
  `mnavGetQueryMisuse`, `mnavGetBakerMisuse`, `mnavGetTileCacheMisuse`,
  `mnavGetTileIndexMisuse`, `mnavGetHierarchyMisuse`,
  `mnavGetFlowFieldMisuse`, `mnavGetNavFlowMisuse`,
  `mnavGetAvoidanceMisuse`, `mnavGetFlightBakerMisuse` and
  `mnavGetFlightVolumeMisuse`. A count rises for each call refused with
  `mnav_errorInvalid` or `mnav_errorBusy`, so a release build can catch
  a host's bugs.
  ([#141](https://github.com/Rawframe-Project/maul-nav/pull/141),
  [#145](https://github.com/Rawframe-Project/maul-nav/pull/145),
  [#148](https://github.com/Rawframe-Project/maul-nav/pull/148))

### Changed

- **Breaking:** the results take the Maul family's numbering:
  `mnav_errorInvalid` -1, `mnav_errorCapacity` -2, `mnav_errorStale` -3,
  `mnav_errorUnsupported` -4, `mnav_errorState` -6, `mnav_errorVersion`
  -7, `mnav_errorFormat` -8, `mnav_errorLimit` -9, `mnav_errorBusy` -10,
  and maul-nav's own `mnav_errorNotLoaded` -32 and `mnav_errorOutside`
  -33. A host that stored or compared the numbers compares the names.
  Some calls refuse with a different result:
  - A limit the caller sets (a def's limits and memory, a query's
    nodes), `mnavBakeLimits` and `mnavFlightLimits` included, is
    `mnav_errorCapacity`; it was `mnav_errorLimit`.
  - `mnav_errorRange` is removed. A coordinate past the extent is
    `mnav_errorLimit`, as is any value past a published `MNAV_MAX_*` or
    `MNAV_MIN_*` bound. `MNAV_MAX_PIECE_CORNERS`,
    `MNAV_MAX_CLIP_CORNERS`, `MNAV_MAX_INDEX_ENTRIES` and
    `MNAV_MAX_FLIGHT_VOXELS` are new public bounds.
  - Every check on tile and flight tile bytes is `mnav_errorFormat`.
  - A search or field not begun, not ended or out of date after a
    commit, and a link read before its commit, is `mnav_errorState`.
  - A NaN is `mnav_errorInvalid`. An infinity is `mnav_errorLimit` past
    a published bound, and `mnav_errorInvalid` elsewhere.
  - `mnavIsFlightOpen` refuses a point more than 2^28 voxels from the
    origin, as the other flight calls do; it took up to 2^30.

  ([#135](https://github.com/Rawframe-Project/maul-nav/pull/135))
- **Breaking:** `mnav_errorTier` is removed. A staged tile, area change
  or link toggle that the navmesh's tier does not allow is refused with
  `mnav_errorUnsupported`.
  ([#138](https://github.com/Rawframe-Project/maul-nav/pull/138))
- **Breaking:** host code may not call into the objects of a running
  call. That is an allocator, a baker's clock or a link generation's
  clearance test. Such a call is refused with `mnav_errorBusy` when it
  returns a status, does nothing when it returns nothing, and counts one
  misuse. This holds for the object the host code serves and for the
  other objects the running call uses: the baker, tile index and tile
  cache of a bake or rebuild, and the context and navmesh of a
  hierarchy's build or update. It also holds for the release of an
  object's own memory. A clearance test or a hierarchy's allocator may
  still call `mnavStageTile` and `mnavStageTileRemoval`. Before, such a
  call could read freed memory.
  ([#141](https://github.com/Rawframe-Project/maul-nav/pull/141),
  [#145](https://github.com/Rawframe-Project/maul-nav/pull/145),
  [#147](https://github.com/Rawframe-Project/maul-nav/pull/147))
- **Breaking:** a call refused with `mnav_errorInvalid` counts one
  misuse on the first object it is given. Input geometry a bake refuses
  and its report names counts none.
  ([#148](https://github.com/Rawframe-Project/maul-nav/pull/148))
- **Breaking:** a place outside what an object covers is
  `mnav_errorOutside`, not `mnav_errorInvalid`, and counts no misuse.
  This covers:
  - `mnavGetHeight` for a point off the polygon
  - `mnavFlowAt` and `mnavNavFlowAt` for a cell or polygon outside the
    field's region
  - `mnavIsFlightOpen`, `mnavFindFlightPath` and `mnavBeginFlightPath`
    for a point below or above the flight volume

  A host that handled these as `mnav_errorInvalid` handles
  `mnav_errorOutside`. The outputs stay as they were, but
  `mnavIsFlightOpen` sets `openOut` to false.
  ([#148](https://github.com/Rawframe-Project/maul-nav/pull/148),
  [#150](https://github.com/Rawframe-Project/maul-nav/pull/150))
- The troubleshooting table lists the new numbering and results. The
  getting-started and baking pages say what host code may call.

### Fixed

- **Breaking:** a flow field repaired after `mnavBeginFlowField` cut an
  earlier repair short now matches a fresh build, as
  `mnavUpdateFlowField` promises. Before, cells the earlier repair had
  marked could keep their old costs and next cells. Flow fields change
  for that sequence only.
  ([#130](https://github.com/Rawframe-Project/maul-nav/pull/130))
- `mnavStageLink` refuses a link with `mnav_errorLimit` when a crossing
  would take a link slot its attachment key cannot hold. This can happen
  at `MNAV_MAX_LINKS` links once a slot has worn out. Before, the link
  took a slot that wrapped to slot 0, and a search crossed the wrong
  link or read out of bounds.
  ([#122](https://github.com/Rawframe-Project/maul-nav/pull/122))

## [0.1.0](https://github.com/Rawframe-Project/maul-nav/releases/tag/v0.1.0) (2026-10-27)

### Changed

- **Breaking:** a navmesh tile is a 32-byte header (magic `MNAV`, format
  version, generation, fingerprint, the payload's hash and size, and the
  field count) followed by tagged fields in name order: `DPRT`, `DTRI`,
  `DVRT`, `POLY`, `TILE` and `VERT`. Bytes nothing read are gone: the
  stored header size, reserved and pad words, the element counts, which
  follow from the fields' lengths, and each detail triangle's outline
  bits, with `mnavDetailTriangle.outline`. The loader refuses a field
  that is repeated, out of order, empty, not a whole number of records,
  or padded with non-zero bytes, and bytes after the last field, with
  `mnav_errorInvalid` naming the field's `mnavTileSection`; an unknown
  tag is `mnav_errorVersion`. `MNAV_TILE_FORMAT` is 3. Every tile's
  bytes and fingerprint change, so a host rebakes its tiles; the meshes
  they hold, and so paths and queries, do not change.
  ([#97](https://github.com/Rawframe-Project/maul-nav/pull/97))
- **Breaking:** a flight tile takes the same form: a 32-byte header with
  the magic `MNVF`, then the fields `FLHT`, `LEAF`, `NODE` and `ROOT`,
  refused as tiles are. `ROOT` must hold the def's cube count and `FLHT`
  exactly 56 bytes, and `NODE` and `LEAF` are checked against the def's
  limits before anything is allocated. `MNAV_FLIGHT_FORMAT` is 3 and
  `MNAV_FLIGHT_GENERATOR` 2. Every flight tile's bytes and fingerprint
  change; flight queries do not.
  ([#98](https://github.com/Rawframe-Project/maul-nav/pull/98))
- **Breaking:** one bake entry point per input kind. `mnavBakeTile` and
  `mnavBakeTile2D` now take an input record, `const mnavBakeInput*` and
  `const mnavBake2DInput*`, and the forms that took meshes or outlines
  alone are removed, as are the names `mnavBakeTileInput` and
  `mnavBakeTile2DInput`. A call that passed meshes alone passes
  `&(mnavBakeInput){meshes, count, NULL, 0, NULL, 0, NULL}`. Results do
  not change.
  ([#95](https://github.com/Rawframe-Project/maul-nav/pull/95))
- `mnavBakeDef.maxEdgeError`'s documentation says that walls simplified
  a cell or more can cross, that a ring which then does not triangulate
  whole loses the area it did not triangulate, and that
  `mnavBakeReport.partialRings` counts it.
  ([#91](https://github.com/Rawframe-Project/maul-nav/pull/91))
- `mnavBakeReport.partialRings` counts the polygon stage's rings alone:
  a detail outline, a simple ring since #109, always triangulates whole.
  ([#112](https://github.com/Rawframe-Project/maul-nav/pull/112))

### Fixed

- **Breaking:** `mnavGenerateLinks` refuses a spacing below the
  navmesh's cell size with `mnav_errorInvalid`. A spacing small enough
  used to make an out-of-range conversion of each edge's sample count.
  Generation now stops with `mnav_errorLimit` when a landing's search
  box meets more than `MNAV_MAX_LINK_LANDINGS` (32) polygons, which used
  to drop that link without a word, or at a link past `MNAV_MAX_LINKS`.
  On a stop, `countOut` gives the links found so far and the buffer
  holds the first of them. Links for a spacing of a cell or more do not
  change.
  ([#116](https://github.com/Rawframe-Project/maul-nav/pull/116))
- **Breaking:** `mnavFindRandomPointAround` returns `mnav_errorLimit`
  when a polygon clipped to its circle would have more corners than the
  clip holds. Rounding near a cut could add one corner too many, and the
  clip wrote past its buffer. Results otherwise do not change.
  ([#113](https://github.com/Rawframe-Project/maul-nav/pull/113))
- **Breaking:** the detail stage places each edge sample exactly on its
  edge, so a sliver polygon's outline is a simple ring and triangulates
  whole, where before a sample rounded off its edge could leave the ring
  cut short and counted in `partialRings`. Polygons sharing an edge
  still place the same points. Tile bytes and fingerprints change for
  polygons with sloped edges, and `MNAV_BAKE_GENERATOR` is 3, so a host
  rebakes its tiles.
  ([#109](https://github.com/Rawframe-Project/maul-nav/pull/109))
- A raster cut stops at its piece's room of 12 corners: the bake fails
  at rasterizing with `mnav_errorLimit` instead of writing past the
  piece. Rounding of an interpolated corner near a cell line could make
  a cut add more corners than exact arithmetic allows. No known bake
  reaches it, and every tile is as it was.
  ([#115](https://github.com/Rawframe-Project/maul-nav/pull/115))
- Every call that reads an `mnavCorridor` refuses one that is not well
  formed, with `mnav_errorInvalid`, before reading its buffer: a
  corridor has a buffer, a capacity of at least 1, and from 1 to
  capacity polygons. A count past the capacity used to make the calls
  read past the caller's buffer. `mnavSetCorridor` refuses only a
  capacity below 1.
  ([#114](https://github.com/Rawframe-Project/maul-nav/pull/114))
- `mnavRebuildTile` compares a cached tile's bake settings in full, not
  by a 64-bit hash, so a baker of another def is always refused with
  `mnav_errorInvalid`. A cache's tile slots grow by 80 bytes each.
  ([#90](https://github.com/Rawframe-Project/maul-nav/pull/90))

## [0.0.4](https://github.com/Rawframe-Project/maul-nav/releases/tag/v0.0.4) (2026-10-24)

### Changed

- A navmesh tile's rasterize stage takes about two thirds of the
  instructions it did: about 31% fewer at a 2 m cell and 33% fewer at
  a 0.25 m cell. A whole tile's bake takes about 14% and 19% fewer.
  A flight volume bake shares the rasterizer and gains too. Tile bytes
  are the same as before, and `MNAV_BAKE_GENERATOR` does not change.
  ([#25](https://github.com/Rawframe-Project/maul-nav/pull/25))

## [0.0.3](https://github.com/Rawframe-Project/maul-nav/releases/tag/v0.0.3) (2026-10-24)

### Changed

- A flight path search takes about a third of the instructions it
  did: the line-of-sight walk skips open blocks whole and steps through
  mixed leaves by bit tests. Found paths and raycasts are the same bits
  as before.
- A flight path whose end (or start) lies in a closed space the other
  cannot reach, such as the inside of a closed mesh, now ends at once
  with `mnav_pathNone` and the start alone as its path. This applies
  when the space is found closed within 512 blocks and the node budget.
  Before, the search flooded its whole node budget and returned
  `mnav_pathOutOfNodes` with a partial path toward the outside, which
  could never reach the end.
  ([#22](https://github.com/Rawframe-Project/maul-nav/pull/22))

### Fixed

- A host that runs its threads with flush-to-zero, denormals-are-zero
  or another rounding mode now gets the same bakes, paths and query
  results as every other host. Every public call that computes switches
  to the library's floating-point setting and restores the host's on
  return. The allocator and the bake clock run in the host's own
  setting. Results in the default setting do not change.
  ([#24](https://github.com/Rawframe-Project/maul-nav/pull/24))

## [0.0.2](https://github.com/Rawframe-Project/maul-nav/releases/tag/v0.0.2) (2026-10-24)

### Fixed

- A navmesh slot whose tile is removed or replaced at the last
  generation is now retired. Before, the next tile staged there wrapped
  to generation 0, and its polygon ids were refused by every query.

## [0.0.1](https://github.com/Rawframe-Project/maul-nav/releases/tag/v0.0.1) (2026-10-24)

The first release: navmesh and flight volume baking, queries, corridors,
flow fields and avoidance, with results that are bit-identical on every
platform, compiler and worker count.

### Added

- Navmesh baking, tile by tile, from triangle meshes, terrains and 2D
  outlines, with area types per triangle or cell and include, exclude
  and area volumes. Bakes check their settings and input as hostile,
  name the first setting or element refused, and report each tile's
  counts, memory, the work they gave up on and, with a clock, each
  stage's time. A tile index lets many bakes of one large mesh read only
  the triangles near each tile.
- A tile format, versioned and fingerprinted, whose loader checks every
  byte and names the section and element of a damaged tile.
- A navmesh that stages tiles and changes and commits them all at once,
  with ids that refuse a replaced tile, streaming that reports places
  with no tile instead of treating them as walls, and runtime tiers for
  area changes, link toggles and tile replacement.
- Off-mesh links point to point or edge to edge, one way or both, of six
  built-in kinds and the host's own, snapped at every commit, and
  generated drops and jumps with an optional clearance test.
- A tile cache that rebuilds tiles with obstacles to the same bytes as a
  full bake, in about a third of the time.
- Nearest points, A* paths and exact shortest paths, sliced searches,
  hierarchical paths for large worlds, rays, surface moves, heights,
  walls, polygons in a box, random points from a seed, reachability and
  grid paths, all with query filters for area costs and link kinds.
- Path corridors that follow moving agents and targets, with corners,
  area runs, shortcuts, checks and replanning after commits, and
  stateless steering toward the corners.
- Flow fields over grids, built and repaired in steps, and over
  navmeshes, built in steps.
- Flight volumes for agents that fly or swim: sparse voxel octree tiles
  baked from the same input, any-angle paths, sliced searches, rays,
  path checks and nearest open points.
- ORCA avoidance on the ground and in space, with obstacles, priorities
  and layers, the same velocities for the same agents in any order.
- Debug geometry for navmeshes, links, paths, corridors, flow fields,
  avoidance and flight volumes as plain vertices and indices.
- A shared library option, a CMake package and a pkg-config module, and
  support for Linux on x86-64 and arm64, macOS, Windows with `clang-cl`,
  and WebAssembly.

### Changed

- Tiles and flight tiles baked by earlier releases must be rebaked: they
  are refused with `mnav_errorVersion`.
- Against the withdrawn 1.x releases, `mnavQueryFilter` and
  `mnavLinkGenDef` lose their `version` field, and only the root defs
  carry `MNAV_ABI_VERSION`, which holds the whole release before 1.0. A
  program built against 1.x headers is refused with `mnav_errorVersion`
  and must be rebuilt.
