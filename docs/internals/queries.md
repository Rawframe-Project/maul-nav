# Queries

How the searches and spatial queries over a committed navmesh work, and the choices that make their answers the same everywhere. A query takes the navmesh as const and its scratch from an `mnavQuery` context sized by its limits when it is made; no query allocates.

## Contents

- [Common rules](#common-rules)
- [Nearest point and boxes](#nearest-point-and-boxes)
- [The A* search](#the-a-search)
- [The straight path](#the-straight-path)
- [The shortest path](#the-shortest-path)
- [Rays and surface moves](#rays-and-surface-moves)
- [Corridors and steering](#corridors-and-steering)
- [Walls and random points](#walls-and-random-points)
- [Graphs](#graphs)
- [Grids](#grids)

## Common rules

- **World in, tiles inside.** Positions arrive as binary64 world meters and extents as binary32; inputs that are not finite and negative extents are refused. Each tile's integer data is read in its own frame in binary64, so an answer does not depend on how far a tile lies from the origin or how tiles are stored.
- **Ties are part of the contract.** Every query breaks ties by measured values first, then by tile place and polygon index, never by storage order. Each header states its rule.
- **Unloaded places are reported.** A result that could differ with more tiles loaded says so.
- **Bounds within limits.** A context's memory is sized by its limits when it is made; `mnavQuery_SetSearchLimits` sets bounds within them (`bounds` in `query.h`), which the path searches a host calls read: the navmesh search keeps its node bound in `mnavSearch.nodeLimit` and the flight search in `mnavFlightSliced.nodeLimit`, so a sliced search keeps the bounds it began with. The library's own searches pass `bounded` false to `mnavBeginPathWork`, `mnavFindPathWork` and `mnavCheckReachableWork` and keep the full limits: a hierarchy's cluster searches and fallbacks, whose results it stores, and link generation's walk checks, whose links must not depend on what a host last searched. Capacity checks (the corridor, the points written) keep reading the limits.
- **Filters.** A step costs its length times the cost of the polygon it lies in, and the entering cost of the polygon it enters when that polygon's area differs from the one it leaves; excluded polygons are not entered, are walls to rays and are skipped by the nearest point, except the start polygon, which is always usable. A link costs its declared cost times its kind's factor in the filter (`mnavLinkCost`). The heuristic is the distance times the cheapest cost any included area or crossable link reaches per meter, a kind's cheapest declared cost per meter times its factor, so it stays consistent at any costs and cheap teleports keep the search exact.

## Nearest point and boxes

`mnavNavmesh_FindNearest` returns, among polygons whose nearest point lies in the box, the one that scores best: over a polygon, the height beyond the agent's step; otherwise the distance. Ties go to the shorter distance, then the tile first by place, then the lower polygon index. It tells whether the point lies over the polygon and whether part of the box is not loaded. `mnavNavmesh_FindPolygons` lists polygons whose bounds meet a box, by tile in place order then index. The nearest point walks a tree of each tile's polygon bounds (`polygon_tree.c`), as Detour's bounding volume tree: split at the median of the bounds' centers on the longest axis, ties by index, and kept in preorder with each subtree's size so that a node missing the box is skipped whole. Detour stores its tree in the tile; this one is made from the polygons when the tile is staged, since a tile stores nothing derivable, and takes 16 bytes a node, 2n - 1 nodes for n polygons. A node is tested in meters as a polygon was before the tree, through the frame's mapping from cells, which never decreases, so a node meets the box whenever a polygon under it does and a leaf meets it exactly when its polygon does; the tree reaches the polygons in another order, so ties within a tile go to the lower index by comparison, not by order, and every answer is the scan's. `mnavNavmesh_FindPolygons` still scans each tile's polygons, which gives its list in index order.

## The A* search

`mnavQuery_FindPath` (`path.c`) runs A* over the portals between polygons, with the start and end points as nodes too. A node stands on its portal where the shortest way on the ground from its parent's point through the portal to the end point crosses it: the straight line, or that line folded at the portal when the parent's point and the end lie on one side, held to the portal's ends, at the portal's height there. A cheaper arrival at an open node moves it to the new way's point, so its total in the open list may rise as well as fall; a closed node is final. Since where a node stands depends on the way that reached it, the search is not exact over a fixed graph, and a path's cost may differ by direction. Costs and the heuristic are 3D distances, so the heuristic never overstates a step. Searches with no end point, the hierarchy's searches within a cluster and its join of the end, stand nodes at portal midpoints. Ties go to the node made first. It ends found, out of nodes, too long, stopped at a place with no tile, or with no path, checked in that order. The corridor lists each visit to a polygon once: a polygon an off-mesh link leaves and lands back on appears before the link and after it, so a corridor set from the path still crosses the link.

Sliced searches (`mnavQuery_BeginPath`, `mnavQuery_ContinuePath`, `mnavQuery_FinishPath`) keep the search in the context between calls, with a copy of the filter; `mnavQuery_FindPath` is the three at once, so any slicing gives the same result bit for bit. The navmesh's commit count makes a search across a commit stale.

## The straight path

The corridor is pulled tight with the funnel algorithm (`funnel.c`) over its portals, in binary64 world coordinates with exact side tests and no tolerance: a portal end on a funnel side narrows it, one on or past the other side makes that side's point a corner. Across a tile side, the portal is the exact cell range the tile link covers. The funnel runs stretch by stretch between off-mesh links. The points live in the context, sized from the node limit, so a straight path is never cut short.

## The shortest path

Standing nodes toward the end keeps A* cheap and its straight path close to the shortest, but not the shortest. Over the benchmark's 1,000 paths on its terrain of hills and boxes, `mnavQuery_FindPath`'s paths are 0.02% longer than the shortest on average and at most 0.8%, where nodes at portal midpoints gave 1.8% and 17.6%. On the hierarchy suite's world of walls with gaps, forty random pairs come out 4.1% longer on average and at most 8.7%, where midpoints gave 12.7% and 33.1%. `mnavQuery_FindShortestPath` (`shortest.c`) runs Polyanya (Cui, Harabor and Grastien, 2017) beside it rather than in its place.

- Nodes are intervals of portals, each with a root that sees all of it: the start, a corner the way turns at, or an off-mesh link's landing point. The heuristic is the distance from the root through the interval to the end. The best cost known at each root's position prunes a dearer way to it, and a node coming back round a root to a polygon an ancestor with that root entered is dropped.
- That drop does not see a way round a corner from a root that only reached it: the polygons round a corner are entered from a root on it at no cost, so a way that turns there may come back to a polygon it entered before the turn, and rounding may make that way the cheaper of two equal ones. The corridor (`Polygons`) cuts such a loop back to the first visit, since a shortest way that leaves a convex polygon and comes back only touched the polygons between at the corner. It scans back only through polygons that have the root on an edge, a corner included, since on a tile side a corner of the tile across may lie within an edge here; and never across an off-mesh link, whose landing may genuinely come back. The points are not changed.
- Every vertex and every end of a link along a tile side counts as a corner, a superset of the corners where walls meet. A line through a vertex no wall meets, common where tiles and blocks align, is then a turn of no angle there; counting only wall corners would lose it.
- An end the start cannot reach would have Polyanya spend its nodes on every way there is. When the nodes run out, the A* search's reachability, at most a node per portal, decides between out of nodes and no path.
- Polyanya is exact only for one cost, so every included area must have one cost. Off-mesh links are crossed at their declared cost times their kind's factor, the takeoff point reached like the end and the landing point a new root.

## Rays and surface moves

`mnavQuery_Raycast` (`raycast.c`) walks a segment on the ground from polygon to polygon through the first edge it crosses outward, across tile sides where a link's cell range holds the exit point; at a corner it goes on through an edge that leads on, the lowest-numbered first. It ends reached, at a wall with the wall's normal, at a side with no tile, or out of nodes.

`mnavQuery_MoveAlongSurface` (`surface.c`) walks breadth-first, in edge order, over the included polygons whose shared edges meet the circle round the move, widened by one cell so that a start on a vertex keeps its neighbors. It reaches the wanted point in the polygon holding it, or stops at the nearest point on the walls met. Walls are every edge, and every part of a tile-side edge, with no included polygon across, so gaps between linked polygons are walls too.

## Corridors and steering

`mnavCorridor` (`corridor.c`) is a plain struct over a polygon buffer the caller owns, so a host keeps thousands of agents without the library holding any. Loading a path longer than the buffer is refused, never cut, and a move whose merge would outgrow it changes nothing: a silently shortened corridor would steer an agent toward the wrong place. Moves walk the surface and merge the polygons walked into the corridor's start or end; `mnavNavmesh_CheckCorridor` counts the leading polygons still current, included and joined, where the host trims and replans.

`mnavSteer` (`steer.c`) keeps no state and reads only the corners, so it is the same for an agent on any thread. It anticipates turns as Detour's crowd does, swinging wide of the next corner to meet the turn already heading out of it.

## Walls and random points

`mnavQuery_FindWallDistance` and `mnavQuery_FindWalls` (`spatial.c`) search from the center's polygon through the edges within a radius, as Detour's findDistanceToWall does, with one difference. Detour narrows its radius to each wall it finds and enters no edge farther, which on stacked floors also keeps it, mostly, from walking up a stair to the floor above; these keep the whole radius, which `mnavQuery_FindWalls` needs to list every wall, and count a wall only on the center's floor: its point nearest the center no more than the agent's step height below the center's height on its polygon and no more than the agent's height above. An edge with nothing included across it is a wall, an unloaded tile side included, and so are the parts of a tile side no polygon beyond covers. Off-mesh links are left aside. `mnavQuery_FindWalls` keeps the nearest walls when its buffer is short, as Detour's crowd keeps a local boundary. Both give a wall as one `mnavWall`: its ends, its point nearest the center, the edge's normal toward the walkable side and the distance, so the nearest wall `mnavQuery_FindWallDistance` gives is, field for field, the first `mnavQuery_FindWalls` lists.

`mnavNavmesh_FindRandomPoint` picks uniformly over the ground area of every included polygon from a 64-bit seed through SplitMix64, where Detour picks a tile first and so favors sparse tiles. `mnavQuery_FindRandomPointAround` samples the polygons the wall search reaches by the area each shares with the circle, an inscribed 32-gon written out as constants, so the point lies in the circle, where Detour's may lie a polygon away.

## Graphs

`mnavGraph` (`graph.c`) takes its memory for its limits when it is made, and `mnavGraph_Set` checks the points and edges whole before it keeps any, so a refused set leaves the graph as it was. It lays the edges out by the point each leaves, every point's in the order given, a two-way edge once from each of its points, and keeps the least ratio of an edge's length to the distance between its points, at most 1.

`mnavQuery_FindGraphPath` (`graph_path.c`) is A* in the query context's nodes, open list and node table, like the grid search. A step costs the edge's length times its area's cost. When the filter makes entering an included area cost something, a step also pays its area's entering cost when the edge before it, or the start, lies in another area; what a step costs then depends on the edge before it, so the search keys its nodes by a point and the area of the edge that reached it, and the path found stays a cheapest one. The heuristic is the straight distance to the end times the cheapest included area's cost times that least ratio, so it never expects more than the way left costs: an edge shorter than its points' distance, such as a lift, only weakens it. The open list takes the least total, then the node made first; edges are tried in the order the graph keeps them, so the same graph gives the same path everywhere. A closed node is final, as in the navmesh search. The search keeps the context's bounds, nodes and path length, a path's length being the sum of its edges' lengths, and when the end is not reached returns the way to the node nearest it by the heuristic, then the cost, then the index. The graph module reaches no navmesh module; the search writes nothing in the graph, so any number of contexts search one graph at once (`test_shared_reads`).

## Grids

`mnavQuery_FindGridPath` (`grid.c`) searches a caller's grid of areas in a query context: eight neighbors with no blocked corner cut, or four across a side as the grid's `moves` say, a step costing its length times the mean of its cells' area costs, and the entering cost of the cell stepped into when its area differs. On eight neighbors, when every included area costs the same and none costs anything to enter, it runs jump point search, which needs uniform costs and diagonal steps; otherwise A* with the octile distance. On four it runs A* with the Manhattan distance, the shortest way across sides and so exact on an open grid. It shares the navmesh search's ends and limits, and returns the cells the path turns at. Short of the end, the path runs to the cell nearest the end, then the cheaper: A* makes a node of every cell it reaches, but jump point search passes over most, so when it ends short it walks its nodes' jumps again (`PassJumps`) and takes the nearest cell passed, through the node it was reached from and the cell a diagonal jump turned at. A search that reaches the end does no more work.
