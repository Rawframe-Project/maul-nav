# Hierarchy

Long paths on large worlds need many nodes: on a world of 24 by 24 tiles (768 m, about 28,000 polygons) with pillars and walls, the plain search needs up to 70,000 nodes for a long path, and the default 8,192 find none of the longest. `mnavHierarchy` (`src/hierarchy.c`, `src/hierarchy_path.c`) follows HPA* (Botea, Mueller and Schaeffer, 2004): it cuts the navmesh into clusters of tiles, keeps the costs between their entrances, and refines each abstract step by a local search.

## The graph

- **One per navmesh and filter.** A hierarchy is sized by named limits (tile slots, transitions, edges) and a cluster side in tiles. `mnavHierarchy_Build` builds it with a query context for its local searches and keeps a copy of the filter, since the edges hold the filter's costs. A commit to the navmesh makes it stale until it is updated.
- **Transitions.** Each run of tile links along a cluster border, one way, is an entrance, and its middle link is a transition, the search node of crossing it, standing at the portal's midpoint. Each off-mesh link that the filter crosses from one cluster into another is a transition too, standing at its landing. Transitions are numbered by tile place, side and position, never by load order, so the graph is the same however the tiles arrived.
- **Edges.** From each transition, Dijkstra's search confined to the cluster it enters, opening nodes beyond its sides but never expanding them, gives the cost to each transition leaving that cluster.

## A query

`mnavQuery_FindHierarchicalPath` joins the end to the transitions entering its cluster by a confined search from the end, run backward. Walks cost the same either way, and off-mesh links are followed from where they land to where they take off, so a one-way link inside the cluster serves only the ways it goes. An entering cost is paid for the polygon the agent walks into, which in the backward search is the one a step comes from, not the one it opens; the join stops at the node beyond the crossing and leaves the crossing polygon's entering cost to the edge into the cluster, which pays it. It joins the start to the transitions leaving its cluster, runs A* over the transitions (the straight distance times the search's heuristic scale, ties to the lower index), then refines step by step with the navmesh search, each step confined to one cluster, aimed at the next transition, and ending on crossing any link of its run. Each step starts from the node the last one reached and keeps only the way so far, so a query holds one cluster's nodes at a time. The result is an ordinary `mnavPath`.

The search writes nothing in the hierarchy. The A* over the transitions keeps its costs, parents and heap in the query context, sized by the query def's `limits.transitions`, and a confined search is told the cluster it may expand and reads each slot's cluster from the graph. Any number of contexts therefore search one hierarchy at once, as they do a navmesh; `test_shared_reads` runs eight under ThreadSanitizer.

- Ends within a cluster's side of each other try the plain search first and take the hierarchy only when it runs out of nodes, since a short way forced through entrances can be much longer.
- A start and end in one cluster, an end the graph does not reach, or a step that finds no way fall back on the plain search.

Paths cost near the cheapest, not always the cheapest: on a test world of 64 tiles, forty random pairs came out 5.4% longer than the shortest on average and at most 23%, against the plain search's 4.1% and 8.7%. The plain search stands its nodes toward the end, while a step here aims at a transition in the middle of its entrance; 28 of the 40 came within 2% of the plain search's length, and 15 shorter.

## Updates

`mnavHierarchy_Update` brings a hierarchy up to the navmesh's last commit with the graph a build would make. The build keeps each tile slot's generation, a hash of its polygon areas, and a hash of the off-mesh links' attachments. When only areas changed and no link lands in a changed cluster, only the transitions entering the changed clusters are searched again; otherwise the hierarchy is built again. The report counts the searches run.

A transition's crossing is a polygon in the tile it enters, so the searches of the cluster it leaves end one polygon past its side. Those searches open the crossing polygon but never walk it, so its area's cost per meter enters none of their costs; only whether the filter includes it does, and, when the filter makes entering areas cost something, its area, which opening it pays to enter. Each transition keeps whether it is included, and the cluster it leaves is searched again when that flips, or on any area change in the crossing's tile when entering areas costs something. Keeping those edges without the check would give a graph different from a build's: an edge kept to a crossing the filter now leaves out. On the benchmark's flat world the check keeps an area change to about 20 of 588 transitions searched.
