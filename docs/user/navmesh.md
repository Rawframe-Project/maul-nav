# The navmesh

A navmesh holds the committed tiles and off-mesh links that queries read. Changes are staged, then committed together at a point the host chooses, so a query never sees half of a change.

```c
mnavNavmeshDef def = mnavDefaultNavmeshDef();   // tier, limits, allocator
def.bake = bakeDef;                              // the def the tiles are baked with
mnavNavmesh* navmesh = NULL;
mnavNavmeshDefResult created = mnavCreateNavmesh(&def, &navmesh);
mnavTileResult staged = mnavNavmesh_StageTile(navmesh, bytes, size);     // copied
// staged.result; refused bytes are named by section and element
mnavResult committed = mnavNavmesh_Commit(navmesh);
```

- **Its def.** A navmesh is made from a def of its own: its tier, its allocator and its limits (tiles, links per tile, off-mesh links, memory), and in `bake` the def its tiles are baked with. Of that bake def the navmesh reads only what a tile records, and a tile baked with another cell size, tile size, origin or agent is refused when staged. The bake def's own allocator, limits and clock stay the bakers'.
- **Loading.** Tile bytes are hostile input: every field is checked before anything is allocated, and a damaged payload, a polygon that is not convex or a neighbor that does not lead back is refused with `mnavTileResult` naming the section and element. Bytes of another tile format version are `mnav_errorVersion`. The navmesh copies the bytes, so the caller's buffer can be reused at once.
- **Commits.** `mnavNavmesh_Commit` applies everything staged: tiles in and out, links across the changed tiles' sides, off-mesh links added and removed and snapped again. Either all of it applies, or nothing does and the staged changes stay. Stage from a loading thread while queries run, as long as one thread stages at a time; commit when no query runs.

## Streaming

Tiles load and unload at run time (`mnavNavmesh_StageTile`, `mnavNavmesh_StageTileRemoval`). A place with no committed tile is not a wall: a search that runs into one ends with `mnav_pathNotLoaded`, a ray with `mnav_rayNotLoaded`, and `mnavNavmesh_GetTile` there returns `mnav_errorNotLoaded`. An agent waiting on such a path waits for the tile, then searches again.

## Ids

Tiles, polygons and off-mesh links are named by ids that carry a generation. Replacing or removing a tile moves its slot to the next generation, so an id handed out before is refused with `mnav_errorStale` instead of naming whatever now stands there. A host that keeps polygon ids (in corridors, in its own maps) checks them after each commit; corridors do it with `mnavNavmesh_CheckCorridor`.

## Tiers

The navmesh def's `tier` declares what may change once tiles are loaded. Tiles and off-mesh links load and unload in every tier.

| Tier | Also allows |
|---|---|
| `mnav_tierStatic` | Nothing more. |
| `mnav_tierModifiers` | A polygon's area changed (`mnavPolygon_StageArea`, `mnav_areaNone` to block it) and links enabled or disabled (`mnavLink_StageEnable`, which `mnavLink_IsEnabled` reads back after the commit). |
| `mnav_tierDynamic` | A loaded tile replaced in one commit, as after a rebuild with obstacles. |

A change the tier does not allow is `mnav_errorUnsupported`. An area change lasts while its tile is loaded and goes when the tile is replaced or removed. To change the area of part of a polygon, mark the shape on the input at bake time with an area volume, so that polygons end where the change does.

`mnavPolygon_GetArea` reads a polygon's committed area, `mnavNavmesh_GetTier` the navmesh's tier.

## Off-mesh links

An off-mesh link joins two points the ground does not join: a jump, a drop, a climb, a ladder, a door, a teleport, or one of the host's own kinds (6 to 63).

- `mnavStageLink` takes an `mnavLinkDef`: the two ends, how far each may snap, a cost, a kind, and whether it goes both ways. The id comes back at once; the link is added at the next commit.
- At every commit each link's ends snap to the nearest polygon within its radius, so a link attaches when both ends' tiles are loaded and detaches when one leaves. `mnavLink_GetState` says whether it is attached and enabled and where its ends snapped.
- An edge link (`width` above 0) joins two edges rather than two points, such as a long ledge to the ground below it. It is crossed at points spaced no farther apart than the agent's radius, and each crossing takes one of the navmesh def's `limits.links`: a link 16 m wide for agents of 0.5 m takes 33. Size the limit by crossings, not by links.
- `mnavStageLinkRemoval` removes a link; a link staged and not yet committed goes at once.
- Paths list the links they cross, with their kinds, so the host can play the traversal and move the agent itself.

## Generating links

`mnavQuery_GenerateLinks` proposes drops and jumps along the open edges of an `mnavTileRange` of tiles (NULL for every tile), sampled every `spacing` meters, into a caller buffer. A drop lands below the edge, down to `dropMax`, and goes both ways when no deeper than `climbMax`; a jump lands across a gap, up to `jumpMax`. A link is kept only when the navmesh does not already walk there within `detour` times the straight distance, when it is not within `filterDistance` of an earlier one, and when the host's clearance test, if the def has one, passes it. A buffer too short is refused with `mnav_errorCapacity` and holds the first links; the count it gives is room enough for every link, though links past the buffer were not filtered against each other, so a second call with that capacity may keep fewer.

An edge is open where nothing joins it: on a tile side, the parts that no polygon of the tile across joins. A side with no tile across it is not open, since what lies past it is not known, so no link starts there. When a commit adds, replaces or removes a tile, the open edges of the tiles beside it change too. Remove the links generated from the range one tile around it and commit, then generate again for that range; go wider when `jumpMax` is longer than a tile. The order matters: a link still committed is a way the navmesh walks, so generation drops the new link beside it.

The navmesh holds no geometry, so without a clearance test a jump over a wall between two areas the navmesh does not join is proposed too. Give the generator the host's collision test to rule those out, and stage the links worth keeping once generation returns. The test may read the navmesh, such as a ray or a nearest point, with a query context of its own, and may stage a tile or a tile's removal, which changes nothing generation reads. Any other stage call, a commit or destroy call on the navmesh, or any call on the generating context, made from the test is refused with `mnav_errorBusy` and counted as misuse (`mnavNavmesh_GetMisuse`, `mnavQuery_GetMisuse`).
