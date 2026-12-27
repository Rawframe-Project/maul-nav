<h1 align="center">Maul Nav</h1>

<p align="center"><b>Pathfinding and crowds for games, the same to the last bit on every machine.</b><br>
Give it your level's triangles. Get back paths, corners and velocities.<br>
Written in C. No dependencies. MIT.</p>

<p align="center">
<a href="https://github.com/Rawframe-Project/maul-nav/actions/workflows/ci.yml"><img src="https://github.com/Rawframe-Project/maul-nav/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
<a href="https://github.com/Rawframe-Project/maul-nav/releases"><img src="https://img.shields.io/github/v/release/Rawframe-Project/maul-nav?color=ff7a1a" alt="Release"></a>
<a href="LICENSE"><img src="https://img.shields.io/github/license/Rawframe-Project/maul-nav?color=565d65" alt="License: MIT"></a>
<a href="https://scorecard.dev/viewer/?uri=github.com/Rawframe-Project/maul-nav"><img src="https://api.scorecard.dev/projects/github.com/Rawframe-Project/maul-nav/badge" alt="OpenSSF Scorecard"></a>
</p>

<p align="center"><img src="docs/media/reroute.webp" width="100%" alt="A concrete station at night, seen from above. Hundreds of people walk through three gates in a wall, against cold light. A steel plate drops into the middle gate, thin orange lines on the floor show everyone's new way, and the crowd flows to the other two gates until the plate lifts."></p>

<p align="center"><a href="docs/user/getting-started.md">Get started</a> · <a href="docs/README.md">Documentation</a> · <a href="https://rawframe-project.github.io/maul-nav/api.html">API reference</a></p>

A steel plate drops into the busiest gate of a station. Maul Nav rebuilds the 4 map tiles around it, and all 176 people whose way it cut have a new one in the same tick, drawn on the floor in orange. Every way and every step comes from the library, on a navmesh baked from the walls in the picture. The program around it decides who enters when, and lets anyone held up step to the side. Blender draws the run and adds the bodies and their gait.

## What one millimeter does

<img src="docs/media/same-bits.webp" width="100%" alt="Three copies of a crowded crossing, seen from high above. The first two, on one worker and on eight, stay identical. In the third, where one person started a millimeter to the side, people turn orange as they leave the places they had in the first.">

Three runs of one crowd. The first uses one worker. The second uses eight and gets the people in a shuffled order: everyone walks in the same place, and the two hashes agree at every tick. In the third, one person was moved by 1 mm. People turn orange when they are more than 25 cm from where they walk in the first run, and after 10 seconds that is 208 of 281. The library computed every step, and Blender drew the three crossings.

Crowds are that sensitive, so two machines agree only if every bit agrees. With Maul Nav they do. A server and its clients agree on every path without sending any, a replay stays true, and a bug happens again when you ask it to.

## See it move

<table>
<tr>
<td width="50%"><img src="docs/media/avoidance.webp" width="100%" alt="Two groups of 54 dots, white and orange, walk straight at each other. They form lanes, pass through and come out on the other side in order. A counter of collisions stays at 0."><br><b>Avoidance.</b> Agents steer around each other and around walls. It works without a navmesh too.</td>
<td width="50%"><img src="docs/media/flow-field.webp" width="100%" alt="A map from above, full of small arrows that all point the way to an orange square. The square jumps to a new place, most arrows turn and light up orange, and a crowd of 120 white dots follows them."><br><b>Flow fields.</b> One search points every cell to the goal, for a crowd of any size. When the goal moves, the field is repaired to match.</td>
</tr>
<tr>
<td width="50%"><img src="docs/media/jumps.webp" width="100%" alt="Rooftops at different heights with gaps between them. Orange arcs mark the 45 places to jump across or climb down, and white figures leap along them from roof to roof."><br><b>Jumps and drops.</b> The library finds the places to jump across or climb down. Ladders, doors and teleports are placed by hand.</td>
<td width="50%"><img src="docs/media/fliers.webp" width="100%" alt="Paper planes cross a dark course. An orange line shows the way of one of them: over a wall, under a bridge and past a tower, 46 meters long."><br><b>Fliers.</b> Paths through open air or water: over a wall, under a bridge, around a tower.</td>
</tr>
</table>

The ways and steps in these four come from the library, and a small program drew them.

## From triangles to a path

<img src="docs/media/path.svg" width="100%" alt="The station from overhead in three steps: its walls and benches, 158 triangles; the navmesh baked from them, 122 polygons; and a path of 26.9 meters through the middle gate.">

A navmesh is the map an agent thinks with: the ground it can stand on, cut into simple polygons. Maul Nav bakes it from the triangles, terrains or 2D outlines you already have. Each tile bakes on its own, so a level spreads over all your worker threads, and a change rebuilds only the tiles it reaches.

```c
// Bake one tile of the level and load it.
bool ok = mnavBaker_BakeTile(baker, &input, 0, 0, NULL) == mnav_success &&
          mnavBaker_CopyTile(baker, bytes, capacity, &size) == mnav_success &&
          mnavNavmesh_StageTile(navmesh, bytes, size).result == mnav_success &&
          mnavNavmesh_Commit(navmesh) == mnav_success;

// Snap both ends to the ground and ask for the way.
mnavNearest a, b;
mnavPath path;
const mnavVec3 reach = {1.0f, 2.0f, 1.0f};
ok = ok && mnavNavmesh_FindNearest(navmesh, start, reach, NULL, &a) == mnav_success &&
     mnavNavmesh_FindNearest(navmesh, goal, reach, NULL, &b) == mnav_success &&
     mnavQuery_FindPath(query, navmesh, a.polygon, a.point, b.polygon, b.point, NULL, &path) ==
         mnav_success;
// path.points holds the corners, path.length the meters.
```

[Getting started](docs/user/getting-started.md) builds this up step by step, and [`samples/walk.c`](samples/walk.c) is a complete program. For a crowd, see [Crowds](docs/user/crowds.md); for a gate that drops, [Obstacles](docs/user/baking.md#obstacles).

## Quick start

You need CMake 3.25 and GCC 14, Clang 19, Apple Clang, or `clang-cl` on Windows. Ubuntu 24.04 comes with GCC 13, which the build refuses, so install a newer one first: `sudo apt install git cmake gcc-14`, then `export CC=gcc-14`.

```sh
git clone https://github.com/Rawframe-Project/maul-nav.git
cd maul-nav
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
./build/sample_walk
cmake --install build --prefix /path/to/prefix
```

On Windows, add `-T ClangCL` to the first `cmake` line, `--config Release` to the other two and `-C Release` to `ctest`; the sample is then `build/Release/sample_walk.exe`. Visual Studio needs its component "C++ Clang tools for Windows" for that.

If a `build/` folder was already configured with GCC 13, delete it first; it keeps the old compiler.

```cmake
find_package(maul-nav REQUIRED CONFIG)
target_link_libraries(game PRIVATE maul-nav::maul-nav)
```

pkg-config knows it as `maul-nav`. Your own code can be C17 or C++17.

**Platforms:** Linux on x86-64 and arm64, macOS, Windows, and the web through Emscripten. CI builds and tests each one.

## Maul Nav or Recast?

[Recast and Detour](https://github.com/recastnavigation/recastnavigation/tree/9f4ce64458dfae86e1239c525ddc219c4e9e06f1) set the standard for navmeshes in games, and Maul Nav follows the same idea: turn triangles into voxels, then voxels into polygons. The comparison is with their commit `9f4ce64`, which is newer than release 1.6.0.

| Choose Maul Nav if you need | Choose Recast and Detour if you need |
|---|---|
| The same result on every platform, compiler and worker count, bit for bit | The library behind navigation in Unity, Unreal, Godot and O3DE |
| Flight volumes and flow fields next to the navmesh | A demo app to load a level and tune the bake by eye |
| A C API with a named limit on every search | Source that builds with a C++98 compiler |

Detour's search is still a little faster, and Maul Nav's paths come out slightly shorter; [how the search works](docs/internals/queries.md#the-a-search) has the measurements and the reason. CI also bakes four scenes with both libraries and checks that agents can reach the same places by paths of matching length.

## What is inside

- **Baking**: triangle meshes, terrains and 2D outlines, shaped by include, exclude and area volumes.
- **Tiles**: load and unload while the game runs. An obstacle rebuilds a tile in half to two thirds of the time of a bake. Changes apply all at once, and a damaged file is refused with the place of the fault.
- **Paths**: A*, exact shortest paths, searches spread over frames, long paths over a hierarchy of tiles, tile-map grids, and your own graphs of roads or rooms.
- **Questions**: nearest points, rays, walls, random points and moves along the surface.
- **Agents**: path corridors, steering, and links for jumps, drops, ladders, doors, teleports or your own kinds.
- **Crowds**: ORCA avoidance on the ground and in space, and flow fields over grids and navmeshes.
- **Fliers**: sparse voxel octree tiles with any-angle paths, rays and nearest open points.
- **Debug drawing**: plain vertices and indices for any renderer.

The library starts no threads, keeps no clock and never moves your agents: it answers, and your game acts. A search never allocates memory.

## Learn more

[Getting started](docs/user/getting-started.md) · [Baking](docs/user/baking.md) · [Paths](docs/user/paths.md) · [Crowds](docs/user/crowds.md) · [Flight](docs/user/flight.md) · [How it works](docs/internals/overview.md) · [How determinism works](docs/internals/determinism.md) · [Developing it](docs/operations/development.md) · [Changelog](CHANGELOG.md)

Maul Nav belongs to the Maul family of standalone C libraries. [Maul2D](https://github.com/Rawframe-Project/maul2d) and [Maul3D](https://github.com/Rawframe-Project/maul3d) do the same for physics.

## Stable API

Maul Nav is at 1.x: a program that builds against one release builds against every later one, and later releases read the tiles earlier ones wrote. The [changelog](CHANGELOG.md) says when a release changes results.

## Contributing

Issues are welcome. Pull requests are accepted for issues a maintainer has approved; see [CONTRIBUTING.md](https://github.com/Rawframe-Project/.github/blob/main/CONTRIBUTING.md). Maul Nav is developed with AI coding agents, directed and reviewed by its maintainers; outside contributions follow the [AI policy](https://github.com/Rawframe-Project/.github/blob/main/AI_POLICY.md).

## License

Maul Nav is under the [MIT license](LICENSE). Some of its source files are altered versions of other projects' code and stay under those projects' licenses too. Each says at its top what is theirs and what is ours:

- The avoidance follows [RVO2](https://github.com/snape/RVO2) and [RVO2-3D](https://github.com/snape/RVO2-3D), copyright 2008 University of North Carolina at Chapel Hill, under the [Apache License 2.0](LICENSES/Apache-2.0-rvo2.txt).
- Most stages of the navmesh bake, the straight path, the walk along the surface, the corridor, the wall search, steering and the polygon tree follow [Recast and Detour](https://github.com/recastnavigation/recastnavigation), copyright 2009-2010 Mikko Mononen, under the [zlib license](LICENSES/Zlib-recastnavigation.txt).

If you pass the library on, as source or inside a program, pass on `LICENSE` and the two texts in [LICENSES/](LICENSES) with it. An installed package has all three in `share/licenses/maul-nav/`.
