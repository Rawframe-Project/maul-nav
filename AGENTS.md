# Maul Nav

A C library of game navigation: navmesh and flight volume baking, a tile format, path and spatial queries, corridors, off-mesh links, flow fields, and ORCA avoidance that needs no navmesh. [overview.md](docs/internals/overview.md) explains how the parts fit, and [maul-conventions.md](docs/internals/maul-conventions.md) has the Maul family's rules. Tests, documentation and pull requests follow the [repository standard](https://github.com/Rawframe-Project/.github/blob/main/docs/repository-standard.md).

It never compromises on:

1. **Same bits everywhere:** tiles, queries, corridors, flow fields and avoidance, at any worker count ([determinism.md](docs/internals/determinism.md)).
2. **Hostile input.** Every argument, triangle and tile byte is refused with a status in every build.
3. **Bounded work.** Every search and bake has a named limit; reaching it is a typed result, never a silent cut. Queries never allocate.
4. **The host owns the world.** No threads, clock or entities: the library returns paths and velocities.

## Commands

```sh
tools/check.sh quick            # what the pre-push hook runs; builds nothing
tools/check.sh changed          # adds clang-tidy, the ASan build and the suites a change reaches
tools/check.sh pr               # what the pull request check runs; full goes further
cmake --preset linux-clang-20-asan && cmake --build --preset linux-clang-20-asan
ctest --preset linux-clang-20-asan -L corridor   # one suite: test/test_<label>.c
tools/fuzz.sh build out/fuzz && tools/fuzz.sh run out/fuzz 30 4   # every fuzz target, 30 s each
```

CI is the full check: before a push, run the tests the change reaches, not a whole tier.

## What to know before a change

- **A moved golden hash is a change of results.** Find out why; change the constant only when it is meant, and say so in the pull request.
- **Formats no longer change.** New tile data is a new optional field with a new tag: the reader gives an absent one its default, and the writer leaves out a default. A 1.z library reads every tile a 1.y wrote.
- **Stored tiles.** `test/stored_format1.h` never changes. `test/stored_tiles.h` is regenerated (`test_stored --write`) only to add a scene, with the existing tiles byte-identical.
- **Bake generations.** `MNAV_BAKE_GENERATOR` or `MNAV_FLIGHT_GENERATOR` rises in the pull request that changes the bytes a bake writes for the same input.
- **Ties** are broken by a stable key the function documents, never by order, address or hash iteration. Bake stages after rasterization use integers.
- **Defs.** Every def starts with its cookie, checked first; the root defs carry `MNAV_ABI_VERSION` second.
- **Limits are API.** One is checked before work starts, and its memory is taken when the object is made.
- **Avoidance, grid flow fields and steering** reach no navmesh module.
- **Shared family files.** A file that also exists under `maul/files/` in the organization's `.github` repository, or that `maul/libraries.txt` there names for this library, is synced from it. Change it there first.

## Testing

- A query golden runs on stored tiles (`LoadWorldTiles`), never on a fresh bake. New behavior gets an exact check of its own, not another hash.
- Reuse the scenes in `test/world.h` and the headers beside it. A large scene is labeled `nightly`; a slow sweep keeps a dense form (`maul_add_dense`).
- Input that could be read past its end goes in a heap allocation of exactly its length, so AddressSanitizer sees an overread.

## Pull requests

Scopes: `bake`, `format`, `cache`, `navmesh`, `links`, `query`, `corridor`, `hierarchy`, `flow`, `avoidance`, `flight`, `debug`, `samples`, `build`, `bench`, `family`.

A change of results (tile bytes, paths, velocities) says which and why. A change meant for speed gives numbers before and after from one machine.
