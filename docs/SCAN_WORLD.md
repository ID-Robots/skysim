# A textured scan as a place in skysim

`tools/cooker/scan_world.py` turns a survey's textured 3D model (OpenDroneMap's GLB) into a tiles
directory in one command (TASK-4134). For every 250 m tile the scan touches it writes three
separate things, in one frame and with one ground height:

| File | What it is | Who reads it |
| --- | --- | --- |
| `scan_NAME.visual` | the scan's own triangles with its photo texture | the simulated camera |
| `scan_NAME.jshape` | a solid mesh of what stands above the ground | physics, like any tile |
| `scan_NAME.ground` | the ground as a height grid | physics and the camera |

`index.json` lists the `.jshape` files as it does for any world, and `scans.json` describes the
scans for tools. All of them lie side by side in the tiles directory.

## The command

```bash
cmake --build build --target tile_cooker
python3 tools/cooker/scan_world.py MODEL OUT --origin LAT,LON
```

`MODEL` is an ODM project directory, NodeODM's `all.zip`, or a `.glb` / `.obj` file: everything
`scan_tiles.py --scan` takes. (Of a project that has both, the GLB is read.) `OUT` is the finished tiles directory, ready for `skysim --tiles OUT`.

| Option | Default | Meaning |
| --- | --- | --- |
| `--origin LAT,LON[,ZONE]` | `coords.txt` beside the model | where the model's (0, 0) is, e.g. the gateway's `model_origin` |
| `--anchor LAT,LON[,ALT]` | `--buildings`' anchor, else the scan's origin | the world's origin: the SITL `--home` |
| `--texel-cm CM` | 5 | texture resolution, centimetres per texel; never sharper than the source page |
| `--buildings DIR` | none | `osm_buildings.py` output: its prisms are kept outside the scan and dropped inside its coverage |
| `--id ID` | the model's file name (a project's directory name) | the scan's id, at most 63 of `A-Z a-z 0-9 . _ -` |
| `--ground-z Z` | found from the scan | the model height that becomes z = 0 |
| `--tile-cooker PATH` | `build/tile_cooker` | the C++ half of the cook |

A value that starts with a minus sign needs the `=` form: `--origin=-LAT,LON`.

The command prints the triangle counts, the texel counts and the memory the texture takes when it
is loaded with its mip levels. Cooking into the same directory again first removes what an earlier
cook left there: `index.json`, `scans.json`, `*.jshape`, `scan_*.visual` and `scan_*.ground`.

A GLB with Draco-compressed primitives needs the DracoPy package, and numpy, which it does not bring
along: `pip install DracoPy numpy`. Compressed and plain primitives may be mixed in one file. A scan
without a texture, and any OBJ, is cooked exactly as `scan_tiles.py` followed by `tile_cooker` cooks
it: collision tiles only, no scan files.

## What the cook does

1. **Clean.** Vertices are welded by position across all primitives (2 cm, which covers Draco's
   rounding), and connected pieces of fewer than 50 triangles are dropped from all three outputs.
   A mesh that is inside out is turned over whole.
2. **Ground height.** The height below which a fifth of the level, upward-facing surface lies
   becomes z = 0, as in `scan_tiles.py`. The ground keeps its relief about that height.
3. **Ground grid.** The lowest upward-facing surface is sampled on the grid, whatever stands on it
   is filtered out by its height and its steep sides, and the gaps (under buildings and trees, and
   holes up to 10 m wide) are closed by a smooth continuation of the ground around them. On the
   scan's rim, where one side of a thing is missing, a raised patch of up to 1000 m² counts as the
   end of a roof and a larger one as a terrace.
4. **Solid mesh.** What reaches 0.5 m or more above that ground, with its walls down to their foot,
   simplified by edge collapse. No source vertex ends up more than 15 cm from the result, so flat
   walls and roofs become a few flat triangles and their edges stay sharp. The winding is outward.
5. **Visual mesh.** Every triangle left after cleaning, not simplified. Its texture is cut out of
   the source pages piece by piece, scaled down to `--texel-cm` with an area filter and packed into
   new pages. One source page is decoded at a time: a model of 320 000 triangles and 676 million
   source texels cooks in about half a minute of processor time and 440 MB of memory.

## Format, version 1

Little-endian throughout, no padding between fields. Positions are metres in the world's NED frame
about the anchor (north, east, down). Heights are metres **up** from z = 0, so a height h is at
down = -h.

`NAME` is `<id>_<i>_<j>`: `i` counts tiles eastward and `j` northward from the anchor, tile (i, j)
covering east `i*T .. (i+1)*T` and north `j*T .. (j+1)*T` with tile size T (250 m). A negative
number is written with an `m`, as in `tile_name()`: tile (-1, 2) of scan `yard` is `yard_m1_2`.

Every tile that holds a visual triangle has a `.visual` and a `.ground` file. It has a `.jshape`
file only if something stands above the ground there: a scan of bare ground has none, and an
`index.json` that lists no tile. The simulator takes that for a world as long as a `.ground` or a
`.visual` lies beside it.

The CRC-32 at the end of both files is the usual one (zlib's `crc32`, polynomial 0xEDB88320) over
every byte before it.

### `scan_NAME.ground`

| Field | Type | Meaning |
| --- | --- | --- |
| magic | 4 bytes | `SKYG` |
| version | u32 | 1 |
| id | char[64] | the scan's id, filled up with zero bytes |
| north0 | f64 | north of row 0 |
| east0 | f64 | east of column 0 |
| step | f32 | distance between samples, metres (0.5) |
| rows | u32 | samples northward |
| cols | u32 | samples eastward |
| heights | f32 × rows × cols | row by row; NaN = no scanned ground there |
| crc | u32 | CRC-32 of every byte before it |

Sample (r, c) is at north `north0 + r*step`, east `east0 + c*step`, and is number `r*cols + c`. The
grid covers its whole tile, both edges included (501 × 501 samples for 250 m), so the last row or
column of a tile repeats the first of its neighbour, bit for bit. The surface between four samples
is not fixed by the format; they are close enough for bilinear and for two triangles to agree.

### `scan_NAME.visual`

| Field | Type | Meaning |
| --- | --- | --- |
| magic | 4 bytes | `SKYV` |
| version | u32 | 1 |
| id | char[64] | the scan's id, filled up with zero bytes |
| cm_per_texel | f32 | the texture's mean resolution in this tile: the side of a square of surface that has one texel |
| vertices | u32 | number of vertices |
| triangles | u32 | number of triangles |
| pages | u32 | number of texture pages |
| vertex, × vertices | f32 north, east, down, u, v | 20 bytes each |
| triangle, × triangles | u32 a, b, c, page | 16 bytes each |
| page, × pages | see below | |
| crc | u32 | CRC-32 of every byte before it |

A page is:

| Field | Type | Meaning |
| --- | --- | --- |
| width, height | u32, u32 | size of level 0 in texels |
| levels | u32 | number of mip levels, at least 1 |
| level, × levels | u32 byte count, then that many bytes | one JPEG (8-bit RGB); level k is `width >> k` by `height >> k` |

- `u` and `v` run from 0 to 1 over the page, `u` to the right and `v` **from the top down**. The
  centre of texel (x, y) of a level is at `u = (x + 0.5) / width`, `v = (y + 0.5) / height` with
  that level's own width and height. They are never outside 0..1.
- A triangle belongs whole to the tile that holds its centroid, so it can reach a little way over
  the tile's border and neighbouring tiles meet without a crack.
- `a, b, c` run counter-clockwise seen from outside: `(b - a) × (c - a)`, in (north, east, down)
  components, points out of the surface into the air.
- `width` and `height` are multiples of `2^(levels - 1)`, so each level is exactly half the last. A
  page is at most 4096 texels a side unless a single piece of texture is larger.
- Texture pieces are padded with their own colours. A bilinear read at any uv of a triangle, on any
  level in the file, touches no other piece. The levels go down to about 80 cm per texel (5 levels
  at 5 cm, 3 at 28 cm); there is no coarser level, because pieces would run into each other there.
- The colours are the photos' own, sunlight and shadows included (sRGB, as in the source page).

`cm_per_texel` is what the tile really has. It is the requested `--texel-cm` where the source is
that sharp, and the source's own resolution where it is coarser. Texture memory for a page of
8-bit RGB is `width * height * 3` bytes for level 0 and a third more for the levels below. A built-up
site takes roughly 60 MB per hectare loaded at 5 cm per texel and a quarter of that at 10 cm.

### `scan_NAME.jshape`

A Jolt `MeshShape` in the same form as every other tile, listed in `index.json` with its bounds.
Its name starts with `scan_`; the map's own tiles are named `tile_...`.

### `scans.json`

For tools (which scans does this world hold, and where); the simulator does not need it.

```json
{
  "version": 1,
  "scans": [
    {
      "id": "yard",
      "bounds_ned": {"min": [-40.0, -30.0, -12.5], "max": [40.0, 30.0, 0.8]},
      "cm_per_texel": 5.0,
      "tiles": ["yard_m1_m1", "yard_m1_0", "yard_0_m1", "yard_0_0"]
    }
  ]
}
```

`bounds_ned` holds the visual mesh; `cm_per_texel` is the mean over the whole scan; `tiles` are the
`NAME`s, so tile files are `scan_<name>.visual` and `scan_<name>.ground`.

## Where the photo has a hole

The ground grid closes the holes a reconstruction leaves, up to 10 m wide, so a drone can land there.
The camera shows that same ground, at the grid's height, wherever no photo surface lies within 0.3 m
above the grid or below it. That is also the case under a roof or a tree, where it is seen only
through a wall the model does not have. Its colours are those of the ground the photo shows round it,
a mean every 2 m: smooth, with no detail. At its rim it meets the photo. A hole the grid does not close
is the plane z = 0 to both.

## Limits

- One scan per command; a second cook into the same directory replaces the first.
- A photogrammetry mesh is an open surface. A wall no camera saw is missing from the picture and
  from the solid mesh alike.
- Things lower than about half a metre (kerbs, low hedges) are visible but not solid, unless the
  ground grid itself carries them.
- Large, low, smooth rises are kept as ground. A platform with steep sides is a solid thing, so a
  touch on it counts as one on a building.
- Where a reconstruction sags at its rim, over more than a couple of metres, the ground grid sags
  with it, as the picture does.
- Water, glass and other surfaces a reconstruction gets wrong are as wrong here as in the model.
