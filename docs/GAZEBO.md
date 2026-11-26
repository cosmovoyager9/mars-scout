# Gazebo world

The Jezero terrain as a Gazebo Harmonic world with Mars gravity (3.71 m/s²), built from the same 1 m grid the planner uses. Tested with ROS 2 Jazzy's Gazebo (Gazebo Sim 8.15.0) in WSL2.

    python scripts/make_gazebo_world.py --patch landing    # or --patch rough
    gz sim data/gazebo/jezero_landing.sdf
    python scripts/check_gazebo_world.py --patch landing   # does Gazebo's ground match the DEM?

`make_gazebo_world.py` fills in `gazebo/jezero_world.sdf.template` and writes, into `data/gazebo/` (not committed):

- `jezero_<patch>.sdf`: the world;
- `jezero_<patch>_heightmap.png`: the terrain as a 16-bit greyscale image, one pixel per 1 m cell;
- `jezero_<patch>_ground.png`: the ground's colour picture, made from the heights alone (4096 × 4096 pixels, two per metre): a brown of our choosing, shaded the way the world's sun lights each slope (a hillshade), darkened by up to 40 % as the slope approaches the rover's 30° limit, with a little random mottling. It is not Mars imagery;
- `flat_normal.png`: a flat normal map, which Gazebo requires.

## Frame

x east, y north, z up, in metres. The origin is the middle pixel of the heightmap and z = 0 is the lowest point of the patch. `marsscout.heightmap` converts between grid cells and this frame (`Heightmap.to_world`, `Heightmap.to_grid`).

| Patch | Terrain covers | z = 0 is DEM height | Relief | Height step of the image |
|---|---|---|---|---|
| landing | x −1024 to 872 m, y −975 to 1024 m | −2604.88 m | 60.14 m | 0.9 mm |
| rough | x −1024 to 871 m, y −975 to 1024 m | −2407.58 m | 409.98 m | 6.3 mm |

Gazebo's terrain renderer needs a square image of 2ⁿ + 1 pixels, so the 2000 × 1897 cell grid is padded to 2049 × 2049 by repeating its south and east edges. The padding (east of the x limit, south of the y limit above) is not real terrain.

## Checked against the DEM

`check_gazebo_world.py` runs Gazebo without a window and compares it with the heightmap. Results of 2026-11-26 (`results/gazebo/check.txt`):

| | landing | rough |
|---|---|---|
| Gravity from a falling box | 3.711 m/s² | 3.711 m/s² |
| Physics: 20 boxes at rest, box minus DEM surface | mean +0.0 mm, worst 2.9 mm | mean −0.1 mm, worst 4.4 mm |
| Rendering: 4 depth cameras, seen minus DEM (rms per camera) | 0.9–1.4 mm | 1.7–2.5 mm |
| Rendering: worst single pixel | 14.3 mm | 36.0 mm |

Both comparisons are against the 16-bit image; the image itself is within half a height step of the DEM (a unit test checks this). The box positions are random, so a flipped or shifted terrain would show up as errors of metres.

## Gazebo quirks the world file works around

Found by test on Gazebo Sim 8.15.0; each one otherwise breaks the world or shifts the ground:

- **Physics and renderer size the terrain differently.** For an image of N pixels and `<size>` S, the physics engine spaces the pixels S/N apart and the renderer S/(N−1). With the same `<size>` in both, the collision surface is shrunk towards the centre by up to half a cell at the edges. The world gives the collision N metres and the visual N−1 metres, so both use 1 m cells.
- **No offsets.** The physics engine ignores a heightmap's `<pos>`, and the renderer ignores the model's `<pose>`, so neither can move the terrain consistently. The terrain stays centred on the origin.
- **Texture orientation.** A texture as wide as the terrain is laid on it once with the picture's top edge north and left edge west (checked with a four-colour test picture seen from above).
- **A texture is required.** Without a `<texture>` the renderer's shader fails to compile and Gazebo crashes when it draws in colour; without a `<normal>` map inside it the world does not load.
- **The window's starting camera** can only be set through the window's plugin list, which is why the world file contains one.

## WSL2 note

Under WSL2 Gazebo drew with the CPU (`llvmpipe`) until these were set; with them it used the graphics card:

    export GALLIUM_DRIVER=d3d12
    export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
