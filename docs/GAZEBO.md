# Gazebo world and robots

Rover and helicopter models: courtesy NASA/JPL-Caltech (details under "Rover and helicopter").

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
- **A picture of the 3D view** (works under WSL2, where ordinary screenshots of the window can fail): `gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req 'data: "/some/folder"'` saves a PNG there. The world file lists the screenshot plugin for this (worlds made before 2026-11-27 need `make_gazebo_world.py` run again).
- **`gz topic -e -n 1 --json-output`** sometimes crashes on exit when messages arrive quickly, and crashed every time on the joint-state message; `scripts/gz_tools.py` retries and reads joint angles from link poses instead.

## Rover and helicopter

    bash scripts/fetch_models.sh               # NASA/JPL's models, 47 MB download, 65 MB on disk
    python scripts/make_rover_model.py         # data/models/rover/model.sdf
    python scripts/make_helicopter_model.py    # data/models/helicopter/model.sdf
    python scripts/check_rover.py              # flat ground and a bump; --patch landing|rough for terrain
    python scripts/check_helicopter.py

    PYTHONPATH=$PWD/gazebo/systems:$PYTHONPATH gz sim -r data/gazebo/jezero_landing.sdf   # then, in a second terminal:
    python scripts/spawn_robots.py --patch landing     # both robots at the mission start

**Credit.** The shapes are NASA/JPL's Perseverance and Ingenuity models from github.com/nasa-jpl/m2020-urdf-models (commit c422fc6): "Models courtesy of the Mars 2020 Perseverance and Ingenuity teams and URDF conversion by JPL RSVP team. [...] Rover modeling and texturing by Zareh Gorjian." **Courtesy NASA/JPL-Caltech.** That repository has no license file and JPL's image use policy does not mention 3D models, so the files are downloaded by a script and never committed here. This project is not endorsed by NASA or JPL.

**What is NASA's and what is ours.** NASA's files are for looking at: shapes and joint positions, no masses, no collision shapes. `scripts/nasa_urdf.py` reads them; everything physical is ours and is listed, each number with its source or marked as an assumption, in `configs/gazebo_rover.yaml` and `configs/gazebo_helicopter.yaml`.

### Rover

- 15 bodies: chassis (arm, mast and antenna frozen onto it, arm folded by eye), two rockers, two bogies, four steering housings, six wheels. 14 joints.
- Mass 1,025 kg (NASA): wheels 10 kg, steering housings 5 kg, bogies 10 kg, rockers 20 kg each, chassis the remaining 885 kg (the split is our assumption). Each body's mass is spread evenly over a box around its meshes; wheels are solid cylinders.
- Collision shapes: six wheel cylinders (radius 0.2625 m from NASA's 52.5 cm diameter, width 0.33 m measured from the mesh) and one box around the chassis body. The suspension arms have none.
- Motors: a speed command per wheel and an angle command per steering joint (Gazebo's own joint controllers), torque limit 300 N m (assumption). `marsscout.drive.wheel_commands` turns "forward speed + turn rate" into the ten commands: every wheel points and rolls along its own path, so the rover can drive arcs and turn on the spot.
- **Differential.** On the real rover a bar ties the two rockers together so the body pitches by the mean of their angles. Gazebo Harmonic's physics engine rejects the SDF `<mimic>` constraint that would express this, so `gazebo/systems/rocker_differential.py`, a small Gazebo plugin in Python, applies a stiff spring and damper to the sum of the two rocker angles (500,000 N m/rad and 20,000 N m s/rad, our assumption, chosen by test). It needs `gazebo/systems` on `PYTHONPATH` and Gazebo's Python modules (in `ros-jazzy-gz-math-vendor` 0.0.11 or newer; older versions lack `gz.math7`).

Checked on 2026-11-27 with the PGS solver and the calibrated mass height (`results/gazebo/check_rover_*.txt`; first checked 2026-11-26). Speeds are commanded at NASA's top speed, 0.0422 m/s (152 m/h), timed over 30 simulated seconds:

| | flat ground | landing patch | rough patch (11.8° slope) |
|---|---|---|---|
| At rest: sum of the two rocker angles (0 for a perfect differential) | 0.08° | 0.08° | 0.08° |
| At rest: wheel bottoms above the ground | 0 mm | −9 to 4 mm | 7 to 25 mm |
| Straight, 0.0422 m/s commanded | 0.0422 m/s | 0.0424 m/s | 0.0419 m/s |
| Left arc of 5 m, 0.0211 m/s and 0.00422 rad/s commanded | 0.0208 m/s, 0.00417 rad/s | 0.0213 m/s, 0.00418 rad/s | 0.0197 m/s, 0.00450 rad/s |
| Turn on the spot, 0.02652 rad/s commanded | 0.02743 rad/s | 0.02897 rad/s | 0.02444 rad/s |

With the left front wheel on a 0.15 m bump the rockers settle at −2.64° and +2.72° and the body pitches by 2.64°: the two sides flex in opposite directions, as with the real differential. The wheel gap on the slope is partly geometry (the contact point of a wheel on a slope is not straight below its axle).

**Tilt (2026-11-27, `python scripts/check_rover.py --tilt` → `results/gazebo/check_rover_tilt.txt`).** The rover stands with braked wheels while gravity is turned by the tilt angle, which loads it like a tilted plane. Once on plain ground, and once against a low rail on the downhill side, where it cannot slide and only tipping is left:

| Downhill direction | Plain ground: stays put up to | Against a rail: stays put up to | Then tips at |
|---|---|---|---|
| nose up, as when climbing | 41.1° | 45.4° | 45.8° |
| nose down | 39.9° | 61.0° | 61.4° |
| left side down | 39.1° | 49.7° | 50.1° |

NASA states that Perseverance is "designed to withstand a 45-degree tilt in any direction without tipping over" ("Perseverance Rover Components", science.nasa.gov). **The height of the chassis' mass, 0.98 m, is calibrated to that figure**: NASA publishes no centre of mass, and with the mass at the middle of the body box (1.20 m, our first assumption) the model tipped backwards at 31°. Against a rail the nose-up tip angle was 31.2° at 1.20 m, 36.9° at 1.10 m, 40.6° at 1.05 m, 44.2° at 1.00 m and 48.7° at 0.95 m (one-off runs of the same test on copies of the model); at 0.98 m it holds 45° in the weakest direction (at 1.00 m it does not). What tips first is the body with the rockers, pivoting backwards about the two bogie pivots (0.66 m above the ground, 0.45 m behind the middle), not the whole rover about its rear wheels.

On plain ground the rover starts to move at about 40°, below the 45° that friction 1 would give a rigid block. This was not examined further; a likely reason is that the free suspension pivots shift load between the wheels as they brake.

**The contact solver matters.** With the physics engine's default solver (DART's Dantzig) the standing rover slid at 29° nose down and 35° sideways, with its suspension unnaturally level; raising friction or motor torque changed nothing, a plain box held to 45°, and the rover with all joints welded held 40°. With the engine's other solver (PGS) it holds, and the bogies swing by 1.8° as the load shifts. All worlds therefore use PGS (`scripts/gz_tools.py`, `PHYSICS`); no friction or torque value was changed.

Driving re-checked with this solver and mass height (same table as above, `results/gazebo/check_rover_*.txt`, 2026-11-27): straight 0.0422 / 0.0424 / 0.0419 m/s on flat ground / landing / rough for 0.0422 commanded; turn on the spot 0.02743 / 0.02897 / 0.02444 rad/s for 0.02652 commanded, i.e. 3 % and 9 % fast and 8 % slow. The command assumes each wheel touches the ground on its centre line; the wheels are 0.33 m wide, 15 % of their distance from the rover's middle, so where along its width a wheel actually bears changes the turn. Not examined further.

The wheel bottoms' gaps on sloping ground (7–25 mm on the rough patch at rest) are what a rigid cylinder gives: on the 11–14° slopes under the wheels the axle stands 5–8 mm higher over the ground straight below it than on flat ground, and a 0.33 m wide wheel on a cross slope rests on its uphill edge (up to 38 mm at 13°), while the check measures the ground at one point under the axle.

Not modelled: wheel slip and sinkage (rigid wheels with friction 1 on rigid ground), grousers, motor dynamics, the real mass distribution.

### Helicopter

Kinematic, as in the core library: gravity is off for it, it has no collision shapes, and it stays wherever Gazebo's `set_pose` service puts it. Its origin is at its feet. Only the two rotors move, for looks, at 20 rad/s (far slower than a real rotor, so that the blades are visible). Mass 1.8 kg (NASA); the body is given a very large moment of inertia because with a realistic one the spinning rotors slowly turned it the other way (measured). Checked (`results/gazebo/check_helicopter.txt`): 0.00 mm from where it was put after 20 s, with and without the rotors turning, heading unchanged.

### Speed

The rover's physics alone ran at about 0.6 simulated seconds per real second with Gazebo's default 1 ms steps, and at 2.6 with 4 ms steps (one-off measurement on flat ground, no window; the differential plugin made no measurable difference). With the window open on the graphics card: 0.75.

## WSL2 note

Under WSL2 Gazebo drew with the CPU (`llvmpipe`) until these were set; with them it used the graphics card:

    export GALLIUM_DRIVER=d3d12
    export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
