# Vision → navigation: perception bridge

The vision module (Millicent) only answers "what colour and shape of thing is in the image, and where". Turning these detections into targets the scheduler can use is done by the `perception_bridge` node:

```
Camera detections /perception/detections (DetectionArray: HSV colour, position relative to the robot, shape)
   │  colour grouping (colour.py) + TF: into the map frame (at the image capture time)
   ▼
Tracking (tracking.py): merges repeated detections into one stable ID, filters false detections, blocks already in a bin, the block being held
   │
   ▼
Parking pose (approach.py): satisfies RQ1.2.1 / RQ1.3.1 (object ≤ 250 mm from the arm base)
   │
   ▼
/task_scheduler/submit_target (blocks), /task_scheduler/register_bin (bins)
```

## Output format of the vision module (Millicent, 2026-11-04)

Her design (per object):

```
{ color: {h, s, v}, position: {x, y, z}, type: "Pyramid" | "Cuboid" | "Cube" | "Sphere" }
x, y, z relative to the robot centre
```

The matching ROS interface is in `leo_task_interfaces`; it has the same structure as her design with one header added:

```
# DetectionArray.msg   topic /perception/detections, one message per frame
std_msgs/Header header          # frame_id: frame of the positions (default base_link); stamp: image capture time
Detection[] detections

# Detection.msg
HSV color                       # float32 h, s, v (default OpenCV ranges: h 0–180, s/v 0–255)
geometry_msgs/Point position    # relative to the robot centre, in m
string type                     # shape; bins use "Bin" (configurable in the bin_types parameter)
```

How the bridge uses her fields:

| Her field | Handling |
| --- | --- |
| `color` (HSV) | Grouped by hue automatically (`colour.py`): hues within `hue_tolerance` form one colour, labelled like `hue_014`. A block first goes to the bin of the same group; **when block and bin end up in different groups** (the code does not depend on specific colours; a matte bin's hue can shift by more than 10 under other lighting, and a white block's bin may be seen as grey), they are matched by **colour similarity**, see below. Grouping uses hue only, because saturation and brightness change a lot with lighting and material (matte bins, glossy blocks); objects with too little saturation are classed as white / grey / black |
| `position` | Transformed into the map frame with TF, using the frame and time in the header |
| `type` | Types in `bin_types` are bins, everything else is a block; a block's shape is passed all the way to the arm (`Target.shape`), which may use it for grasping |

### To confirm (2026-11-04: timestamp added, confidence not used)

### How blocks and bins are paired (colours chosen as red, green and blue, but the code does not depend on specific colours)

The team has chosen red, green and blue blocks, but the code has no colour list and no fixed thresholds for these three colours. So pairing still works when lighting shifts all colours, and changing the colours later needs no code change. The code also handles white, black, or two fairly similar colours (e.g. orange and yellow, blue and purple, which may fall into the same hue group). Pairing does not rely on colour names; it works like this:

1. **Objects are told apart by position**: each block and bin is merged into one target by **position** (within 0.3 m for blocks, 0.2 m for bins), so two bins of similar colour are never merged. Each detection also gets a hue-group label (`hue_105`, `white`, etc.); labels occasionally flip (e.g. white / grey), so the most frequent one is used.
2. **Average colour**: the bridge keeps an average colour for each block and bin: hue for chromatic colours, brightness for white / grey / black.
3. **One bin per block**:
   - All three bins seen (`expected_bins: 3`): among all one-to-one pairings, pick the one with the smallest total colour difference;
   - Not all seen yet: pair early only when it is clear, i.e. this is the only bin in the same hue group and the colour difference is ≤ `bin_match_max_distance` (0.25), or the colour difference is ≤ `bin_match_sure_distance` (0.08, about 7 in hue). Otherwise wait; the robot turns on the spot in the start area until it has seen all bins, then pairs.
4. **How the scheduler learns it**: each block's "colour" field is simply its ID (e.g. `hue_021_1`), and the paired bin is registered under the same ID (the log shows `bin_2 (as hue_021_1)`). The scheduler still matches by name and needs no change.

The offline tests ran full missions with random colours: bin hue offsets up to ±10, darker and paler bins, white blocks; 20 runs each in the square and irregular arenas, all delivered correctly. There are also dedicated tests for white + black blocks, orange and yellow in one group, and red across 0/180. Before this change, about a third of the runs failed with ±10 hue offsets, and most failed with a white block (`tests/test_unknown_colours.py`).

Still not possible: two blocks of almost the same colour (hue difference smaller than the bins' own offsets). Then nothing can tell them apart; vision would have to provide more reliable colours, or another feature such as shape.

Check the frames and colour ranges together during the first test on the robot: with the robot standing still, put a block 1 m straight ahead and check that the position and colour group in the bridge's log make sense; then confirm where `base_link` is with `ros2 run tf2_tools view_frames`.

1. **HSV ranges**: OpenCV defaults are h 0–180 and s/v 0–255; if she uses 0–360 or 0–1, change `hue_max` / `sv_max`.
2. **How bins are reported**: her type list has no bin. Suggest bins use `"Bin"`; if bins are recognised as `"Cuboid"` and some blocks are cuboids too, they cannot be told apart.
3. ~~Timestamp~~: added. Confirm it is the **image capture time**, not the time processing finished (otherwise positions are off while the robot moves: speed × processing delay, e.g. 0.3 m/s × 0.2 s = 6 cm).
4. **Frame**: which frame exactly is "robot centre" (`base_link`?), whether the axes are x forward, y left, z up (ROS convention), and whether units are metres.
5. **Which point the position refers to**: the block centre; for bins, the centre of the opening or of the bin.
6. **Can there be two blocks of the same colour**: the bridge tells blocks apart by "colour + position", so two blocks of the same colour more than 0.3 m apart are still distinguished.

## Colours chosen as red, green and blue, but the code does not depend on specific colours: what can and cannot be handled

The code has no colour list, so besides the chosen red, green and blue, blocks can be any colour:
- Any hue works, including red. Red's hue is near 0 and also near 180; the code treats hue as a circle, so 178 and 2 are the same colour;
- White, grey and black (saturation below `min_saturation`, or value below `dark_value`) are grouped by brightness;
- A matte bin and a glossy block are grouped together as long as their hues are close.

The offline tests (`test_explore_lite.py`) cover 6 random colour sets, random colours in the two other arena shapes, and a dedicated "red across 0/180" test. In addition, 20 random colour sets were run by hand in each of the three arenas: every block that was seen went to the right bin. The mock world also picks new random colours at each start.

Dark objects: very dark pixels in OpenCV often have high saturation, but their hue is noise. So measurements with value below `dark_value` are treated as black, ignoring hue, both in classification (`HueClassifier`) and in block–bin pairing (`ColourFeature`).

**Cases that can still go wrong** (watch for them in lab tests):
- **Two block colours too close**: hues less than `hue_tolerance` apart (default 10, i.e. 20°), e.g. red and orange or blue and cyan, are treated as one colour. **The chosen red, green and blue are evenly spaced on the colour wheel**: in OpenCV hue, red is near 0/180, green about 60 and blue about 120, about 60 apart (120°), far more than `hue_tolerance`, so they are hard to confuse. Things to watch: red crosses 0/180 (the code already treats hue as a circle), and blue drifting towards cyan (about 90–100) or purple (about 130–140) narrows its gap to green or red. Once the real blocks arrive, measure their HSV and check the differences are large enough; reduce `hue_tolerance` if needed.
- **Block and bin hues too far apart**: if a block and its bin of the same colour differ in hue by more than `hue_tolerance`, they are treated as two colours and the robot cannot find the matching bin.
- **Bin saturation too low**: if a bin is very pale with saturation below `min_saturation` (60), it is classed as white or grey while the block gets a hue, and the two do not match. This also needs adjusting after measuring.

Once the real blocks and bins arrive, ideally Millicent measures the HSV of the red, green and blue blocks and the three bins several times under lab lighting, to check the conditions above, especially the hue difference between each block and its bin and the bins' saturation.

## Filter rules

| Rule | Reason |
| --- | --- |
| An object is reported only after being seen at least `min_hits` (default 3) times | Prevents a single false detection from sending the robot on a wasted trip (her format has no confidence, so this is the only filter) |
| Blocks within 0.35 m of a bin are ignored | Blocks already in a bin are still visible and must not become new targets |
| Blocks within 0.45 m of the robot are ignored | The block held by the arm |
| One bin per colour | C4: one bin per colour |
| While a block is visible, it is reported again every 3 s | The scheduler rejects duplicates; but if it dropped a target because the detection was too old, reporting again lets it recover |

## How the parking pose is computed (RQ1.2.1 / RQ1.3.1)

The robot parks facing the object. The arm base is `arm_base_x_m` in front of base_footprint, so:

distance from object to arm base = parking distance (base_footprint to object) − `arm_base_x_m`

The parking distance starts where the robot front just clears the podium or bin and grows until the object is exactly 250 mm from the arm base; the first pose where the whole robot fits (rectangular outline rotated to the heading, plus a 2 cm margin, entirely on known free space in the map) is used. Directions facing the side where the robot currently is are tried first, to minimise detours.

**If no pose within 250 mm is found, the object is not reported**, and the warning "No parking pose within 250 mm" is printed: parking where the arm cannot reach is pointless.

### ⚠️ The geometric margin is very small and must be confirmed soon

Measured on 9 Dec 2026 (all distances along the robot's centre line):

| | |
| --- | --- |
| Robot length, tyre front to tyre rear | 0.43 m (front edge 0.215 m ahead of `base_footprint`) |
| Body front behind the tyre front | 0.088 m |
| Lidar centre behind the body front | 0.058 m (0.069 m ahead of `base_footprint`) |
| Furthest reliable place distance of the arm (Mitesha) | 0.28 m (`max_reach_m`) |
| Bin | 0.206 m wide, 0.205 m tall, opening 0.151 m |

Mounting as agreed on 9 Dec 2026 (heights above the floor):

| | |
| --- | --- |
| Top plate of the rover | 0.199 m |
| Lidar on its purple mount only (1.7 cm; the 3.3 cm posts under it were removed) | bottom 0.216 m, top 0.257 m, scan plane 0.225-0.235 m (MEASURE) |
| Four 7 cm posts on the top plate, diagonally round the lidar | carry a 1 cm perforated board over the lidar |
| Board top = arm base mounting face | 0.279 m (bin opening at 0.205 m: 7.4 cm below) |

Consequences: the scan plane is still 2-3 cm above the bins (camera-only objects, as before).
The posts are within the lidar's minimum range and inside the body filter box; each hides
about 7 degrees. **The NUC is now higher than the scan plane and hides the lidar's rear
view** (about 60-90 degrees); the team accepted this, so the controller does not reverse
(`vx_min: 0.0` in nav2_params.yaml). The BackUp recovery behaviour is still available: it
only checks the costmap, which remembers what the lidar saw before the robot turned.

Official Leo Rover 1.8 figures for comparison (leorover.tech specification; `leo_description`
URDF): 424 x 445 x 303 mm (L x W x H), wheelbase 295 mm (URDF 305 mm), track 354 mm, tyres
about 130 x 70 mm, so about 284 mm clear between the front tyres; ground clearance 108 mm;
mounting plate 299 x 183 mm. The measured length (0.43 m) matches the URDF wheelbase plus one
tyre diameter and is the one used for the footprint; the width (0.448 m) is the official one.

The tyres are the front-most part, so a bin stops in front of them. With the arm base directly
above the lidar the bin centre would be 0.146 + 0.04 (gap) + 0.103 = **0.289 m** from the arm
base: out of reach. Letting the bin in between the front tyres (about 4.5 cm either side) was
rejected as too demanding for the navigation. **Plan: the arm's mounting plate reaches about
6 cm forward, so that the arm base is above the body front** (`arm_base_x_m: 0.127`): the bin
centre is then 0.233 m from the arm base, 4.7 cm inside the reach, which is about the
navigation tolerance. A final slow straight approach to the bin would add margin.

For a block (podium keep-out 0.15 m, CHECK its size) the parking distance is 0.385 m and the
block 0.258 m from the arm base: only 2 cm inside the reach.

To confirm:
- **Mitesha / Elkiya**: the actual mounting position of the arm base (`arm_base_x_m`); the further forward, the better;
- **Ask the stakeholder**: the podium size (`podium_radius_m`);
- **Measure**: the outer size of the bins (`bin_radius_m`).

### Camera (Intel RealSense D435, on the board in front of the arm base)

Mounted on the perforated board directly in front of the arm base (confirmed 9 Dec 2026),
lens bottom 1.2 cm above the board: lens centre about 0.304 m above the floor. The arm
reaches over it.

Official figures: colour 69 x 42 degrees, depth 87 x 58 degrees, minimum depth distance about
0.28 m at full resolution, ideal range 0.3-3 m, 90 x 25 x 25 mm. Consequences:

* Detection needs colour, so the usable field of view is 69 degrees wide
  (`camera_fov_deg` in explore_lite.yaml / explorer.yaml) and 42 degrees high.
* **No depth closer than about 0.28 m.** Parked at a bin or podium, the object is 0.1-0.25 m
  from the lens, so the camera cannot measure it there: the position used for pick / place
  comes from the last frames of the approach (see CHECKING_BIN in task-scheduling.md).
* The lens is about 0.30 m above the floor and the bin opening at 0.205 m. Mounted level,
  the lower edge of the colour image (21 degrees down) reaches the bin top only 0.25 m ahead
  of the lens; tilted 20 degrees down, 0.11 m. A downward tilt of 15-20 degrees is recommended.
* MEASURE the lens position and tilt once mounted and put them in the camera TF: without
  the lidar, an error there goes straight into every bin and block position.

## Parameters

See `src/leo_task_scheduler/config/perception_bridge.yaml`; everything marked MEASURE or CHECK needs confirming.

## Tests

- `tests/test_colour.py`: colour grouping (same colour under different lighting, red across 0/180, low saturation, etc.);
- `tests/test_perception_bridge_logic.py`: tracking and parking-pose planning (15 tests);
- `tests/test_ros_nodes_stubbed.py`: node callbacks (coordinate transforms, reporting, no report when there is no solution);
- `tests/test_mock_mission.py`: end-to-end mission, with vision going through the same tracking and parking-pose code;
- The mock world `mock_world` publishes detections in her format (block and bin HSV not identical, ±2 hue noise), processed in ROS by the real bridge (`mock_mission.launch.py`); the mock arm only places successfully when the colours really match, so wrong grouping makes the mission fail.
