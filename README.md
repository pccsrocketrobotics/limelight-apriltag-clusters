# BIOBUZZ AprilTag Cluster Detection for Limelight 3A

*Provided by Rocket Robotics, FTC 21615*

![The script running in the Limelight web UI: all 4 tags of cluster 42 detected, with the cluster center crosshair and the readout box](Screenshot.png)

A Python SnapScript pipeline for the Limelight 3A. It finds **AprilTag Clusters**, optionally only your alliance's, and reports the **position of the cluster center**, or of a target point offset from it such as the hub opening, from any 1-4 visible tags.

| File | Purpose |
|---|---|
| `apriltag_cluster.py` | The Limelight pipeline (paste into the web UI) |
| `ClusterCenterTeleOp.java` | Sample FTC OpMode that reads the results |
| `test_apriltag_cluster.py` | Offline test with synthetic images (PC only) |
| `default.cal` | Camera calibration the script's constants come from |

## Setting up the Limelight

1. **Update** the Limelight to OS **2024.9.1 or newer**, which added AprilTag3 to Python pipelines.
2. **Open the web UI** at http://limelight.local:5801, with the Limelight plugged into your computer or the Control Hub.
3. **Choose a pipeline slot**, e.g. pipeline **1**. Its index must match `CLUSTER_PIPELINE` in the Java code.
4. **Set the pipeline type to Python:** on the **Input** tab, set *Pipeline Type* to **Python**.
5. **Load the script:** on the **Python Editor** tab, replace the code with the contents of `apriltag_cluster.py`, then click **Save**. Errors appear in the console below the editor.
6. **Adjust the image:** on the **Input** tab, raise exposure/gain until the tags are sharp and not blurred when the robot moves. The 3A has no LEDs. Any resolution works, because the calibration scales automatically.
7. **Configure the robot:** in the Driver Station robot configuration, add the Limelight under the Control Hub's USB devices with the name **`limelight`**.

Optional tuning, at the top of `apriltag_cluster.py`:

| Setting | Default | Effect |
|---|---|---|
| `DECIMATE` | `2.0` | How much the detector shrinks the image while searching for tags. Higher = faster, but tags must be closer to be detected. On a PC at 640×480: 1.0 → 15.6 ms, 2.0 → 3.8 ms with the same range in synthetic tests, 3.0 → 1.7 ms with range down to about 80%, 4.0 → 1.0 ms with range down to about 55%. |
| `UPSIDE_DOWN` | `0` | Set to `1` if the Limelight is mounted upside down. The script rotates the image 180° for analysis and back after drawing, using a matching calibration. Also set *Stream Orientation* to **Upside-down** so the stream and readout are readable. |
| `READOUT` | `1` | `1` draws the readout box on the stream. `0` skips it, which is slightly faster, e.g. for matches. |
| `DEFAULT_ALLIANCE`, `CAM_PITCH` | `0`, `30.0` | Alliance filter and camera pitch, in degrees, used while input 0 is `0`, i.e. no robot is sending inputs |
| `TARGET_OFFSET` | `(0.0, -7.43, 5.63)`, the center of the hub opening (from CAD) | Target point relative to the cluster center, in inches, in the sticker's frame: x toward higher tag IDs, y toward the red strip, z into the sticker. Range, bearing, height and elevation are measured to this point, e.g. the center of the hub opening. Because it's in the sticker's frame, it moves and tilts with the hive. |
| `MIN_DECISION_MARGIN` | `20` | Ignore weakly decoded tags. Lower it if good tags at long range are rejected. Rejected tags are outlined in thin orange. |
| `MAX_HAMMING` | `1` | Ignore tags that needed more corrected bits than this |
| `CAL_K`, `CAL_DIST` | from `default.cal` | Camera calibration. See [Recalibrating](#recalibrating). |

Why `UPSIDE_DOWN` is a setting: Limelight's *Stream Orientation* only rotates the video stream. The Python script always receives the unrotated sensor image, and it can't read that setting, so the script needs to be told about the mount.

> **Units:** all distances are in **inches** and all angles, inputs and outputs, are in **degrees** (never radians). Java's `Math.sin`, `Math.cos` and `Math.tan` take radians, so convert with `Math.toRadians()` first.

## Inputs

Sent from the robot with `limelight.updatePythonInputs(double[])`:

| idx | value |
|---|---|
| 0 | **Inputs valid:** the robot sends `1`. `0` (the inputs are all zeros until the robot sends something) means the script ignores inputs 1–2 and uses its own `DEFAULT_ALLIANCE` and `CAM_PITCH` instead. |
| 1 | **Alliance filter:** `0` = any, all 4 clusters. `1` = blue (clusters 38 and 42). `2` = red (clusters 30 and 34). |
| 2 | **Camera pitch** in degrees, **+ = tilted up** (0 = level, 90 = pointing straight up). Measure it on the robot. |

**Testing without a robot:** with the Limelight on USB and no robot sending inputs, the script uses `DEFAULT_ALLIANCE` (default `0`, any) and `CAM_PITCH` (default `30.0`) from the top of the script.

Only the allowed clusters are tracked. If several are in view, the **closest** one is reported, meaning the cluster containing the biggest tag in the image.

## Outputs

Read with `result.getPythonOutput()` (8 values):

| idx | value |
|---|---|
| 0 | cluster base ID: `30`, `34`, `38`, `42`, or **`-1` = no cluster** |
| 1 | number of tags of that cluster seen (1-4) |
| 2 | **range**: distance along the floor to the target point (the cluster center plus `TARGET_OFFSET`), inches. Use this for the shooter table. |
| 3 | **bearing**: degrees, **+ = left** (same sign as the FTC SDK) |
| 4 | **height** of the target point above the camera lens, inches |
| 5 | **elevation**: degrees, + = up = atan(height / forward) |
| 6 | **sticker pitch**: degrees, how far the sticker is tilted from flat. 0 = facing straight down, + = tilted to face toward the camera, 90 = facing the camera. Tells you whether the hive is tipped. |
| 7 | **roll**: degrees. `|roll| < 90` means the cluster is right-side up in the image. |

* Everything is measured from the camera lens and corrected for the camera pitch, as if the camera were level.
* Range is measured along the floor, so it doesn't include height. That differs slightly from the SDK's range, which is measured in the camera's own tilted view.
* If you need them, right and forward can be rebuilt: `right = -range·sin(bearing)` and `forward = range·cos(bearing)`. In Java, use `Math.sin(Math.toRadians(bearing))`.
* When the cluster is nearly straight overhead (range ≈ 0), bearing and elevation are unreliable, so use range and height.
* The pipeline also returns the cluster outline as its target. Limelight's standard tx/ty/ta, shown under the stream, aim at the cluster center but are **not** pitch-corrected.

**Compared with the FTC SDK's AprilTag output:**
- range, bearing and elevation correspond to its RBE;
- height corresponds to its Z;
- sticker pitch is its Pitch, but measured from flat instead of relative to the camera;
- roll is its Roll. The sign hasn't been checked against the SDK.

### The preview readout

The bottom-left box in the stream shows the same outputs:
- **Header:** cluster name and ID, tags seen, upright or upside down, and the camera pitch the robot sent, in degrees.
- **Rows:** range/bearing, height/elevation, sticker pitch/roll.

Green outlines are tags in use and thin orange outlines are rejected tags. The small magenta circle is the cluster center, and the magenta cross is the target point. They coincide when `TARGET_OFFSET` is zero.

## Sample Java code

`ClusterCenterTeleOp.java` is a complete OpMode. Pick the alliance during init with **B = red**, **X = blue** or **A = any**. The essential parts:

```java
private static final int CLUSTER_PIPELINE = 1;        // pipeline slot in the web UI
private static final double CAMERA_PITCH_DEG = 30.0;  // + = tilted up; measure on the robot
private static final double ANY = 0, BLUE = 1, RED = 2;

Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
limelight.pipelineSwitch(CLUSTER_PIPELINE);
limelight.start();

// Inputs: [0] 1 = valid, [1] alliance, [2] camera pitch in degrees
limelight.updatePythonInputs(new double[] {1, alliance, CAMERA_PITCH_DEG, 0, 0, 0, 0, 0});

LLResult result = limelight.getLatestResult();
double[] py = (result != null) ? result.getPythonOutput() : null;
if (py != null && py.length >= 8 && py[0] >= 0) {
    int clusterId = (int) py[0];
    int tags      = (int) py[1];
    double range = py[2];         // inches along the floor -> shooter speed table
    double bearing = py[3];       // degrees, + = left
    double height = py[4];        // inches above the camera lens
    double elevation = py[5];     // degrees, + = up
    double stickerPitch = py[6];  // degrees, 0 = flat (hive level)
    double roll = py[7];          // degrees, |roll| < 90 = right-side up
} else {
    // no allowed cluster in view
}
```

---

## How it works

### Cluster geometry (Manual, Fig. 9-15)

```
 [n+0]   [n+1]        +        [n+2]   [n+3]      tag centers, inches from cluster center
 -6.50   -2.75     center      +2.75   +6.50      all on the horizontal centerline
```
* The tags are 3.25 in squares from the tag36h11 family.
* Clusters: **30-33** red scoring, **34-37** red audience, **38-41** blue audience, **42-45** blue scoring.

### The math

1. **Detect and filter.** AprilTag3 finds the tags. Tags from clusters outside the alliance filter and weak detections are dropped, and the rest are grouped by cluster.
2. **Undistort.** Each tag's 4 corners are converted to normalized camera coordinates, using the calibration and removing lens distortion.
3. **Solve the pose.** Each corner's position on the sticker is known exactly. `solvePnP` (IPPE, for planar targets) finds the cluster's pose, with the **cluster center as the origin**, using every visible corner.
   - One tag (4 corners) is enough.
   - With 2+ tags, the pose is refined with `solvePnPRefineLM`.
   - This still works when the center is in the blank gap between the middle tags.
4. **Apply the target offset.** `TARGET_OFFSET` is rotated by the sticker's pose and added to the cluster center, giving the target point.
5. **Correct for camera pitch.** The target point's position is rotated out of the camera's tilted view into a level one: right, up and forward. From that:
   - `range = hypot(right, forward)`
   - `bearing = atan2(-right, forward)`, converted to degrees
   - `height = up`
   - `elevation = atan2(up, forward)`, converted to degrees
6. **Sticker pitch.** The direction the printed face points comes from the solved rotation, rotated the same way. Sticker pitch is its angle away from straight down, in degrees, positive when it tilts toward the camera.
7. **Roll.** The center and a point 1 in along the cluster's x-axis are projected into the image. Roll is the angle of the line between them, in degrees.

Example: with the camera pitched up 18°, a cluster 13.7° above the image center reports elevation = 18 + 13.7 ≈ 31.7°. This is exact when bearing ≈ 0.

### Recalibrating

`CAL_K` and `CAL_DIST` come from `default.cal`, which was calibrated at 1280×960. The script scales them to whatever resolution the pipeline runs at. After a new calibration, copy `INTRINSICS_MATRIX` and `DISTORTION_COEFFICIENTS` from the new `.cal` file.
- The file's coefficient order is OpenCV's `k1, k2, p1, p2, k3`.
- The web UI's P1/P2 labels show the two tangential terms the other way round.

### Testing on a PC

```bash
pip install opencv-python numpy pupil-apriltags
python test_apriltag_cluster.py
```
The test uses `pupil_apriltags`, which wraps the same AprilTag3 C library, as a stand-in for the Limelight's `apriltag` module. It renders the sticker through the calibrated lens, distortion included.

What it checks:
- 6 poses × all 15 visible-tag subsets, comparing range, bearing, height, elevation, sticker pitch and roll against ground truth
- camera pitch correction
- a tilted hive: sticker pitch of 0°, +20°, −15° and +45°, with the camera pitched 30°
- an upside-down mount (`UPSIDE_DOWN = 1`), level and pitched, checking that the outputs match the upright view and that the stream and target outline come back in the sensor's orientation
- alliance filtering
- weak-detection filtering
- near-vs-far cluster selection
- a target offset on a rotated, tilted sticker, from 4 tags and from 1 tag

Result: 90/90 pass. Position is within 0.27 in at 24-34 in, bearing and elevation within about 0.1°, and sticker pitch within 1.6° from a single tag and 0.8° with 2-4 tags.

## License

Copyright © 2026 Maxim Vanier. Released under the [MIT License](LICENSE).
