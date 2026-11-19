# Plan — knowing where the phone is, indoors too

Status on 2026-11-18, end of day: floor VO and the floor map are in the game and pushed. The depth
model is now bundled in the APK. That build is not on the phone yet: the phone crashed and
was rebooted first (see "Session log" at the end). Branch `fix/steps-and-kill-zones`.

## What the owner asked for

Objects have to come closer as you walk up to them, indoors as well as out. Steps and GPS may
not be enough; image recognition or anything else is on the table.

## What the device test showed

Screenshots from a walk down the corridor into the living room (build `3014acd`):
`STEPS 4 · DET 4 COU 3 MOT 3 GPS 3`, `GPS ±100 M`. All four pedometers missed almost the whole
walk, so taking the highest of them changed nothing. The compass works (`HDG` follows the turns)
and the arrows draw.

Why steps cannot do this job, whatever the counter:

- Phone pedometers hold back short walks on purpose. The step counter waits after each step to
  reject false positives, and the first few steps after standing still are commonly dropped.
  Walking up to a trader 5 m away is 6–7 steps, which falls inside that blind spot.
- A phone held steady in front of you, the way a gun is held, bounces far less than one in a
  hand or a pocket. Our own detector, set strict so that aiming is not counted, misses it too.
- Even counted perfectly, a step is a 0.7 m jump along wherever the phone points. Sidesteps and
  backing away go the wrong way, and the stride is a guess.
- GPS indoors read ±100 m. It can tell one building from another, never one side of a room
  from the other.

## Options looked at

| Option | Indoors | Verdict |
|---|---|---|
| **ARCore** (camera + IMU visual-inertial odometry, cm-level) | yes | **Not available.** The Tank 3 is not on Google's certified list and Play Services for AR is not installed. The only workaround is the unofficial `arcore-for-all` patch, which is old and says itself it is unlikely to work. |
| Vuforia's own VISLAM fallback | yes | Deprecated, and only on devices Vuforia has calibrated. |
| Full open-source VIO / SLAM (VINS-Mono ports, ORB-SLAM3) | yes | Exists, but heavy C++ (Ceres, g2o). Needs camera-IMU calibration and time sync, and this camera reports `timestampSource = UNKNOWN`, so its frames are not on the sensors' clock. Weeks to months of work, and fragile. Not the first step. |
| Learned inertial odometry (RoNIN and kin): a network turns IMU data into walking velocity, however the phone is held | yes | A good fallback when the camera sees nothing. The RoNIN weights are non-commercial only and PyTorch-only, so it would have to be converted or retrained. Error is a few percent of distance: better than steps, worse than a camera. |
| Wi-Fi RTT, UWB, BLE beacons | yes | The phone declares no Wi-Fi RTT or UWB, and all three need installed infrastructure. Out. |
| GPS, Doppler speed | no | Already in. Only for outdoors and long distances. |
| **Own camera odometry on the floor** | yes | **Recommended.** See below. |

## Recommendation: visual odometry on the floor

The camera already sees the floor in the bottom half of the frame: tiles in the screenshots,
which is ideal texture. Everything needed to turn floor motion into metres is already known:

- The camera's rotation, from the game rotation vector the app already uses.
- Its height above the floor, about 1.35 m (`Lens.CAMERA_HEIGHT_M`).
- Its intrinsics, read off the device: rear main camera fx = fy = 2750 px on a 4080×3072
  sensor, about 73° across the long side, no distortion reported.
- A second camera stream next to the preview: YUV 640×480 and 320×240 are offered, with a
  fixed 30 fps range.
- An IMU fast enough to fuse with: accelerometer and gyro up to 450 Hz, `hifi_sensors` declared.

Method:

1. Track a few hundred floor points from frame to frame (Lucas–Kanade optical flow) in the
   lower part of a 640×480 grey frame, on a worker thread.
2. Cast each point's ray through the known rotation onto the floor plane 1.35 m below. The same
   floor point seen from two camera positions gives the camera's ground displacement directly,
   in metres.
3. Take a robust median or RANSAC over the points, so a passing foot or a moving trader is
   outvoted.
4. Feed the displacement into `WorldTracker.position` continuously instead of in 0.7 m strides.

What it gives: smooth, immediate movement that also gets sidesteps and backing off right, with
no steps involved, and it works indoors.

Where it fails, and what covers that:

- A featureless floor, darkness, or looking up at a drone with no floor in view. The
  pedometers, and later learned inertial odometry, cover these gaps.
- Scale is only as good as the height guess: 10 cm off is about 7 %. It can be calibrated
  against GPS outdoors, or against a walk of known length.
- Stairs and slopes break the flat-floor assumption. Acceptable for this game.

The existing depth model (`DepthEstimator`) can later supply scale when no floor is visible.

Implementation cost: OpenCV for Android from Maven (`org.opencv:opencv`, arm64 only), an
`ImageReader` stream in `CameraController`, and one new class producing displacement. Days,
not weeks.

## Plan

0. **Measure first.** Add a recording mode that writes everything to a file:
   - IMU at 200 Hz: accelerometer, gyro, both rotation vectors;
   - step events and GPS;
   - 640×480 grey frames at 30 fps, with timestamps.

   The owner records three walks: straight down the corridor counting tiles, back, and
   sideways. The tiles give ground truth. Every approach (step detector tuning, floor VO, any
   inertial model) is then tested offline in Python on the Mac against real data, not guessed at.
1. **Floor VO on the device**, tuned from step 0's recordings. Steps stay as the fallback when
   the VO has no confidence.
2. **Calibration and fallbacks**: auto-calibrate camera height and scale, and add inertial
   odometry for camera-blind moments if step 0 shows the need.
3. **Later, the location map**: visual place recognition (keyframes plus descriptors), so a
   camp's loot lies where it really fell and survives between sessions.

## Sources

- ARCore supported devices: https://developers.google.com/ar/devices
- ARCore device certification: https://developers.google.com/ar/develop/device-certification
- arcore-for-all: https://github.com/coderobe/arcore-for-all
- Vuforia Fusion (VISLAM deprecated): https://developer.vuforia.com/library/environmens/vuforia-fusion
- VINS-Mono: https://arxiv.org/pdf/1708.03852 · VINS on Android: https://gitee.com/green512/Vins-On-Android
- Lynx ORB-SLAM3 for Android: https://hackaday.com/2025/08/27/lynx-r1-headset-makers-release-6dof-slam-solution-as-open-source
- RoNIN: https://arxiv.org/abs/1905.12853 · https://github.com/Sachini/ronin
- Ground-plane scale for monocular VO: https://arxiv.org/pdf/2009.03787
- Step counter vs detector latency: https://hub.packtpub.com/step-detector-and-step-counters-sensors/amp/

## Step 0 results (2026-11-17)

**Recorder.** `RecordActivity` lives in the debug source set only; tap to start and stop a take.
Takes go to `/sdcard/Android/data/com.mkryuchkov.arir/files/recordings/` and are pulled over
adb at about 22 MB/s. `tools/takes.py` reads them: `summary`, `sheet`, and `vo`.

Data quality:

- **Frames:** 640×480 at a steady 30.0 fps, one dropped frame in 4,500.
- **IMU:** 217 Hz; magnetometer 50 Hz.
- **Camera clock:** not on the sensors' clock. It runs about 24.8 h behind elapsedRealtime,
  which is the time the phone has slept since boot, so it is the monotonic clock.
  Cross-correlating image swing with gyro rate puts frames 39–45 ms before their arrival
  (correlation 0.90–0.96). Takes now also store monotonic/elapsed clock pairs, which line the
  clocks up exactly.
- **Exposure:** indoors at night, 29.9 ms at ISO 460–1600, so frames are motion-blurred, yet
  tracking held.

Walks (all indoors, evening, phone held as in the game):

| Take | What | Phone step detector | Footfalls (offline) | Floor VO |
|---|---|---|---|---|
| 22:56:26, 29 s | living room → kitchen → corridor to the wardrobe → back | **6** | 47 | 28.7 m path, 10.1 m farthest, floor seen in 93 % of frames |
| 22:57:46, 17 s | desk → kitchen → living room | **2** | 22 | 17.5 m path, floor seen in 97 % |
| 22:57:06, 37 s | phone mostly lying on the table | 1 | — | 79 % of frames recognised as standing still and zeroed |

- **Floor VO works on this data.** The path's shape matches the flat: a room, a long corridor
  out and back on two parallel tracks, the return. On the main walk it comes to 0.61 m per
  footfall, a normal indoor stride, so the scale is in the right range. The true scale is not
  yet checked against a measured distance.
- **The phone's step detector saw 6 of 47 footfalls.** It is blind to this way of walking, and
  so is the step counter.
- **Why our own detector missed them too:** held like this, the vertical bounce is 1.35 m/s²
  peak to trough (median; 10th–90th percentile 0.7–2.0). The game's detector needed ±1.2,
  that is 2.4 peak to trough, and caught 2 of 47. The first cut's ±3.0 caught none.
- A **standing-still check** (accelerometer std < 0.12 m/s² over ±0.25 s, gyro < 0.15 rad/s)
  is needed. Without it, people moving in front of a resting phone read as walking.

**Scale check** (take 23:18:44, 16 s): the walk from the desk in the living room, through the
door and down the corridor to the wardrobe, is 13–14 m by the owner's estimate. Floor VO puts
the start-to-wardrobe distance at 13.4 m, up to the last frame before the camera reached the
wardrobe, about 0.3 m short of it. That is within the estimate, with no correction to the
1.35 m camera height. The take's clock pairs also confirm the camera clock: it is the
monotonic one, and frames are best timed at exposure start plus about 30 ms, which is half
the exposure plus half the rolling-shutter skew, give or take.

**Failure mode found:** with the camera right up against the wardrobe, no floor in view, VO
added 1.5 m that never happened, reading the wardrobe doors as floor. Step 1 must reject frames
whose points do not behave like a floor: a lower speed cap, a check that the flow is
consistent with a plane, and the IMU as a sanity check on speed.

Focal length cross-checked against the gyro (image shift ÷ angle turned): 370–575 px against
431 assumed, but walking motion contaminates it too much to tell more. The scale check above is
the better evidence that the intrinsics are right.

## Step 1 — floor VO in the game (2026-11-17)

Code, all plain Kotlin except `Odometer`, so the recorded walks replay on the desktop through
exactly what the phone runs:

- `OpticalFlow.kt`: image pyramid with gradients, and pyramidal Lucas–Kanade with a
  forward-backward check (window 21 px, 4 levels).
- `FloorOdometry.kt`: Shi–Tomasi corners, one per 12 px cell, only where rays meet the floor
  (≥ 20° below the horizon, ≤ 4 m out); tracking; casting onto the floor 1.35 m down; and the
  move most points agree on. Checks:
  - the agreeing points must cover a range of distance (far ≥ 1.3 × near), or it is something
    upright such as wardrobe doors;
  - at most 2.5 m/s;
  - no gliding at walking pace without bounce;
  - zero motion when standing still.
  
  A lost frame carries the recent velocity for up to 0.3 s, fading out.
- `Motion.kt`: `RotationHistory`, orientation interpolated to the frame's exposure time, and
  `Stillness`, accelerometer std plus turn rate. The turn rate uses the quaternion's vector
  part; acos of a float dot product reads a still phone as turning at 0.15 rad/s.
- `Odometer.kt`: the camera thread copies the Y plane and a worker runs the odometry, dropping
  frames while busy. Exposure time = camera stamp (monotonic) + elapsedRealtime − nanoTime +
  25 ms. Moves are posted to `WorldTracker.move`.
- `WorldTracker`: camera moves go straight into `position`; strides are suppressed while the
  camera saw the floor in the last 0.6 s; pedometers are rebased when it loses the floor.
  `CAMERA` is a fifth pedometer (half-second legs ÷ 0.7 m), so walking to a base counts too.
- HUD debug line: `CAM n` and `FLOOR n`, or `FLOOR --` when the floor is lost.

Replays (`FloorOdometryTakeTest`, `ARIR_TAKES=…`):

| Take | Result |
|---|---|
| Corridor, 13–14 m | 13.89 m to the wardrobe; 0.14 m while pressed against it (was 1.5 m) |
| Loop through the flat | farthest 10.30 m (Python prototype 10.11); floor 96 % incl. held |
| Kitchen walk | floor 98 % incl. held |
| Phone on the table | 0.00 m drift while lying still |

On the Tank 3: 13.5–15.6 ms per frame, every frame of 30 fps processed.

Left:

1. Play-test: walk up to a trader. Watch `FLOOR n`; things should close in as you walk,
   sidesteps included.
2. Then switch `SHOW_STEPS` off, and decide whether the recorder stays in debug builds.
3. Calibrate camera height (scale) outdoors against GPS, if the play-test shows a scale error.

## Step 1b — the floor map (2026-11-18)

Play-test bug: a trader shot near a wall 3 m away dropped its bag 10 m out, inside the wall,
where it could not be reached. The game's world knows nothing about real walls. The owner asked
for a general fix by best practice, with nothing tuned to one room.

A per-frame "how far does the floor go ahead" estimate was tried first and dropped. It was too
noisy: it found a phantom wall 2.3 m up an open corridor and overestimated near the wardrobe.

What is built instead, the textbook way:

- `Triangulator.kt` — mapping with known poses. Points are followed over many frames, each
  remembering the camera position and ray from which it was first seen. Once the camera has moved
  ≥ 0.3 m, the two sightlines are crossed (≥ 1.5° parallax, closest approach within 4 cm + 2 %).
  A point within 12 cm of floor height is floor; one between 0.15 m and 2.2 m is an obstacle, at
  its true position.
- `FloorMap.kt` — 2D occupancy grid with 0.25 m cells in a 64 m window that re-centres on the
  player. Log-odds, one update per cell per frame:
  - floor seen: +1;
  - cells a sightline crossed on the way to an obstacle: +1;
  - an obstacle: −3, which wins over open in the same frame;
  - being stood on: +4.

  `clearance()` walks a line and stops at the last open cell before a blocked one, with
  obstacles inflated by one cell, as a costmap does. Unknown is never treated as a wall.
- `Zone`: loot with known-blocked floor between it and the player is moved to 0.4 m short of the
  obstacle; traders spawn and stand inside the clearance (stand at least 1.8 m away).
- `CameraRays.kt` (pixel to world ray) and `Corners` were factored out and are shared by the
  odometry and the triangulator.

Replay of the corridor walk (`FloorOdometryTakeTest`): the open strip down the corridor is about
1.2 m wide, as the corridor is. Back along it the way is clear (no false walls). A wall turns up
within 1.3 m at 9 of 18 places on the left and 12 of 18 on the right.

The white wardrobe doors are not mapped: no texture, nothing to triangulate. That is the limit of
classical vision, and what the next step is for.

## Next — dense depth from machine vision (proposed)

The owner's idea: a lightweight vision model that works out what is where, once a second or
whenever the phone has moved, would be a great feature.

The app already has the means: `DepthEstimator` runs a monocular depth model (LiteRT on the GPU,
about 3 fps). It is switched off on the phone because the model file was never installed: the log
says "no depth model at …/files/depth.tflite — depth disabled". That is also why the HUD's range
readout is always empty.

Plan:

1. Install the model (`./publish.sh --model`, about 33 MB) and confirm inference time on the
   Tank 3.
2. Calibrate it from the floor, not from autofocus. The model's depth is right only up to scale
   and shift. The odometry and the triangulator already give true metric depth for many pixels:
   floor at known height, walls placed in 3D. Fit the model's scale and shift to those every
   frame. That is the standard ground-plane scale recovery for monocular depth.
3. Use the calibrated depth for every pixel below head height and feed it into `FloorMap`, as
   obstacles at their real distance with free floor up to them. Plain walls and wardrobe doors
   then get mapped too, about once a second.
4. Later, the "what" as well as the "where": a small object detector (EfficientDet-Lite class,
   a few MB) or a floor/wall segmentation model. Traders could step out from behind a real sofa;
   drones could keep out of real walls.

## Session log — 2026-11-18, end of day

Done since step 1b:

- **The depth model ships in the APK.** `app/build.gradle.kts` has a `fetchDepthModel` task. It
  downloads MiDaS-small fp16 once into `.model/` (gitignored), checks its SHA-256 (`bec9bce7…`)
  and adds it as a generated asset. `noCompress tflite` keeps it uncompressed, so
  `DepthEstimator` memory-maps it straight out of the APK, with no copy to the cache. A copy
  pushed to the app's external files still overrides it, for experiments. The APK is now 69 MB.
  Clearing the app's data or cache no longer loses the model. That is how it was lost before:
  the app's data had been cleared, which wiped `/sdcard/Android/data/…/files/` with the model
  and the recordings in it.
- **Recordings moved to `.takes/`** in the project, gitignored, 1.6 GB. Replays:
  `ARIR_TAKES=$PWD/.takes ./gradlew testDebugUnitTest`. Takes 22:57:06 and 22:59:40 have people
  in shot: keep them local. 22:59:40 is a pocket recording and is useless.

**Incident: the phone crashed** at about 00:42 and the owner rebooted it. The likely cause, not
yet confirmed: about a minute before, the depth model had been pushed back to the phone's
external files. That re-enabled MiDaS on the GPU delegate alongside the camera, the 30 fps
odometry stream and the full-screen colour-inversion `RenderEffect`. `Zone`'s redraw comment
already records that GPU contention like this once hung the device. The APK with the bundled
model was not installed: adb dropped before the install.

Tomorrow, in order:

1. Reconnect: USB, then `adb tcpip 5555` and `adb connect <phone-ip>:5555`. It was
   192.168.0.17; Wi-Fi debugging is lost on every reboot.
2. Delete the override copy before anything starts the game:
   `adb shell rm /sdcard/Android/data/com.mkryuchkov.arir/files/depth.tflite`. While it is
   there, the installed build will load it on the GPU again.
3. Read the crash record, which survives reboots: `adb shell dumpsys dropbox --print`,
   looking for `SYSTEM_TOMBSTONE`, `system_server_watchdog`, `SYSTEM_LAST_KMSG` and kernel panic
   entries around 00:41–00:43.
4. Run depth on the CPU (XNNPACK, a few threads) instead of the GPU delegate. At about 3 fps it
   has the headroom, and the GPU stays with rendering. Only then install the bundled build and
   watch logcat and thermals on the first runs.
5. Then step "Next — dense depth": calibrate MiDaS from the floor and the triangulated points,
   and feed it into `FloorMap`.
