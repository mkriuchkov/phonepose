# phonepose

Where an Android phone is and which way it is turned, from the sensors every phone has: the
camera first, then the IMU. No ARCore, no certified-device list, no infrastructure. Built for
anything that carries a phone: a person, a robot, a game.

Status: 0.1.0, extracted from the AR Infrared game, which stays its test ground. Floor odometry
measured a 13–14 m corridor as 13.89 m. See [docs/ROADMAP.md](docs/ROADMAP.md) for where it is
going and [docs/HISTORY.md](docs/HISTORY.md) for how it got here.

## What you get

```kotlin
val tracker = PoseTracker(context, Calibration(cameraHeight = 1.35f))
val odometer = FrameOdometer(tracker) { cameraCharacteristics }

tracker.start(); odometer.start()
// Feed it a YUV_420_888 stream, 640×480 @ 30 fps is plenty:
imageReader.setOnImageAvailableListener({ r ->
    r.acquireLatestImage()?.use { odometer.onFrame(it, SystemClock.elapsedRealtimeNanos()) }
}, cameraHandler)

tracker.addListener { pose ->          // 200 times a second, sensor thread
    pose.x; pose.y; pose.z             // metres from where tracking started
    pose.yaw; pose.pitch; pose.roll    // radians
    pose.heightAboveFloor              // metres
    pose.velocity(); pose.speed        // m/s, measured by the camera
    pose.acceleration()                // m/s², world axes, gravity and bias taken out
    pose.alongHeading(v)               // any world vector as forward, right, up
    pose.source; pose.positionAtNs     // CAMERA, STEPS, ROTATION or NONE, and how fresh
}
tracker.rotationRate; tracker.cameraRate   // updates a second, actually measured
val now = tracker.pose()               // or ask, from any thread
```

Each part of a `Pose` comes at its own rate, with the slow parts correcting the fast ones:

| Stage | From | Rate | Gives |
|---|---|---|---|
| 1 | IMU (game rotation vector, accelerometer) | 200 Hz | orientation, acceleration, standing still, walking rhythm |
| 2 | Camera: floor visual odometry | 30 Hz | metric position, sidesteps and backing off included |
| 2b | Pedometers, GPS speed | per step | position while the camera cannot see the floor |
| 3 | `pose-vision`: detector, depth | 1–3 Hz | what stands where: obstacles on the `FloorMap` |

The camera's optics are read off the camera itself (`CameraIntrinsics`). What cannot be read off
the phone, such as how high it is carried or how its clocks line up, is in `Calibration`.
[docs/CALIBRATION.md](docs/CALIBRATION.md) covers how an app finds those values.

## Modules

| Module | What | Depends on |
|---|---|---|
| `pose-core` | Plain Kotlin/JVM: `Pose`, `Calibration`, optical flow, floor odometry, triangulation, `FloorMap`, IMU filters | nothing |
| `pose-android` | `PoseTracker` (sensors), `FrameOdometer` (camera frames), `CameraIntrinsics` | pose-core, androidx.core |
| `pose-vision` | `Detector` (RF-DETR Nano, COCO), `DepthEstimator` (MiDaS small), `Sightings` | pose-core, LiteRT |

`pose-core` runs on the desktop, so recorded walks replay through exactly the code the phone
runs:

    POSE_TAKES=/path/to/.takes ./gradlew :pose-core:test

## Using it from an app

**From source, side by side (how the game does it).** Check this repository out next to the app
and add to the app's `settings.gradle.kts`:

```kotlin
val pose = file(providers.gradleProperty("pose.dir").getOrElse("../phonepose"))
if (pose.isDirectory) includeBuild(pose)
```

and to its dependencies:

```kotlin
implementation("com.mkryuchkov.pose:pose-android:0.1.0")
implementation("com.mkryuchkov.pose:pose-vision:0.1.0")   // if you want the vision models
```

Gradle builds the library along with the app. A change here shows up in the app's next build,
with nothing to publish.

**Published.** `./gradlew publishToMavenLocal` puts it in `~/.m2`, so an app that lists
`mavenLocal()` finds it there. `./gradlew publish -PposeRepo=<url> -PposeRepoUser=… -PposeRepoPassword=…`
publishes it to any Maven repository, GitHub Packages included.

`pose-vision` ships its models as assets, which adds about 90 MB to the APK. They must stay
uncompressed so LiteRT can memory-map them, so the app needs:

```kotlin
android { androidResources { noCompress += "tflite" } }
```

The models are not committed. The first build downloads them from Hugging Face into `.model/` and
checks them against pinned SHA-256s.

## Licences of what is inside

- RF-DETR Nano: Apache-2.0 (Roboflow), LiteRT community conversion.
- MiDaS v2.1 small: MIT.
- LiteRT: Apache-2.0.
