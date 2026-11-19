# Calibration

The library reads what it can off the phone itself. That covers focal length, optical centre,
sensor orientation, the camera's clock and the IMU's rates. Everything else is in `Calibration`,
and the app's job is to find those values and pass them in. The defaults were measured on a
Tank 3 Pro held out in front at chest height.

| Value | Default | What it affects | How an app finds it |
|---|---|---|---|
| `cameraHeight` | 1.35 m | the scale of every distance; 10 cm off is about 7 % off | Walk a known distance and call `Calibration.rescaledFor(measured, actual)`. Or use the user's height × 0.8 for a phone held at the chest. |
| `frameDelayNs` | 25 ms | orientation matched to each frame; matters when turning | Turn the phone left and right in front of a textured wall and cross-correlate image motion with the gyro. The library will do this itself (roadmap step 2). |
| `focalOverride` | from the camera | angles, and so distances | Only if the camera reports wrongly: a checkerboard or AprilGrid print-out, e.g. with Kalibr. |
| `stride` | 0.70 m | distance while the camera is blind | Scales with `cameraHeight` in `rescaledFor`. |

`Calibration` is a plain data class, so the app stores it however it likes. A new one takes
effect at the next `FrameOdometer.start()`.
