# Roadmap

The goal is a phone's full pose, position and orientation, accurate to centimetres and updated
far more often than once a second. It should come from the sensors nearly every Android phone
has: a camera, an accelerometer and a gyroscope. The magnetometer, GPS and step sensors help where
they exist and must never be required.

The camera has priority. Every phone has one, and it is the only one of these sensors that sees
the world rather than only the phone's own motion.

## Where it stands (0.1.0)

- **Orientation:** the IMU's game rotation vector, at sensor rate. It is good, but its yaw drifts
  slowly. North comes from the magnetometer, smoothed.
- **Position:** floor visual odometry. It tracks floor points, casts them onto a floor plane at the
  calibrated camera height, and takes the move most points agree on. A gait gate (ZUPT) holds back
  motion while nobody is walking. Pedometers take over when the floor is out of view.
- **Map:** a 2D occupancy grid of open floor and obstacles, from triangulated points and from
  detections.
- **Limits:** the floor is assumed flat and the camera height fixed, so there is no true 6-DoF
  position. Height is assumed, not measured. Yaw drift is never corrected. Without floor texture
  the camera is blind.

## Next steps, in order

1. **Pose rate and latency.** Between camera frames, carry position forward on the last velocity,
   so that `Pose` moves smoothly at IMU rate rather than in 30 Hz steps. Then replace the
   hand-tuned blend with a small error-state Kalman filter: the IMU predicts, the camera
   corrects. This is the multi-stage scheme in its textbook form.
2. **Calibration from the app.** Fit camera height from a walk of known length, or outdoors
   against GPS. Fit frame delay by cross-correlating image motion with the gyro, as was done
   offline. The calibration screen lives in the app. The library gives it the measurements: see
   CALIBRATION.md.
3. **Height and slopes.** Estimate the camera's height above the floor continuously from the
   triangulated floor points instead of assuming it. That also follows the phone being raised or
   lowered.
4. **Full visual-inertial odometry (6-DoF).** Bring in Basalt (BSD-3; it already runs on Android
   inside Monado) through the NDK as a `pose-vio` module. It is built into the same AAR and APK,
   and called over JNI. Floor odometry stays as a cross-check and a fallback. Validate offline on
   recorded takes first, against the corridor's known 13–14 m.
5. **Object pose.** Turn detector boxes into placed objects: position on the floor (there already),
   then orientation from depth and from the box's footprint across frames.
6. **Relocalisation.** Keyframes plus descriptors, so a session can recognise a place it has seen
   and correct drift (loop closure). The map then survives between sessions.

## Rules the work follows

- General solutions by textbook methods, never tuned to one room or one phone.
- Every algorithm in `pose-core` stays plain Kotlin, so recorded takes replay on the desktop and
  each change is measured before it reaches the phone.
- Nothing outside `Calibration` may assume a particular phone.
