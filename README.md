# 2026 Off-Season Drivetrain Prototype

Tests WPILib swerve odometry alongside verified Limelight robot poses (X, Y, and heading).

## Odometry

- Uses WPILib's `SwerveDriveOdometry` instead of the old custom `APOdometry`.
- `DriveSubsystem` tracks movement using four swerve modules and the **Pigeon2 on CAN ID 24**.
- Uses **blue-origin coordinates**, with **0° facing the red wall** and counterclockwise-positive rotation. The old negative-X/negative-Y conversion is gone.
- Set the actual starting pose in `Constants.java` before testing.
- Unlike the old code, vision and wheel odometry currently remain **separate for comparison**. Vision fusion comes later.

## Limelight

- Keeps the old code's **MegaTag2** localization, now managed by `PoseEstimatorSubsystem` instead of `Robot.java`.
- Sends gyro heading and turn rate every loop. Checks capture freshness, tag count, and agreement between individual tag poses before accepting a measurement.
- `getPose()` returns a verified vision pose, or empty when unavailable. `getLatestMeasurement()` also provides its timestamp and uncertainty for future WPILib fusion.
- Uses camera **`limelight-naci`**. Keep the correct field map and camera mounting settings, and **enable JSON output** in the pipeline's Output tab for tag agreement checks.
- Validation thresholds live in `Constants.java` and need field tuning. Status and pose values appear under `Limelight/` on the dashboard.
- The limelight now lines up with the built-in odometry which removes the need for a pose translator.