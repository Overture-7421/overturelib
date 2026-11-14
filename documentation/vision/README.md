# Vision

`AprilTags` turns one camera into pose measurements for a `SwerveChassis`. It works with a
Limelight or a PhotonVision coprocessor, chosen in its `Config`, and each camera is its own
`AprilTags` subsystem. Building one is all it takes: it adds its measurements to the chassis
every loop.

[examples/Vision.java](examples/Vision.java) is Shelby's two Limelights.

## Setting up a Limelight

```java
AprilTags.Config config = new AprilTags.Config();
config.backend = AprilTags.VisionBackend.Limelight;
config.cameraName = "limelight-left";
config.limelightMode = AprilTags.LimelightMode.MegaTag2;
config.cameraToRobotSupplier = () -> new Transform3d(/* where the camera is on the robot */);

Field tagLayout = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
AprilTags limelightLeft = new AprilTags(tagLayout, chassis, config);
```

Leave `cameraToRobotSupplier` unset to keep the camera position typed into the Limelight's
web page.

## Tuning the camera while the robot is disabled

While the robot is disabled, `AprilTags` throttles the Limelight so it stays cool: it
processes one frame, then skips 200. The picture is the same, but it only updates every
few seconds, which makes exposure and brightness impossible to tune. At a competition the
robot is disabled whenever you get the chance to tune, so there is a switch.

**On the dashboard.** The library publishes a boolean at `/Vision/ThrottleWhenDisabled`.
In Elastic, drag that topic onto a tab and show it as a **Toggle Switch**. No robot code is
needed.

| Switch | Limelights while disabled |
| ------ | ------------------------- |
| On (the default) | Throttled, running cool |
| Off | Full rate, for tuning |

One switch covers every Limelight on the robot.

The switch stays where you leave it until the robot code restarts, so turn it back on
when you are done: an unthrottled camera runs hot while the robot waits in the queue.
