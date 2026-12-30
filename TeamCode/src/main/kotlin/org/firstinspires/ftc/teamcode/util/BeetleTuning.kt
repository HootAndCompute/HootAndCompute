package org.firstinspires.ftc.teamcode.util

import com.acmerobotics.dashboard.config.Config

/**
 * Everything to tune for the Beetle opmode's SHOOT mode, in one place.
 *
 * Every value is a `@JvmField var`, so it can be live-tuned from FTC Dashboard (Config tab →
 * BeetleTuning) without redeploying. Copy the final values back into this file.
 */
@Config
object BeetleTuning {
    // ---------------------------------------------------------------------------------------------
    // FILL IN: AprilTag centering thresholds
    // ---------------------------------------------------------------------------------------------

    // TODO(test): how far (± degrees) the tags may be from the center of the webcam image and still
    //  count as centered. For scale, a typical webcam at 640x480 sees roughly ±27° horizontally and
    //  ±20° vertically, so 7° is about a quarter/third of the way to the edge. Compare with "Tag
    //  Horizontal" / "Tag Vertical" in telemetry.
    @JvmField var HORIZONTAL_THRESHOLD = 7.0
    @JvmField var VERTICAL_THRESHOLD = 7.0

    // ---------------------------------------------------------------------------------------------
    // FILL IN: velocity table
    // ---------------------------------------------------------------------------------------------

    // TODO(test): measured "Hive Distance" (in) → flywheel velocity (ticks/s) that scores.
    //  Linearly interpolated between points and held at the end points. Unused slots: distance 0.
    //  Starts as a copy of Wind's OuttakeVelocityTable; changing it does not affect Wind.
    @JvmField var DISTANCE_1 = 24.0
    @JvmField var VELOCITY_1 = 775.0

    @JvmField var DISTANCE_2 = 36.0
    @JvmField var VELOCITY_2 = 925.0

    @JvmField var DISTANCE_3 = 48.0
    @JvmField var VELOCITY_3 = 1075.0

    @JvmField var DISTANCE_4 = 60.0
    @JvmField var VELOCITY_4 = 1225.0

    @JvmField var DISTANCE_5 = 72.0
    @JvmField var VELOCITY_5 = 1375.0

    @JvmField var DISTANCE_6 = 0.0
    @JvmField var VELOCITY_6 = 0.0

    @JvmField var DISTANCE_7 = 0.0
    @JvmField var VELOCITY_7 = 0.0

    // ---------------------------------------------------------------------------------------------
    // Optional: reasonable defaults, change only if the robot misbehaves
    // ---------------------------------------------------------------------------------------------

    /**
     * Where the tags should sit vertically, in degrees above(+)/below(-) the image center. Vertical
     * position is really distance (backing up lowers a high tag), so this moves the spot the robot
     * shoots from: raise it to shoot from closer, lower it to shoot from farther away.
     */
    @JvmField var VERTICAL_TARGET = 0.0

    /** Flywheel velocity (ticks/s) when SHOOT mode is turned off. */
    @JvmField var IDLE_VELOCITY = 500.0

    /** Drive power per degree of error, and the limits it is clamped to while centering. */
    @JvmField var TURN_GAIN = 0.015
    @JvmField var DRIVE_GAIN = 0.02
    @JvmField var MIN_POWER = 0.12
    @JvmField var MAX_TURN_POWER = 0.3
    @JvmField var MAX_DRIVE_POWER = 0.3

    /** Forward/back search when no tag is visible: power, and how long each direction lasts. */
    @JvmField var SEARCH_POWER = 0.2
    @JvmField var SEARCH_LEG_MS = 1000.0

    /** Tags missing for less than this are a camera hiccup: hold still instead of searching. */
    @JvmField var TAG_LOST_MS = 400.0

    /** Centered and at speed for this long before the gate opens, so the robot has stopped. */
    @JvmField var SETTLE_MS = 150.0

    /**
     * @param distance the measured hive distance, in inches
     * @return the interpolated flywheel velocity in ticks/s, or null if the table is empty
     */
    fun velocityFor(distance: Double): Double? =
        interpolateVelocity(
            distance,
            DISTANCE_1 to VELOCITY_1,
            DISTANCE_2 to VELOCITY_2,
            DISTANCE_3 to VELOCITY_3,
            DISTANCE_4 to VELOCITY_4,
            DISTANCE_5 to VELOCITY_5,
            DISTANCE_6 to VELOCITY_6,
            DISTANCE_7 to VELOCITY_7,
        )
}
