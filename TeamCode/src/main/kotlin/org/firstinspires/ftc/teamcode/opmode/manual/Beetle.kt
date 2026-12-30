package org.firstinspires.ftc.teamcode.opmode.manual

import com.acmerobotics.roadrunner.PoseVelocity2d
import com.acmerobotics.roadrunner.Vector2d
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import dev.kingssack.volt.attachment.drivetrain.pp.mecanum.PinpointMecanumPedroPathingDrivetrain
import dev.kingssack.volt.core.VoltActionBuilder
import dev.kingssack.volt.opmode.VoltOpModeMeta
import dev.kingssack.volt.opmode.manual.AdvancedDrivetrainManualMode
import dev.kingssack.volt.util.Event.AutonomousEvent.When
import dev.kingssack.volt.util.Event.ManualEvent.Release
import dev.kingssack.volt.util.Event.ManualEvent.Tap
import dev.kingssack.volt.util.buttons.Button
import kotlin.math.abs
import kotlin.math.sign
import org.firstinspires.ftc.teamcode.robot.David
import org.firstinspires.ftc.teamcode.util.BeetleTuning
import org.firstinspires.ftc.teamcode.util.HiveCamera
import org.firstinspires.ftc.teamcode.util.HiveCamera.HiveTarget

/**
 * Beetle is [Hummingbird] plus SHOOT mode, a snap-on targeting sequence using [HiveCamera].
 *
 * **SHOOT off:** drives and collects exactly like Hummingbird, with manual flywheel speed.
 *
 * **SHOOT on** (RIGHT_BUMPER1 toggles it): the sticks are ignored and the robot
 * 1. closes the gate and spins the flywheel up while it moves,
 * 2. drives forward and back until a hive's AprilTags are visible,
 * 3. turns to center the nearest hive's tags horizontally and drives forward/back to center them
 *    vertically, while the flywheel follows the distance → velocity table,
 * 4. once the tags are centered and the flywheel is at speed, opens the gate and stays still with
 *    the flywheel at that speed until SHOOT is turned off.
 *
 * Turning SHOOT off closes the gate, lowers the flywheel to an idle speed and returns the sticks to
 * the driver. Thresholds and the velocity table are in [BeetleTuning].
 *
 * Gamepad 2 is the same as Hummingbird. During SHOOT the intake and kicker still work; the manual
 * gate and flywheel speed controls do nothing, except B2, which also cancels SHOOT.
 * START2 re-applies the camera's manual exposure/gain (after editing them in Dashboard).
 */
@VoltOpModeMeta("Beetle", "Testing")
class Beetle : AdvancedDrivetrainManualMode<PinpointMecanumPedroPathingDrivetrain, David>() {
    private companion object {
        // Same distance filtering as Wind's defaults
        const val DISTANCE_SMOOTHING = 0.5
        const val VELOCITY_DEADBAND = 15.0

        val STOPPED = drivePowers()

        /** @param forward forward(+)/back(-) power; @param turn left(+)/right(-) power */
        fun drivePowers(forward: Double = 0.0, turn: Double = 0.0) =
            PoseVelocity2d(Vector2d(forward, 0.0), turn)
    }

    private enum class Phase {
        /** SHOOT is off; the driver is in control. */
        DRIVING,
        /** No tag visible; driving forward and back to find one. */
        SEARCHING,
        /** Centering the tags and waiting for the flywheel. */
        ALIGNING,
        /** Gate open, robot still, until SHOOT is turned off. */
        FIRING,
    }

    private val poseFactory: PoseFactory = PoseFactory.degrees()
    private val initialPose: Pose = poseFactory.of(0.0, 0.0, 0.0)

    override val robot = David(hardwareMap, poseFactory, initialPose)
    private val camera = HiveCamera(hardwareMap)

    private var phase = Phase.DRIVING
    private val shootMode
        get() = phase != Phase.DRIVING

    /** What SHOOT mode wants the drivetrain to do this loop. */
    private var shootPowers = STOPPED

    private var smoothedDistance: Double? = null
    private var lastHiveName: String? = null
    private var lastSeenMs = 0L
    private var searchStartMs = 0L

    /** When the robot became ready to fire, or null if it currently isn't. */
    private var readySinceMs: Long? = null

    private fun defineControls() {
        // SHOOT mode. Bound before the FIRING event below so that turning SHOOT off always wins.
        Tap(Button.RIGHT_BUMPER1) then { if (shootMode) stopShooting() else startShooting() }
        eventHandler.bind(When { phase == Phase.FIRING }) { +robot.gate.openGate() }

        // Intake
        Tap(Button.LEFT_BUMPER2) then
            {
                if (robot.intake.isRunning) +robot.intake.disable() else +robot.intake.enable()
            }
        Tap(Button.LEFT_STICK_BUTTON2) then { +robot.intake.reverse() }

        // Flywheel
        Tap(Button.A2) then { if (!shootMode) +robot.flywheel.enable() }
        Tap(Button.B2) then
            {
                if (shootMode) stopShooting()
                +robot.flywheel.disable()
            }
        Tap(Button.DPAD_UP2) then { if (!shootMode) +robot.flywheel.increaseSpeed() }
        Tap(Button.DPAD_DOWN2) then { if (!shootMode) +robot.flywheel.decreaseSpeed() }

        // Kicker
        Tap(Button.DPAD_LEFT2) then
            {
                if (robot.kicker.isExtended) +robot.kicker.retract() else +robot.kicker.extend()
            }

        // Gate operation
        Tap(Button.X2) then { if (!shootMode) +robot.gate.openGate() }
        Release(Button.X2) then { if (!shootMode) +robot.gate.closeGate() }
        Tap(Button.Y2) then { if (!shootMode) +robot.gate.openGate() }

        // Camera
        Tap(Button.START2) then { instant { camera.tryApplyManualExposure() } }
    }

    init {
        defineControls()
    }

    override fun tick() {
        val now = System.currentTimeMillis()
        with(telemetry) { camera.update() }
        val hive = trackHive(now)
        if (shootMode) updateShooting(hive, now)

        telemetry.addData("SHOOT", if (shootMode) "ON — $phase" else "OFF (RIGHT_BUMPER1)")

        // Handles buttons, then sets the drive powers from the sticks. Drive powers only reach the
        // motors on the next loop's update, so overriding them afterwards is glitch-free.
        super.tick()
        if (shootMode) robot.drivetrain.setDrivePowers(shootPowers)
    }

    override fun end() {
        camera.close()
        super.end()
    }

    // --- SHOOT mode ---

    private fun VoltActionBuilder.startShooting() {
        phase = Phase.SEARCHING
        searchStartMs = System.currentTimeMillis()
        readySinceMs = null
        shootPowers = STOPPED

        +robot.gate.closeGate()
        // Start spinning up now, from the last known distance (or the table's closest point if no
        // tag has been seen yet); the speed is corrected as soon as a tag is measured.
        val spinUp = BeetleTuning.velocityFor(smoothedDistance ?: 0.0)
        +robot.flywheel.enable(spinUp ?: robot.flywheel.targetVelocity)
    }

    private fun VoltActionBuilder.stopShooting() {
        phase = Phase.DRIVING
        shootPowers = STOPPED

        +robot.gate.closeGate()
        instant { robot.flywheel.updateTargetVelocity(BeetleTuning.IDLE_VELOCITY) }
    }

    /** Chooses the next [phase] and [shootPowers], and keeps the flywheel on the table. */
    private fun updateShooting(hive: HiveTarget?, now: Long) {
        // Once firing, hold position and speed no matter what the camera sees.
        if (phase == Phase.FIRING) return

        if (hive == null) {
            readySinceMs = null
            shootPowers =
                if (now - lastSeenMs < BeetleTuning.TAG_LOST_MS) STOPPED else searchPowers(now)
            return
        }

        phase = Phase.ALIGNING
        updateFlywheel()

        // Turning left (+) moves the tags right on screen, so turn toward them. The tags are higher
        // than the camera, so backing up lowers them on screen and driving forward raises them.
        val turn =
            correction(
                hive.tagHorizontal,
                BeetleTuning.HORIZONTAL_THRESHOLD,
                BeetleTuning.TURN_GAIN,
                BeetleTuning.MAX_TURN_POWER,
            )
        val back =
            correction(
                hive.tagVertical - BeetleTuning.VERTICAL_TARGET,
                BeetleTuning.VERTICAL_THRESHOLD,
                BeetleTuning.DRIVE_GAIN,
                BeetleTuning.MAX_DRIVE_POWER,
            )
        shootPowers = drivePowers(forward = -back, turn = turn)

        val centered = turn == 0.0 && back == 0.0
        telemetry.addData("Centered", if (centered) "✓" else "—")
        if (!centered || !robot.flywheel.isAtSpeed) {
            readySinceMs = null
            return
        }

        val readySince = readySinceMs ?: now.also { readySinceMs = it }
        if (now - readySince >= BeetleTuning.SETTLE_MS) phase = Phase.FIRING
    }

    /** Alternates between driving forward and back, starting with forward. */
    private fun searchPowers(now: Long): PoseVelocity2d {
        if (phase != Phase.SEARCHING) {
            phase = Phase.SEARCHING
            searchStartMs = now
        }
        val leg = ((now - searchStartMs) / BeetleTuning.SEARCH_LEG_MS.coerceAtLeast(1.0)).toLong()
        val direction = if (leg % 2 == 0L) 1.0 else -1.0
        return drivePowers(forward = direction * BeetleTuning.SEARCH_POWER)
    }

    /** Proportional power toward zero [error], or exactly 0 when within ±[threshold]. */
    private fun correction(error: Double, threshold: Double, gain: Double, max: Double): Double {
        if (abs(error) <= threshold) return 0.0
        val power = (abs(error) * gain).coerceAtLeast(BeetleTuning.MIN_POWER).coerceAtMost(max)
        return sign(error) * power
    }

    private fun updateFlywheel() {
        val desired = BeetleTuning.velocityFor(smoothedDistance ?: return) ?: return
        telemetry.addData("Auto Target", "%.0f ticks/s".format(desired))
        if (abs(desired - robot.flywheel.targetVelocity) >= VELOCITY_DEADBAND) {
            robot.flywheel.updateTargetVelocity(desired)
        }
    }

    // --- Camera ---

    /**
     * Finds the nearest visible hive and updates [smoothedDistance]. Runs with SHOOT off too, so
     * distances can be read off telemetry while filling in the velocity table.
     */
    private fun trackHive(now: Long): HiveTarget? {
        val hive = camera.getClosestHive()
        if (hive == null) {
            telemetry.addData("Hive", "not visible")
            return null
        }
        // Don't blend distances of two different hives
        val previous = smoothedDistance.takeIf { hive.name == lastHiveName } ?: hive.distance
        val distance = previous + DISTANCE_SMOOTHING * (hive.distance - previous)
        smoothedDistance = distance
        lastHiveName = hive.name
        lastSeenMs = now

        telemetry.addData("Hive", hive.name)
        telemetry.addData("Hive Distance", "%.1f in".format(distance))
        telemetry.addData("Tag Horizontal", "%+.1f° (left +)".format(hive.tagHorizontal))
        telemetry.addData("Tag Vertical", "%+.1f° (up +)".format(hive.tagVertical))
        return hive
    }
}
