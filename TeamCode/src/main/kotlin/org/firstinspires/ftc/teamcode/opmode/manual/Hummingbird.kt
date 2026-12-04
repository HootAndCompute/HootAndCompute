package org.firstinspires.ftc.teamcode.opmode.manual

import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import dev.kingssack.volt.attachment.drivetrain.pp.mecanum.PinpointMecanumPedroPathingDrivetrain
import dev.kingssack.volt.opmode.VoltOpModeMeta
import dev.kingssack.volt.opmode.manual.AdvancedDrivetrainManualMode
import dev.kingssack.volt.util.Event
import dev.kingssack.volt.util.Event.ManualEvent.*
import dev.kingssack.volt.util.buttons.Button
import org.firstinspires.ftc.teamcode.robot.David

/**
 * Hummingbird drives [David] and controls both his
 * [org.firstinspires.ftc.teamcode.attachment.Intake] and
 * [org.firstinspires.ftc.teamcode.attachment.Flywheel].
 *
*/
@VoltOpModeMeta("Hummingbird", "Testing")
class Hummingbird : AdvancedDrivetrainManualMode<PinpointMecanumPedroPathingDrivetrain, David>() {
    private val poseFactory: PoseFactory = PoseFactory.degrees()
    private val initialPose: Pose = poseFactory.of(0.0, 0.0, 0.0)

    override val robot = David(hardwareMap, poseFactory, initialPose)

    private fun defineControls() {
        // Intake


        Tap(Button.LEFT_BUMPER2) then {
            if (robot.intake.isRunning) {
                +robot.intake.disable()
            }
            else {
                +robot.intake.enable()
            }
        }

        Tap(Button.LEFT_STICK_BUTTON2) then { +robot.intake.reverse() }

        // Outtake
        Tap(Button.A2) then { +robot.flywheel.enable() }
        Tap(Button.B2) then { +robot.flywheel.disable() }

        // Change flywheel speed in increments of 50 ticks/sec
        Tap(Button.DPAD_UP2) then { +robot.flywheel.increaseSpeed() }
        Tap(Button.DPAD_DOWN2) then { +robot.flywheel.decreaseSpeed() }

        // Kicker
        Tap(Button.DPAD_LEFT2) then {
            if (robot.kicker.isExtended) {
                +robot.kicker.retract()
            }
            else {
                +robot.kicker.extend()
            }
        }

        // Gate operation
        Tap(Button.X2) then { +robot.gate.openGate() }
        Release(Button.X2) then { +robot.gate.closeGate() }

        //softlock prevention
        Tap(Button.Y2) then { +robot.gate.openGate() }
        // giveOneTrillionPoints()
    }

    init {
        defineControls()
    }
}
