package org.firstinspires.ftc.teamcode.opmode.autonomous

import com.pedropathing.api.Paths.*
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import dev.kingssack.volt.opmode.VoltOpModeMeta
import dev.kingssack.volt.opmode.autonomous.AutonomousMode
import dev.kingssack.volt.util.Event.AutonomousEvent.Start
import org.firstinspires.ftc.teamcode.robot.David

@VoltOpModeMeta("Mosquito")
class Mosquito : AutonomousMode<David>() {
    // David starts at (0, 0) facing heading 0 (+X), so "forward" is the +X direction.
    private val poseFactory: PoseFactory = PoseFactory.degrees()
    private val initialPose: Pose = poseFactory.of(0.0, 0.0, 0.0)

    override val robot = David(hardwareMap, poseFactory, initialPose)

    // Drive straight forward 25 inches without turning.
    private val end: Pose = poseFactory.of(25.0, 0.0, 0.0)

    private val path1 = line(initialPose, end).constant(end)

    init {
        Start then {
            +robot.drivetrain.followPath(path1)
        }
    }
}
