package org.firstinspires.ftc.teamcode.autos;

import static org.stealthrobotics.library.Commands.sequence;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class PixelAuto extends Auto {
    Path driveToParkPath, parkPath;

    public void buildPaths() {
        Pose start = poseFactory.of(52.5, 8.414, -90);
        Pose driveToPark = poseFactory.of(8.0819, 80, 0);
        Pose park = poseFactory.of(7.761, 120, 0);

        driveToParkPath = Paths.line(start, driveToPark).linear(start, driveToPark);
        parkPath = Paths.line(driveToPark, park).constant(park)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4));

        follower.setPose(start);
    }

    @Override
    public Command getAutoCommand() {
        return sequence(
                // Go to starting config
                robot.intake.raiseHarvester(),
                robot.shooter.closeGate(),

                // Shoot 4 pollen
                new WaitCommand(27000),
                robot.shoot()

                // Intake from the garden
//                followPath(driveToParkPath),
//                followPath(parkPath)
        );
    }

    @Autonomous(name = "Pixel Auto (Blue)", group = "Blue")
    public static class BlueAuto extends PixelAuto { }

    @Autonomous(name = "Pixel Auto (Red)", group = "Red")
    public static class RedAuto extends PixelAuto { }
}
