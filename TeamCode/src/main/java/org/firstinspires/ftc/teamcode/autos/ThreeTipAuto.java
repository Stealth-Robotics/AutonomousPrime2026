package org.firstinspires.ftc.teamcode.autos;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static org.stealthrobotics.library.Commands.sequence;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class ThreeTipAuto extends Auto {
    private Path startToGardenPath, driveThroughTowerPath, driveToKevinPath, intakeKevinPath, shootKevinPath, intakeBobPath, shootBobPath, driveToStuartPath, intakeStuartPath, shootStuartPath, driveToParkPath, parkPath;
    private Path shootBobSadPath, driveToStuartSadPath;
    private Path fastGardenPath, fastThroughTowerPath;

    @Override
    public void buildPaths() {
        Pose start = poseFactory.of(52.5, 8.414, 90);
        Pose startToGarden = poseFactory.of(6.25, 8.414, -90);
        Pose startToGardenControl1 = poseFactory.of(16.1244, 37.5375, 0);
        Pose driveThroughTower = poseFactory.of(59.2771, 126.3834, -90);
        Pose driveThroughTowerControl1 = poseFactory.of(66.1123, 16.7182, 0);
        Pose driveThroughTowerControl2 = poseFactory.of(58.9547, 29.606, 0);
        Pose driveToKevinStart = poseFactory.of(59.2771, 126.3834, -90);
        Pose driveToKevin = poseFactory.of(7.7737, 109.3911, -90);
        Pose intakeKevin = poseFactory.of(6.25, 103.0517, -90);
        Pose shootKevinStart = poseFactory.of(6.25, 103.0517, -90);
        Pose shootKevin = poseFactory.of(43.4369, 124.0233, 90);
        Pose shootKevinControl1 = poseFactory.of(18.7462, 133.9941, 0);
        Pose intakeBobStart = poseFactory.of(43.4369, 124.0233, 90);
        Pose intakeBob = poseFactory.of(46.3187, 132.9941, 90);
        Pose shootBob = poseFactory.of(28.9082, 11.4035, 94.0322);
        Pose shootBobControl1 = poseFactory.of(47.7354, 111.638, 0);
        Pose shootBobControl2 = poseFactory.of(22.2679, 105.605, 0);
        Pose driveToStuartStart = poseFactory.of(28.9082, 11.4035, 90);
        Pose driveToStuart = poseFactory.of(18.0971, 46.881, 180);
        Pose intakeStuart = poseFactory.of(12.289, 46.8077, 180);
        Pose shootStuartStart = poseFactory.of(12.289, 46.8077, 180);
        Pose shootStuart = poseFactory.of(37.8786, 11.9336, 90);
        Pose driveToPark = poseFactory.of(8.0819, 75.8045, 90);
        Pose park = poseFactory.of(7.761, 90.9147, 90);

        startToGardenPath = Paths.curve(start, startToGardenControl1, startToGarden).constant(startToGarden);
        driveThroughTowerPath = Paths.curve(startToGarden, driveThroughTowerControl1, driveThroughTowerControl2, driveThroughTower).constant(driveThroughTower);
        driveToKevinPath = Paths.line(driveToKevinStart, driveToKevin).linear(driveToKevinStart, driveToKevin);
        intakeKevinPath = Paths.line(driveToKevin, intakeKevin).constant(intakeKevin)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4));
        shootKevinPath = Paths.curve(shootKevinStart, shootKevinControl1, shootKevin).linear(shootKevinStart, shootKevin);
        intakeBobPath = Paths.line(intakeBobStart, intakeBob).linear(intakeBobStart, intakeBob);
        shootBobPath = Paths.curve(intakeBob, shootBobControl1, shootBobControl2, shootBob).reverseTangent();
        driveToStuartPath = Paths.line(driveToStuartStart, driveToStuart).linear(driveToStuartStart, driveToStuart);
        intakeStuartPath = Paths.line(driveToStuart, intakeStuart).constant(intakeStuart);
        shootStuartPath = Paths.line(shootStuartStart, shootStuart).linear(shootStuartStart, shootStuart);
        driveToParkPath = Paths.line(shootStuart, driveToPark).constant(driveToPark);
        parkPath = Paths.line(driveToPark, park).constant(park)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4));

        // Poses for missed volleys
        Pose shootBobSad = poseFactory.of(43.5175, 123.6951, 90);
        Pose driveToStuartSad = poseFactory.of(22.3614, 46.7562, 178.4381);
        Pose driveToStuartSadControl1 = poseFactory.of(22.2679, 105.605, 0);
        Pose driveToStuartSadControl2 = poseFactory.of(44.1413, 46.1623, 0);

        // Paths for missed volleys
        shootBobSadPath = Paths.line(intakeBob, shootBobSad).constant(shootBobSad);
        driveToStuartSadPath = Paths.curve(shootBobSad, driveToStuartSadControl1, driveToStuartSadControl2, driveToStuartSad).tangent();

        // Poses for fast garden
        Pose startFast = poseFactory.of(34.8831,6.25,180);
        Pose gardenFast = poseFactory.of(8.41,6.25,180);
        fastGardenPath = Paths.line(startFast, gardenFast).constant(startFast)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.7));
        fastThroughTowerPath = Paths.curve(gardenFast, driveThroughTowerControl1, driveThroughTowerControl2, driveThroughTower).tangent();

//        follower.setPose(start);
        follower.setPose(startFast);
    }

    // This is run when the first 3 volleys are successful and 2 tips are achieved
    public Command successfulShots() {
        return sequence(
            // Drive across field to shoot
            followPath(shootBobPath)
                    .deadlineWith(parametricCommand(0.2, robot.intake.stop()))
                    .deadlineWith(parametricCommand(0.2, robot.intake.raiseHarvester())),

            // Shoot volley 4
            new WaitCommand(500),
            robot.shoot(),

            // Drive to near flower
            robot.intake.lowerHarvester(),
            followPath(driveToStuartPath),
            robot.intake.intake()
        );
    }

    // This is run if the hive doesn't begin tipping after 3rd volley
    public Command missedShots() {
        return sequence(
            // Drive to near shooting pose
            followPath(shootBobSadPath),
            robot.intake.stop(),

            // Shoot volley 4
            new WaitCommand(500),
            robot.shoot(),

            // Drive to near flower
            followPath(driveToStuartSadPath),
            robot.intake.intake()
        );
    }

    @Override
    public Command getAutoCommand() {
        return sequence(
            // Go to starting config
            robot.intake.raiseHarvester(),
            robot.shooter.closeGate(),

            // Shoot volley 1
            new WaitCommand(500),
            robot.shoot(),

            // Intake from the garden
//            followPath(startToGardenPath)
            followPath(fastGardenPath)
                .deadlineWith(parametricCommand(0.7, robot.intake.intake())),
            new WaitCommand(500),

            // Drive to the other side of the hive
//            followPath(driveThroughTowerPath)
            followPath(fastThroughTowerPath)
                .deadlineWith(parametricCommand(0.1, robot.intake.stop())),

            // Shoot volley 2
            new WaitCommand(500),
            robot.shoot(),

            // Intake balls next to partner
            followPath(driveToKevinPath),
            robot.intake.intake(),
            followPath(intakeKevinPath),
            new WaitCommand(500),

            // Drive to shooting location
            followPath(shootKevinPath)
                .deadlineWith(parametricCommand(0.3, robot.intake.stop())),

            // Shoot volley 3
            /// BEGIN CAMERA STREAM
            new WaitCommand(500),
            robot.intake.lowerHarvester(),
            robot.shoot(),

            // Intake from flower
            robot.intake.intake(),
            followPath(intakeBobPath, 1000),
            new WaitCommand(500),

            // Proceed with actions given all shots were made
            /// READ CAMERA STREAM
            successfulShots(),

            // Intake from near flower
            followPath(intakeStuartPath, 1000),
            new WaitCommand(500),

            // Drive to shooting location
            followPath(shootStuartPath)
                .deadlineWith(parametricCommand(0.3, robot.intake.stop()))
                .deadlineWith(parametricCommand(0.3, robot.intake.raiseHarvester())),

            // Shoot volley 5
            new WaitCommand(500),
            robot.shoot(),

            followPath(driveToParkPath),
            followPath(parkPath)
        );
    }
}
