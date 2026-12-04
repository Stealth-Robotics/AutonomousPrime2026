package org.firstinspires.ftc.teamcode.autos;

import static org.stealthrobotics.library.Commands.sequence;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class TwoTipAuto extends Auto {
    private Path startToGardenPath, driveThroughTowerPath, driveToBobPath, intakeBobPath, bobOut1, bobIn1, intakeStuartPath, stuartOut1, stuartIn1,
            shootStuartPath, driveToParkPath, parkPath, shootBobPath, driveToStuartPath, driveToParkPath2, parkPath2;

    @Override
    public void buildPaths() {
        Pose start = poseFactory.of(52.5, 8.414, -90);
        Pose startToGarden = poseFactory.of(6.75, 9.0, -90);
        Pose startToGardenControl1 = poseFactory.of(16.1244, 37.5375, 0);
        Pose driveThroughTower = poseFactory.of(59.2771, 126.3834, -90);
        Pose driveThroughTowerControl1 = poseFactory.of(66.1123, 16.7182, 0);
        Pose driveThroughTowerControl2 = poseFactory.of(58.9547, 29.606, 0);
        Pose intakeBobStart = poseFactory.of(46, 114, 90);
        Pose intakeBob = poseFactory.of(46, 128, 90);
        Pose intakeBob2 = poseFactory.of(46, 124, 90);
        Pose shootBob = poseFactory.of(43.5175, 123.6951, 90);
        Pose driveToStuart = poseFactory.of(22.3614, 44, 178.4381);
        Pose driveToStuartControl1 = poseFactory.of(22.2679, 105.605, 0);
        Pose driveToStuartControl2 = poseFactory.of(44.1413, 46.1623, 0);
        Pose intakeStuart = poseFactory.of(13, 48, 180);
        Pose intakeStuart2 = poseFactory.of(17, 48, 180);
        Pose shootStuartStart = poseFactory.of(12.289, 48, 180);
        Pose shootStuart = poseFactory.of(37.8786, 121.66, -90);
        Pose driveToPark = poseFactory.of(27.25, 88, 0);
        Pose park = poseFactory.of(10, 90, 0);
        Pose driveToParkLeft = poseFactory.of(21.26, 124.87, -90);
        Pose parkLeft = poseFactory.of(7.44, 124.87, -90);

        startToGardenPath = Paths.curve(start, startToGardenControl1, startToGarden).constant(startToGarden)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.8));
        driveThroughTowerPath = Paths.curve(startToGarden, driveThroughTowerControl1, driveThroughTowerControl2, driveThroughTower).constant(driveThroughTower);
        driveToBobPath = Paths.line(driveThroughTower, intakeBobStart).linear(driveThroughTower, intakeBobStart);
        intakeBobPath = Paths.line(intakeBobStart, intakeBob).linear(intakeBobStart, intakeBob)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        bobIn1 = Paths.line(intakeBob, intakeBob2).linear(intakeBob, intakeBob2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        bobOut1 = Paths.line(intakeBob2, intakeBob).linear(intakeBob2, intakeBob)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        intakeStuartPath = Paths.line(driveToStuart, intakeStuart).constant(intakeStuart)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        shootBobPath = Paths.line(intakeBob, shootBob).constant(shootBob);
        driveToStuartPath = Paths.curve(shootBob, driveToStuartControl1, driveToStuartControl2, driveToStuart).tangent();
        stuartIn1 = Paths.line(intakeStuart, intakeStuart2).linear(intakeStuart, intakeStuart2)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        stuartOut1 = Paths.line(intakeStuart2, intakeStuart).linear(intakeStuart2, intakeStuart)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3));
        shootStuartPath = Paths.line(shootStuartStart, shootStuart).linear(shootStuartStart, shootStuart);
        driveToParkPath = Paths.line(shootStuart, driveToPark).linear(shootStuart, driveToPark);
        parkPath = Paths.line(driveToPark, park).constant(park)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.4));
        driveToParkPath2 = Paths.line(shootStuart, driveToParkLeft).linear(shootStuart, driveToParkLeft);
        parkPath2 = Paths.line(driveToParkLeft, parkLeft).linear(shootStuart, driveToParkLeft);

        follower.setPose(start);
    }

    public Command park() {
        return sequence(
            followPath(driveToParkPath),
            followPath(parkPath)
        );
    }

    public Command parkLeft() {
        return sequence(
            followPath(driveToParkPath2),
            followPath(parkPath2)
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
            followPath(startToGardenPath, 2500)
                .alongWith(parametricCommand(0.7, robot.intake.intake())),
            new WaitCommand(500),

            // Drive to the other side of the hive
            followPath(driveThroughTowerPath)
                .alongWith(parametricCommand(0.3, robot.intake.stop())),

            // Shoot volley 2
            new WaitCommand(500),
            robot.intake.lowerHarvester(),
            robot.shoot(),

            // Intake from flower
            followPath(driveToBobPath),
            robot.intake.intake(),
            followPath(intakeBobPath, 1000),
            followPath(bobIn1, 500),
            followPath(bobOut1, 500),
            new WaitCommand(500),

            // Drive to near shooting pose
            followPath(shootBobPath),
            robot.intake.stop(),

            // Shoot volley 3
            new WaitCommand(500),
            robot.shoot(),

            // Drive to near flower
            followPath(driveToStuartPath),
            robot.intake.intake(),

            // Intake from near flower
            followPath(intakeStuartPath, 1000),
            followPath(stuartIn1, 500),
            followPath(stuartOut1, 500),
            new WaitCommand(500),

            // Drive to shooting location
            followPath(shootStuartPath)
                .alongWith(parametricCommand(0.3, robot.intake.raiseHarvester())),

            // Shoot volley 4
            new WaitCommand(500),
            robot.shoot(),
            robot.intake.stop(),

            // Go to park
            park()
        );
    }
    @Autonomous(name = "Two Tip Auto (Blue)", group = "Blue")
    public static class BlueAuto extends TwoTipAuto { }

    @Autonomous(name = "Two Tip Auto (Red)", group = "Red")
    public static class RedAuto extends TwoTipAuto { }

    @Autonomous(name = "Two Tip PL (Blue)", group = "Blue")
    public static class BlueAuto2 extends TwoTipAuto {
        @Override
        public Command park() {
            return parkLeft();
        }
    }

    @Autonomous(name = "Two Tip PL (Red)", group = "Red")
    public static class RedAuto2 extends TwoTipAuto {
        @Override
        public Command park() {
            return parkLeft();
        }
    }
}