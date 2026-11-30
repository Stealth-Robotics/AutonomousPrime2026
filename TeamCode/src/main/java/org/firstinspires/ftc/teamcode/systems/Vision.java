package org.firstinspires.ftc.teamcode.systems;

import static org.stealthrobotics.library.opmodes.StealthOpMode.telemetry;

import com.acmerobotics.dashboard.FtcDashboard;
import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.util.FilteredPose3D;
import org.firstinspires.ftc.teamcode.util.Pose3D;
import org.stealthrobotics.library.Alliance;
import org.stealthrobotics.library.StealthSubsystem;

public class Vision extends StealthSubsystem {
    private final Limelight3A limelight;
    private final FilteredPose3D botPose;
    Telemetry dash = FtcDashboard.getInstance().getTelemetry();

    private static final int
        RED_LEFT_PIPELINE = 0, RED_RIGHT_PIPELINE = 1, BLUE_RIGHT_PIPELINE = 2, BLUE_LEFT_PIPELINE = 3;

    private static final double PEDRO_MIDLINE = 70.75; // Represents the midline in pedro coordinates
    private static final double PIVOT_Y = 70.75; // pivot y in pedro coordinates
    private static final double PIVOT_Z = 43.95; // pivot height in inches //TODO: Refine

    private int currentPipeline = -1;
    private boolean isRightSideUp = true;

    public Vision(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(20);

        // Pipeline selection based on side facing upwards
        if (Alliance.isRed())
            setPipeline(RED_RIGHT_PIPELINE);
        else
            setPipeline(BLUE_RIGHT_PIPELINE);

        botPose = new FilteredPose3D(1); //TODO: tune
    }

    public Command track() {
        return new InstantCommand(limelight::start);
    }

    public void setPipeline(int pipeline) {
        limelight.pipelineSwitch(pipeline);
        currentPipeline = pipeline;
    }

    public boolean isRightUp() {
        return isRightSideUp;
    }

    /*
        Updates the limelight's heading reference for use with MT2 calculations. Uses the PedroPathing to
        Limelight heading conversion formula from https://pedropathing.com/docs/pathing/reference/coordinates
    */
    public void updateHeading(double pedroHeading) {
        limelight.updateRobotOrientation(Math.toDegrees(AngleUnit.normalizeRadians(pedroHeading + Math.PI / 2)));
    }

    // Switch pipeline when limelight determines its using the wrong hive state
    private void switchPipeline() {
        switch (currentPipeline) {
            case RED_LEFT_PIPELINE: setPipeline(RED_RIGHT_PIPELINE); isRightSideUp = true; break;
            case RED_RIGHT_PIPELINE: setPipeline(RED_LEFT_PIPELINE); isRightSideUp = false; break;
            case BLUE_RIGHT_PIPELINE: setPipeline(BLUE_LEFT_PIPELINE); isRightSideUp = false; break;
            case BLUE_LEFT_PIPELINE: setPipeline(BLUE_RIGHT_PIPELINE); isRightSideUp = true; break;
            default: break;
        }
    }

    // Calculations can be visualized at https://www.desmos.com/calculator/74lsdinv9r
    private Pose3D getPose(LLResult snapshot) {
        // Botpose reading in limelight coordinates
        Position LLBotPose = snapshot.getBotpose_MT2().getPosition().toUnit(DistanceUnit.INCH);
        double x = LLBotPose.x, y = LLBotPose.y, z = LLBotPose.z;

        // Botpose in pedro coordinates - from https://pedropathing.com/docs/pathing/reference/coordinates
        Pose3D botPose = new Pose3D(y + PEDRO_MIDLINE, PEDRO_MIDLINE - x, z);

        // Squared distance between the bot and the pivot axis
        double pivotDistance2 = Math.pow(botPose.y() - PIVOT_Y, 2) + Math.pow(botPose.z() - PIVOT_Z, 2);

        // Designates whether the robot is on the positive or negative side of the hive
        double fieldSideSign =
            (currentPipeline == RED_RIGHT_PIPELINE || currentPipeline == BLUE_LEFT_PIPELINE) ? -1 : 1;

        /*
         *  Calculation from Desmos, with an added  + PIVOT_Y term to account for an off-center axis,
         *  and fieldSideSign term to account for square root ambiguity.
         *  Note that z is assumed to be 0 by nature of the calculations.
        */
        double calculatedBotY = PIVOT_Y + fieldSideSign * Math.sqrt(pivotDistance2 - PIVOT_Z * PIVOT_Z);

        return new Pose3D(botPose.x(), calculatedBotY, 0);
    }

    public Pose getPose() {
        return botPose.get().asPose();
    }

    @Override
    public void periodic() {
        LLResult snapshot = limelight.getLatestResult();

        if (snapshot != null && snapshot.isValid()) {
            // Used to determine hive state
            double pitchMagnitude = Math.abs(snapshot.getBotpose().getOrientation().getPitch(AngleUnit.DEGREES));

            telemetry.addData("pitch mag", pitchMagnitude);

            if (pitchMagnitude > 45) {
                // Bot thinks it is facing significantly upwards or downwards - signifying incorrect pipeline
                switchPipeline();
                return;
            }
            else if (pitchMagnitude > 10) {
                // Bot thinks hive is in a transitional state and does not collect position:
                return;
            }

            Pose3D poseResult = getPose(snapshot);
            dash.addData("Bot x", poseResult.x());
            botPose.update(poseResult);
            dash.addData("Bot x filtered", botPose.get().x());
            dash.update();

            telemetry.addData("Raw Pose","(%.2f, %.2f, %.2f)", poseResult.x(), poseResult.y(), poseResult.z());
            telemetry.addData("LL Bot Pose Reading","(%.2f, %.2f, %.2f)", botPose.get().x(), botPose.get().y(), botPose.get().z());

            if (botPose.numReadings() > 10) {
                limelight.stop();
                botPose.clear();
            }
        }

        telemetry.addData("isRightSideUp", isRightSideUp);
    }
}
