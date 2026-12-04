package org.firstinspires.ftc.teamcode.systems;

import static org.stealthrobotics.library.opmodes.StealthOpMode.telemetry;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.stealthrobotics.library.Alliance;
import org.stealthrobotics.library.StealthSubsystem;

public class Vision extends StealthSubsystem {
    private final Limelight3A limelight;
    private Pipeline currentPipeline;
    private double pitchMagnitude = 0;

    public enum Pipeline {
        RED_LEFT_PIPELINE(0),
        RED_RIGHT_PIPELINE(1),
        BLUE_RIGHT_PIPELINE(2),
        BLUE_LEFT_PIPELINE(3);

        public final int pipelineSlot;

        Pipeline(int slot) {
            this.pipelineSlot = slot;
        }

        // Returns the opposite pipeline of the same alliance
        public Pipeline opposite() {
            switch (pipelineSlot) {
                case 0: return RED_RIGHT_PIPELINE;
                case 1: return RED_LEFT_PIPELINE;
                case 2: return BLUE_LEFT_PIPELINE;
                default: return BLUE_RIGHT_PIPELINE;
            }
        }
    }

    public Vision(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(20);

        // Pipeline selection based on side facing upwards
        if (Alliance.isRed())
            setPipeline(Pipeline.RED_RIGHT_PIPELINE);
        else
            setPipeline(Pipeline.BLUE_RIGHT_PIPELINE);
    }

    public Command track() {
        return new InstantCommand(limelight::start);
    }

    public void setPipeline(Pipeline pipeline) {
        limelight.pipelineSwitch(pipeline.pipelineSlot);
        currentPipeline = pipeline;
    }

    // Right side is up if the right side pipeline is being used
    public boolean isRightUp() {
        return currentPipeline == Pipeline.RED_RIGHT_PIPELINE || currentPipeline == Pipeline.BLUE_RIGHT_PIPELINE;
    }

    public boolean useRight() {
        limelight.stop();
        return isRightUp() ^ pitchMagnitude > 7;
    }

    // Switch pipeline when limelight determines its using the wrong hive state
    private void switchPipeline() {
        setPipeline(currentPipeline.opposite());
    }

    @Override
    public void periodic() {
        LLResult snapshot = limelight.getLatestResult();

        if (snapshot != null && snapshot.isValid()) {
            // Used to determine hive state
            YawPitchRollAngles tilt = snapshot.getBotpose().getOrientation();
            pitchMagnitude = Math.abs(tilt.getPitch(AngleUnit.DEGREES)) + Math.abs(tilt.getRoll(AngleUnit.DEGREES));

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

        }

        telemetry.addData("Hive Cell Up", isRightUp() ? "Right" : "Left");
        telemetry.addData("useRight", useRight());
        telemetry.addData("tilt", pitchMagnitude);
    }
}