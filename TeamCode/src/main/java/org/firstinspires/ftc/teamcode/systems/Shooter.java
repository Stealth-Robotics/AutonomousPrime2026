package org.firstinspires.ftc.teamcode.systems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.util.MathUtils;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.stealthrobotics.library.StealthSubsystem;

public class Shooter extends StealthSubsystem {
    private final Telemetry dash = FtcDashboard.getInstance().getTelemetry();

    private final DcMotorEx leftShooterMotor;
    private final DcMotorEx rightShooterMotor;

    private final VoltageSensor voltageSensor;

    private final Servo gateServo;
    private final Servo hoodServo;

    private static final double kP_SPINUP = 0.012;
    private static final double kP_SHOOTING = 0.044;
    private static final double kV = 0.002158;
    private static final double kS = 0.6125;

    private boolean shooterReady = false;

    private ShooterState state = ShooterState.STOPPED;

    private static final double RPM_TOLERANCE = 25;

    private static final double SUCK_RPM = -2000;

    private static final double HOOD_MIN_POSITION = 0.55;
    private static final double HOOD_MAX_POSITION = 0.76;

    // Hood angle limits (0 degrees being a shot vertically straight up)
    private static final double HOOD_MIN_ANGLE = 3.838;
    private static final double HOOD_MAX_ANGLE = 15.838;

    private static final double GATE_OPEN_POSITION = 0.18;
    private static final double GATE_CLOSED_POSITION = 0.3;

    private static final double TICKS_PER_REVOLUTION = 28;

    private double currentRPM = 0, targetRPM = 0;

    public enum ShooterState {
        SHOOTING,
        SPINUP,
        SUCKING,
        STOPPED
    }

    public Shooter(HardwareMap h) {
        leftShooterMotor = h.get(DcMotorEx.class, "left_shooter");
        rightShooterMotor = h.get(DcMotorEx.class, "right_shooter");

        gateServo = h.get(Servo.class, "gate");
        hoodServo = h.get(Servo.class, "hood");

        voltageSensor = h.voltageSensor.iterator().next();

        leftShooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftShooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        leftShooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        rightShooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightShooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        rightShooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        hoodServo.setDirection(Servo.Direction.REVERSE);
    }

    public Command runShooter() {
        return new InstantCommand(() -> state = ShooterState.SHOOTING);
    }

    public Command spinupShooter() {
        return new InstantCommand(() -> state = ShooterState.SPINUP);
    }

    public Command suck() {
        return new InstantCommand(() -> state = ShooterState.SUCKING);
    }

    public Command stopShooter() {
        return new InstantCommand(() -> state = ShooterState.STOPPED);
    }

    public Command openGate() {
        return new InstantCommand(() -> gateServo.setPosition(GATE_OPEN_POSITION));
    }

    public Command closeGate() {
        return new InstantCommand(() -> gateServo.setPosition(GATE_CLOSED_POSITION));
    }

    public ShooterState getState() {
        return state;
    }

    public void update(double rpm, double hoodAngle) {
        targetRPM = (state.equals(ShooterState.SUCKING)) ? SUCK_RPM : rpm;

        double angle = Math.max(HOOD_MIN_ANGLE, Math.min(HOOD_MAX_ANGLE, hoodAngle));

        double servoPosition = HOOD_MAX_POSITION -
            (angle - HOOD_MIN_ANGLE) /
            (HOOD_MAX_ANGLE - HOOD_MIN_ANGLE) *
            (HOOD_MAX_POSITION - HOOD_MIN_POSITION);

        hoodServo.setPosition(MathUtils.clamp(servoPosition, HOOD_MIN_POSITION, HOOD_MAX_POSITION));
    }

    public boolean atTargetRPM() {
        return Math.abs(currentRPM - targetRPM) < RPM_TOLERANCE;
    }

    private double getCurrentRPM() {
        return -rightShooterMotor.getVelocity() * 60 / TICKS_PER_REVOLUTION;
    }

    @Override
    public void periodic() {
        currentRPM = getCurrentRPM();

        if (!state.equals(ShooterState.STOPPED)) {
            double batteryVoltage = voltageSensor.getVoltage();
            double error = targetRPM - currentRPM;

            if (atTargetRPM() && state.equals(ShooterState.SHOOTING))
                shooterReady = true;

            double kP = shooterReady ? kP_SHOOTING : kP_SPINUP;

            double feedforwardVolts = kS + (kV * targetRPM);
            double outputVolts = feedforwardVolts + (kP * error);
            double motorPower = MathUtils.clamp(outputVolts / batteryVoltage, -1, 1);

            leftShooterMotor.setPower(motorPower);
            rightShooterMotor.setPower(motorPower);
        }
        else {
            shooterReady = false;

            leftShooterMotor.setPower(0);
            rightShooterMotor.setPower(0);
        }

        dash.addData("current rpm", currentRPM);
        dash.addData("target rpm", targetRPM);
        dash.update();
    }
}
