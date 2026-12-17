
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "DrivingTeleOp", group = "TeleOp")
public class DrivingTeleOp extends LinearOpMode {

    // =================================
    // SPEED SETTINGS
    // =================================

    private static final double DRIVE_SPEED = 1.00;
    private static final double FULL_SPEED = 1.00;
    private static final double REVERSE_SPEED = 0.60;

    // Control Hub drive motors
    private DcMotor FL;
    private DcMotor FR;
    private DcMotor BL;
    private DcMotor BR;

    // Expansion Hub motors
    private DcMotor intake;
    private DcMotor launcher;

    // Control Hub servos
    private CRServo servo0;
    private CRServo servo1;
    private CRServo intakeServo;

    @Override
    public void runOpMode() {

        // =================================
        // MOTOR CONFIGURATION
        // =================================

        // Control Hub motors
        // FL = Port 1
        // FR = Port 3
        // BL = Port 2
        // BR = Port 0

        FL = hardwareMap.get(DcMotor.class, "FL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BL = hardwareMap.get(DcMotor.class, "BL");
        BR = hardwareMap.get(DcMotor.class, "BR");

        // Expansion Hub motors
        // intake = Port 0
        // launcher = Port 1

        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotor.class, "launcher");

        // Control Hub servos
        // servo0 = Servo Port 0
        // servo1 = Servo Port 1

        servo0 = hardwareMap.get(CRServo.class, "servo0");
        servo1 = hardwareMap.get(CRServo.class, "servo1");
        intakeServo = hardwareMap.get(CRServo.class, "intakeServo");

        // =================================
        // MOTOR DIRECTIONS
        // =================================

        FL.setDirection(DcMotor.Direction.REVERSE);
        BL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BR.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotor.Direction.FORWARD);
        launcher.setDirection(DcMotor.Direction.REVERSE);

        // =================================
        // SERVO DIRECTIONS
        // =================================

        servo0.setDirection(DcMotorSimple.Direction.REVERSE);
        servo1.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeServo.setDirection(DcMotorSimple.Direction.FORWARD);

        // Reverse servo1 if the servos face
        // opposite directions mechanically.

        // =================================
        // ZERO POWER BEHAVIOR
        // =================================

        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // =================================
        // MOTOR MODES
        // =================================

        FL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Start servos stopped
        servo0.setPower(0);
        servo1.setPower(0);
        intakeServo.setPower(0);

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // =================================
            // MECANUM DRIVE
            // =================================

            double y = gamepad1.left_stick_x;
            double x = -gamepad1.left_stick_y;
            double rx = gamepad1.right_stick_x;

            // Normalize motor power
            double denominator = Math.max(
                    Math.abs(y) + Math.abs(x) + Math.abs(rx),
                    1.0
            );

            double flPower = (y + x + rx) / denominator;
            double blPower = (y - x - rx) / denominator;
            double frPower = (y - x + rx) / denominator;
            double brPower = (y + x - rx) / denominator;

            // =================================
            // DRIVE SPEED CONTROL
            // =================================

            // Hold X for 100% speed
            // Release X to return to 85%
            double currentDriveSpeed =
                    gamepad1.x ? FULL_SPEED : DRIVE_SPEED;

            FL.setPower(flPower * currentDriveSpeed);
            BL.setPower(blPower * currentDriveSpeed);
            FR.setPower(frPower * currentDriveSpeed);
            BR.setPower(brPower * currentDriveSpeed);

            // =================================
            // INTAKE - EXPANSION HUB PORT 0
            // =================================

            double intakePower;

            if (gamepad1.right_bumper) {
                // R1: Reverse at 60%
                intakePower = -REVERSE_SPEED;
            } else {
                // R2: Variable forward speed
                intakePower = gamepad1.right_trigger;
            }

            intake.setPower(intakePower);

            // =================================
            // SERVOS - CONTROL HUB PORTS 0 & 1
            // =================================

            // R2 controls both servos together
            // Variable speed from 0% to 100%

            double servoPower = -gamepad1.left_trigger;

            servo0.setPower(servoPower);
            servo1.setPower(servoPower);

            if(gamepad1.x == true){
                intakeServo.setPower(1.0);
            } else if (gamepad1.y == true) {
                intakeServo.setPower(-1.0);
            } else {
                intakeServo.setPower(0);
            }

            // =================================
            // LAUNCHER - EXPANSION HUB PORT 1
            // =================================

            double launcherPower;

            if (gamepad1.left_bumper) {
                // L1: Reverse at 60%
                launcherPower = -REVERSE_SPEED;
            } else {
                // L2: Variable forward speed
                launcherPower = gamepad1.left_trigger;
            }

            launcher.setPower(launcherPower);

            // =================================
            // TELEMETRY
            // =================================

            telemetry.addData("Drive Speed Limit", currentDriveSpeed);
            telemetry.addData("Full Speed Active", gamepad1.x);

            telemetry.addData("Forward/Back", y);
            telemetry.addData("Strafe", x);
            telemetry.addData("Rotate", rx);

            telemetry.addData("Intake Power", intakePower);
            telemetry.addData("Launcher Power", launcherPower);

            telemetry.addData("Servo 0 Power", servoPower);
            telemetry.addData("Servo 1 Power", servoPower);

            telemetry.update();
        }

        // =================================
        // STOP ALL MOTORS AND SERVOS
        // =================================

        FL.setPower(0);
        FR.setPower(0);
        BL.setPower(0);
        BR.setPower(0);

        intake.setPower(0);
        launcher.setPower(0);

        servo0.setPower(0);
        servo1.setPower(0);
    }
}
