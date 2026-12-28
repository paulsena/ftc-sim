package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Drives, picks up POLLEN and launches it from the fixed launcher on the front of the robot.
 *
 * <p>The launcher has no storage or trigger: a ball goes as soon as the intake feeds it to the
 * turning flywheel. So spin up first, wait for READY, and only then collect.</p>
 *
 * <ul>
 *   <li>Left stick drives, right stick turns.</li>
 *   <li>Options turns the flywheel on and off.</li>
 *   <li>D-pad up and down change its speed; d-pad right goes back to the default.</li>
 *   <li>Left trigger runs the intake; d-pad left runs it backwards.</li>
 * </ul>
 */
@TeleOp(name = "Launcher", group = "Linear OpMode")
public class LauncherTeleOp extends LinearOpMode {

    /** Reaches a raised CELL from a ball about 0.9 m in front of it. */
    public static final double DEFAULT_RPM = 2100.0;

    static final double STEP_RPM = 50.0;
    static final double MAX_RPM = 6000.0;

    /** A shot this close to the chosen speed still lands in the CELL. */
    private static final double READY_FRACTION = 0.03;

    /** A bare goBILDA 5203. */
    private static final double TICKS_PER_REVOLUTION = 28.0;

    private final MecanumMovement movement = new MecanumMovement();

    @Override
    public void runOpMode() {
        DriveHardware drive = DriveHardware.initWithoutEncoders(hardwareMap);
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        CRServo intake = hardwareMap.get(CRServo.class, "intake");
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        JoystickInput leftStick = new JoystickInput();
        JoystickInput rightStick = new JoystickInput();
        double targetRpm = DEFAULT_RPM;
        boolean spinning = false;
        boolean wasOptions = false;
        boolean wasUp = false;
        boolean wasDown = false;

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            leftStick.update(gamepad1.left_stick_x, -gamepad1.left_stick_y);
            rightStick.update(gamepad1.right_stick_x, gamepad1.right_stick_y);
            drive.setPowers(movement.calculate(leftStick, rightStick));

            boolean options = gamepad1.options;
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            if (options && !wasOptions) {
                spinning = !spinning;
            }
            if (up && !wasUp) {
                targetRpm = Math.min(MAX_RPM, targetRpm + STEP_RPM);
            }
            if (down && !wasDown) {
                targetRpm = Math.max(0.0, targetRpm - STEP_RPM);
            }
            if (gamepad1.dpad_right) {
                targetRpm = DEFAULT_RPM;
            }
            wasOptions = options;
            wasUp = up;
            wasDown = down;

            if (spinning) {
                flywheel.setVelocity(targetRpm / 60.0 * TICKS_PER_REVOLUTION);
            } else {
                flywheel.setPower(0.0);
            }
            intake.setPower(gamepad1.dpad_left ? -1.0 : gamepad1.left_trigger);

            double rpm = flywheel.getVelocity() * 60.0 / TICKS_PER_REVOLUTION;
            boolean ready = spinning && targetRpm > 0.0
                    && Math.abs(rpm - targetRpm) <= targetRpm * READY_FRACTION;
            telemetry.addData("Launcher", !spinning ? "OFF" : ready ? "READY" : "changing speed");
            telemetry.addData("Flywheel", "%.0f rpm, set to %.0f", rpm, targetRpm);
            telemetry.addData("Intake", "%.1f", intake.getPower());
            telemetry.update();
        }

        drive.stop();
        flywheel.setPower(0.0);
        intake.setPower(0.0);
    }
}
