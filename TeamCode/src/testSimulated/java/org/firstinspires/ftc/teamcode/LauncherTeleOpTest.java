package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.simulated.ExampleRobot;
import org.junit.Test;
import org.ngicollective.ftcsim.camera.GameElement;
import org.ngicollective.ftcsim.hardware.FakeHardwareMap;
import org.ngicollective.ftcsim.harness.LinearOpModeHarness;
import org.ngicollective.ftcsim.harness.OpModeHarness;
import org.ngicollective.ftcsim.physics.FieldPhysics;
import org.ngicollective.ftcsim.physics.PivotState;
import org.ngicollective.ftcsim.season.BioBuzzElements;
import org.ngicollective.ftcsim.season.BioBuzzField;
import org.ngicollective.ftcsim.season.BioBuzzHive;
import org.ngicollective.ftcsim.season.BioBuzzScore;
import org.ngicollective.ftcsim.sim.Pose2d;

import java.util.Collections;
import java.util.List;

/** The launcher OpMode on the example robot, down to the points on the board. */
public class LauncherTeleOpTest {

    private static final double TICK = 0.02;
    private static final double BALL_X = -BioBuzzHive.HIVE_OFFSET_METRES;
    private static final double BALL_Y = -1.26;
    private static final BioBuzzField.HiveTip RED = BioBuzzField.HiveTip.AUDIENCE_UP;
    private static final BioBuzzField.HiveTip BLUE = BioBuzzField.HiveTip.AUDIENCE_DOWN;

    private final ExampleRobot robot = new ExampleRobot();
    private final FakeHardwareMap hardware = robot.create();
    private final LauncherTeleOp opMode = new LauncherTeleOp();
    private final LinearOpModeHarness harness = OpModeHarness.forLinear(opMode, hardware);

    private void run(double seconds) throws Exception {
        for (int tick = 0; tick < Math.round(seconds / TICK); tick++) {
            harness.advance(TICK);
        }
    }

    private double rpm() {
        return hardware.motor("flywheel").getVelocity() * 60.0 / 28.0;
    }

    /**
     * Waits, with simulated time stopped, until the OpMode has acted on the gamepad as it is now.
     *
     * <p>The OpMode loops on its own thread, which simulated time does not wait for. The intake
     * echoes the trigger, so two changes of it in a row prove one whole loop in between.</p>
     */
    private void settle() throws Exception {
        float trigger = opMode.gamepad1.left_trigger;
        echo(0.25f);
        echo(0.5f);
        echo(trigger);
    }

    private void echo(float trigger) throws Exception {
        CRServo intake = hardware.get(CRServo.class, "intake");
        opMode.gamepad1.left_trigger = trigger;
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (Math.abs(intake.getPower() - trigger) > 1e-3) {
            assertTrue("the OpMode stopped reading the gamepad", System.nanoTime() < deadline);
            Thread.sleep(1);
        }
    }

    private void start() throws Exception {
        harness.launch();
        harness.pressStart();
        settle();
    }

    private void tapOptions() throws Exception {
        opMode.gamepad1.options = true;
        settle();
        opMode.gamepad1.options = false;
        settle();
    }

    @Test
    public void theDriverSetsTheFlywheelSpeed() throws Exception {
        start();
        run(0.5);
        assertEquals("nothing should spin until asked", 0.0, rpm(), 1.0);

        tapOptions();
        run(2.0);
        assertEquals(LauncherTeleOp.DEFAULT_RPM, rpm(), 5.0);

        opMode.gamepad1.dpad_up = true;
        settle();
        run(0.5);
        opMode.gamepad1.dpad_up = false;
        settle();
        run(0.5);
        assertEquals("one press is one step, however long it is held",
                LauncherTeleOp.DEFAULT_RPM + LauncherTeleOp.STEP_RPM, rpm(), 5.0);

        tapOptions();
        run(5.0);
        assertEquals("and options turns it off again", 0.0, rpm(), 1.0);
        harness.pressStop();
        harness.awaitCompletion(5000);
    }

    @Test
    public void aBallCollectedAtSpeedScores() throws Exception {
        List<GameElement> balls =
                Collections.singletonList(BioBuzzElements.pollen(BALL_X, BALL_Y));
        // Far enough back that the ball starts outside the intake and has to be driven onto.
        hardware.drive().setPose(new Pose2d(BALL_X, BALL_Y - 0.32, Math.PI / 2.0));
        FieldPhysics world = FieldPhysics.of(balls, BioBuzzHive.all(RED, BLUE), robot.field(),
                robot.config());
        hardware.setPhysics(world);

        start();
        tapOptions();
        run(2.0);
        assertEquals("the ball should wait to be collected", BALL_Y,
                world.elements().get(0).centre().y(), 0.01);

        opMode.gamepad1.left_trigger = 1.0f;
        opMode.gamepad1.left_stick_y = -0.3f;
        settle();
        run(0.4);
        opMode.gamepad1.left_stick_y = 0.0f;
        settle();
        run(3.0);
        harness.pressStop();
        harness.awaitCompletion(5000);

        BioBuzzScore score = BioBuzzScore.of(BioBuzzHive.cellVolumes(RED, BLUE),
                world.elements(), PivotState.swingsOf(world.pivots()));
        assertTrue("the ball should be in the raised CELL, not at "
                + world.elements().get(0).centre(), score.redPoints() >= 2);
    }
}
