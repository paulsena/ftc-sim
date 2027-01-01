package org.ngicollective.ftcsim.physics;

import static java.nio.charset.StandardCharsets.UTF_8;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.ngicollective.ftcsim.behavior.ImuBehaviors;
import org.ngicollective.ftcsim.camera.GameElement;
import org.ngicollective.ftcsim.camera.Structure;
import org.ngicollective.ftcsim.camera.TestBalls;
import org.ngicollective.ftcsim.camera.Vec3;
import org.ngicollective.ftcsim.hardware.FakeHardwareMap;
import org.ngicollective.ftcsim.sim.FieldConfig;
import org.ngicollective.ftcsim.sim.Pose2d;
import org.ngicollective.ftcsim.sim.RobotConfig;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Collections;

/** Balls a robot starts with: carried until the feeder servo pushes them into the launcher. */
class FeederTest {

    private static final double TICK = 0.02;

    private static final String FEEDER = "\"feeder\": { \"launcher\": \"flywheel\","
            + " \"feedPosition\": 0.5, \"forwardMetres\": 0.10, \"leftMetres\": 0.0,"
            + " \"heightMetres\": 0.20 }";

    private static String motor(String name, String role, String rpm) {
        return "\"" + name + "\": { \"role\": \"" + role + "\", \"mirrored\": false, \"rpm\": "
                + rpm + ", \"ticksPerRevolution\": 537.7 }";
    }

    private static String robotJson(String servo) {
        return "{ \"version\": 1, \"name\": \"Feeder\","
                + "\"chassis\": { \"widthMetres\": 0.38, \"lengthMetres\": 0.40,"
                + " \"heightMetres\": 0.05, \"deckHeightMetres\": 0.105, \"massKilograms\": 14.0 },"
                + "\"drivetrain\": { \"type\": \"mecanum\", \"wheelRadiusMetres\": 0.048,"
                + " \"gearRatio\": 1.0, \"trackWidthMetres\": 0.32, \"wheelBaseMetres\": 0.29,"
                + " \"strafeEfficiency\": 0.8, \"gripCoefficient\": 0.9 },"
                + "\"imu\": { \"name\": \"imu\" },"
                + "\"camera\": { \"name\": \"Webcam 1\", \"forwardMetres\": 0.16,"
                + " \"leftMetres\": 0.0, \"yawDegrees\": 0.0, \"pitchDegrees\": 35.0,"
                + " \"rollDegrees\": 0.0, \"framesPerSecond\": 30.0 },"
                + "\"motors\": {" + motor("FL", "frontLeft", "312.0") + ","
                + motor("FR", "frontRight", "312.0") + "," + motor("BL", "backLeft", "312.0") + ","
                + motor("BR", "backRight", "312.0") + ","
                + motor("flywheel", "launcher", "6000.0") + "},"
                + "\"launchers\": { \"flywheel\": { \"wheelRadiusMetres\": 0.0508,"
                + " \"transferEfficiency\": 0.5, \"spinUpSeconds\": 1.0, \"exitYawDegrees\": 0.0,"
                + " \"exitPitchDegrees\": 75.0, \"mouth\": { \"forwardMetres\": 0.24,"
                + " \"leftMetres\": 0.0, \"heightMetres\": 0.06, \"lengthMetres\": 0.06,"
                + " \"widthMetres\": 0.20, \"tallMetres\": 0.12 } } },"
                + "\"servos\": { \"feeder\": { " + servo + " } } }";
    }

    @TempDir
    Path directory;

    private FakeHardwareMap hardware;
    private FieldPhysics world;

    private RobotConfig load(String servo) throws IOException {
        Path file = directory.resolve("robot.json");
        Files.write(file, robotJson(servo).getBytes(UTF_8));
        return RobotConfig.load(file);
    }

    private static GameElement preload() {
        return TestBalls.pollen(0.0, 0.0).asPreload();
    }

    @BeforeEach
    void twoBallsAboard() throws IOException {
        RobotConfig robot = load("\"type\": \"positional\", " + FEEDER);
        FakeHardwareMap.Builder builder = FakeHardwareMap.builder()
                .addImu("imu", ImuBehaviors.followingChassis()).addServo("feeder");
        for (String motor : robot.motors().keySet()) {
            builder.addMotor(motor);
        }
        hardware = builder.withDrivetrain(robot, FieldConfig.standard()).withMechanisms(robot)
                .build();
        for (String motor : robot.motors().keySet()) {
            hardware.motor(motor).state().setMaxSpeed(robot.motors().get(motor).rpm(), 537.7);
        }
        world = FieldPhysics.of(Arrays.asList(preload(), preload()),
                Collections.<Structure>emptyList(), FieldConfig.standard(), robot);
        hardware.setPhysics(world);
    }

    private void run(double seconds) {
        for (int tick = 0; tick < Math.round(seconds / TICK); tick++) {
            hardware.advance(TICK);
        }
    }

    private Vec3 ball(int index) {
        return world.elements().get(index).centre();
    }

    private void stroke() {
        hardware.servo.get("feeder").setPosition(1.0);
        run(0.1);
        hardware.servo.get("feeder").setPosition(0.0);
        run(0.1);
    }

    @Test
    void carriedBallsRideAlongHoweverTheWheelTurns() {
        hardware.drive().setPose(new Pose2d(-1.0, 0.5, Math.PI / 2.0));
        hardware.motor("flywheel").setPower(0.4);
        for (String wheel : new String[] {"FL", "FR", "BL", "BR"}) {
            hardware.motor(wheel).setPower(0.3);
        }
        run(1.0);

        Pose2d robot = hardware.drive().pose();
        assertTrue(robot.y() > 0.6, "the robot should have driven off, not be at " + robot);
        assertEquals(robot.x(), ball(0).x(), 0.01);
        assertEquals(robot.y() + 0.10, ball(0).y(), 0.01);
        assertEquals(0.20, ball(0).z(), 1e-6);
        assertEquals(ball(0).y() - 0.071, ball(1).y(), 0.01, "the second queues behind the first");
    }

    @Test
    void oneStrokeFiresOneBall() {
        hardware.motor("flywheel").setPower(0.4);
        run(0.5);
        hardware.servo.get("feeder").setPosition(1.0);
        run(0.2);
        assertTrue(ball(0).z() > 0.5, "the first ball should be flying, not at " + ball(0));
        run(0.5);
        assertEquals(0.20, ball(1).z(), 1e-6, "holding the servo up feeds nothing more");

        hardware.servo.get("feeder").setPosition(0.0);
        run(0.1);
        hardware.servo.get("feeder").setPosition(1.0);
        run(0.2);
        assertTrue(ball(1).z() > 0.5, "the second stroke should fire the second ball");
        stroke();
        assertFalse(world.feed("feeder"), "and then there are none left");
    }

    @Test
    void feedingAStoppedWheelDropsTheBall() {
        stroke();
        run(1.0);
        assertEquals(0.0355, ball(0).z(), 0.005, "the ball should be lying on the tiles");
    }

    @Test
    void aRobotWithNoFeederRefusesAPreload() throws IOException {
        RobotConfig robot = load("\"type\": \"positional\"");
        IllegalArgumentException refused = assertThrows(IllegalArgumentException.class,
                () -> FieldPhysics.of(Collections.singletonList(preload()),
                        Collections.<Structure>emptyList(), FieldConfig.standard(), robot));
        assertTrue(refused.getMessage().contains("feeder"), refused.getMessage());
    }

    @Test
    void aFeederIsCheckedWhenTheFileLoads() {
        assertThrows(IllegalArgumentException.class,
                () -> load("\"type\": \"continuous\", " + FEEDER));
        IllegalArgumentException unknown = assertThrows(IllegalArgumentException.class,
                () -> load("\"type\": \"positional\", " + FEEDER.replace("flywheel", "flywhel")));
        assertTrue(unknown.getMessage().contains("flywhel"), unknown.getMessage());
    }
}
