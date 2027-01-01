package org.ngicollective.ftcsim.sim;

/**
 * A servo that pushes the balls a robot carries into a launcher, one per stroke.
 *
 * <p>Without one, a ball touching a launcher goes as soon as the wheel turns, so there is nowhere
 * for a robot to keep a ball while its flywheel spins up. A feeder holds the balls a scenario marks
 * {@code preloaded}, and releases the next one each time its horn rises past
 * {@link #feedPosition()}. The horn has to come back below it before it can feed again.</p>
 */
public final class FeederConfig {

    private final String launcher;
    private final double feedPosition;
    private final double forwardMetres;
    private final double leftMetres;
    private final double heightMetres;

    private FeederConfig(String launcher, double feedPosition, double forwardMetres,
                         double leftMetres, double heightMetres) {
        this.launcher = launcher;
        this.feedPosition = feedPosition;
        this.forwardMetres = forwardMetres;
        this.leftMetres = leftMetres;
        this.heightMetres = heightMetres;
    }

    static FeederConfig from(ConfigJson json) {
        return new FeederConfig(
                json.string("launcher"),
                json.fraction("feedPosition"),
                json.number("forwardMetres"),
                json.number("leftMetres"),
                json.positive("heightMetres"));
    }

    /** The motor of the launcher this feeds, as named under {@code launchers}. */
    public String launcher() {
        return launcher;
    }

    /** How far up its 0 to 1 travel the horn is when the ball reaches the wheel. */
    public double feedPosition() {
        return feedPosition;
    }

    /** Where the next ball to go waits, ahead of the robot's centre. Later ones queue behind it. */
    public double forwardMetres() {
        return forwardMetres;
    }

    public double leftMetres() {
        return leftMetres;
    }

    public double heightMetres() {
        return heightMetres;
    }
}
