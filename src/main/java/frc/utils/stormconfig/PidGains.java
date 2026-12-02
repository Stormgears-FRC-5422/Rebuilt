package frc.utils.stormconfig;

/**
 * Closed-loop gains, written in a config file as
 * {@code { _type = PidGains, kP = 40.0, kD = 0.8 }}. Gains left out are 0.
 *
 * <p>The gains are plain numbers: their units depend on how the motor controller is set up
 * (position or velocity control, rotations or degrees, volts or duty cycle), so nothing here can
 * check them. Copy them into your controller's own config, e.g. CTRE's Slot0Configs or REV's
 * closedLoop config. It has no vendor code, so it works with any controller.
 *
 * <p>As a tunable, each gain shows on the dashboard as its own number, e.g. Tunables/TURRET/GAINS/kP.
 * Edits are staged until Tunables/TURRET/GAINS/Apply is pressed, then arrive together.
 */
public record PidGains(double kP, double kI, double kD, double kS, double kV, double kA, double kG) {}
