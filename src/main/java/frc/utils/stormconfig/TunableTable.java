package frc.utils.stormconfig;

/**
 * Tunables defined in code instead of a config file: dashboard buttons and test values whose
 * starting value isn't worth configuring per robot, such as a "HOME THE INTAKE" button.
 *
 * <p>They are the same {@link Tunable}s config values use, published under {@code Tunables/NAME/KEY}
 * by {@link TunableBackend}, so they move to WPILib 2027's tunables along with config tunables.
 *
 * <pre>{@code
 * private final TunableTable table = new TunableTable("MotorTester");
 * public final Tunable<Boolean> homeIntake = table.bool("homeIntake", false);
 * }</pre>
 *
 * A table named like a config section (e.g. "Drive") shares that section's {@code onTune}.
 */
public final class TunableTable {
    private final String name;
    private final TunableSection section;

    public TunableTable(String name) {
        this.name = name;
        this.section = TunableBackend.section(name);
    }

    /** A true/false value, shown on the dashboard as Tunables/NAME/KEY. */
    public Tunable<Boolean> bool(String key, boolean initialValue) {
        Tunable<Boolean> tunable = create(key, initialValue);
        TunableBackend.publishBoolean(tunable);
        return tunable;
    }

    /** A number, shown on the dashboard as Tunables/NAME/KEY. */
    public Tunable<Double> number(String key, double initialValue) {
        Tunable<Double> tunable = create(key, initialValue);
        TunableBackend.publishDouble(tunable, Double::doubleValue, n -> n, null);
        return tunable;
    }

    /** A string, shown on the dashboard as Tunables/NAME/KEY. */
    public Tunable<String> string(String key, String initialValue) {
        Tunable<String> tunable = create(key, initialValue);
        TunableBackend.publishString(tunable);
        return tunable;
    }

    /**
     * Runs {@code callback} on the robot thread, once per loop in which the dashboard changed any
     * tunable in this table. Not run for changes made by code with set().
     */
    public void onTune(Runnable callback) {
        section.onTune(callback);
    }

    private <T> Tunable<T> create(String key, T initialValue) {
        if (key.isEmpty() || key.contains(".")) {
            // The backend splits a tunable's path at its last '.' into table and key
            throw new IllegalArgumentException("tunable key \"" + key + "\" in " + name + " can't be empty or contain '.'");
        }
        return new Tunable<>(name + "." + key, initialValue, section);
    }
}
