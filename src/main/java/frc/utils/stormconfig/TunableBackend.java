package frc.utils.stormconfig;

import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringEntry;
import edu.wpi.first.networktables.Topic;

import frc.utils.stormconfig.ConfigTypes.CompoundType;
import frc.utils.stormconfig.ConfigTypes.Field;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleFunction;
import java.util.function.ToDoubleFunction;

/**
 * Connects {@link Tunable}s to the dashboard through NetworkTables, under "Tunables/SECTION/KEY".
 * This is the only class that knows how tunables are published: on WPILib 2027 it becomes a thin
 * layer over {@code org.wpilib.tunable} (publishDouble/publishBoolean with a getter and setter,
 * and an onTune hook that marks the section), and Robot no longer needs to call {@link #update}.
 */
public final class TunableBackend {
    private static final String ROOT = "Tunables";

    private static final List<Runnable> bindings = new ArrayList<>();
    private static final Map<String, TunableSection> sections = new LinkedHashMap<>();

    private TunableBackend() {}

    /**
     * Picks up dashboard changes, publishes values changed by code, then runs the onTune callbacks
     * of every section that changed. Call once per loop from Robot.robotPeriodic.
     */
    public static void update() {
        List<Runnable> toUpdate;
        List<TunableSection> toNotify;
        synchronized (TunableBackend.class) {
            toUpdate = List.copyOf(bindings);
            toNotify = List.copyOf(sections.values());
        }
        toUpdate.forEach(Runnable::run);
        // Callbacks run after every value is updated, so they see all of this loop's changes
        toNotify.forEach(TunableSection::runCallbacks);
    }

    static synchronized TunableSection section(String path) {
        return sections.computeIfAbsent(path, TunableSection::new);
    }

    /** A number on the dashboard; {@code unit} (may be null) is shown as a topic property. */
    static <T> void publishDouble(Tunable<T> tunable, ToDoubleFunction<T> toNumber, DoubleFunction<T> fromNumber,
            String unit) {
        double initial = toNumber.applyAsDouble(tunable.get());
        DoubleEntry entry = table(tunable).getDoubleTopic(key(tunable)).getEntry(initial);
        describe(entry.getTopic(), unit);
        entry.set(initial);
        double[] last = {initial};
        add(() -> {
            // entry.get() reads NetworkTables' local copy; nothing goes over the network unless a value changed
            double remote = entry.get();
            if (Double.compare(remote, last[0]) != 0) {
                last[0] = remote;
                T value = fromNumber.apply(remote);
                // Measure.toString uses base units and symbols like ° that Windows consoles garble
                tunable.tune(value, unit == null ? String.valueOf(value) : remote + " " + unit);
            }
            if (tunable.takeSetInCode()) {
                last[0] = toNumber.applyAsDouble(tunable.get());
                entry.set(last[0]);
            }
        });
    }

    static void publishBoolean(Tunable<Boolean> tunable) {
        boolean initial = tunable.get();
        BooleanEntry entry = table(tunable).getBooleanTopic(key(tunable)).getEntry(initial);
        describe(entry.getTopic(), null);
        entry.set(initial);
        boolean[] last = {initial};
        add(() -> {
            boolean remote = entry.get();
            if (remote != last[0]) {
                last[0] = remote;
                tunable.tune(remote, String.valueOf(remote));
            }
            if (tunable.takeSetInCode()) {
                last[0] = tunable.get();
                entry.set(last[0]);
            }
        });
    }

    static void publishString(Tunable<String> tunable) {
        String initial = tunable.get();
        StringEntry entry = table(tunable).getStringTopic(key(tunable)).getEntry(initial);
        describe(entry.getTopic(), null);
        entry.set(initial);
        String[] last = {initial};
        add(() -> {
            String remote = entry.get();
            if (!remote.equals(last[0])) {
                last[0] = remote;
                tunable.tune(remote, "\"" + remote + "\"");
            }
            if (tunable.takeSetInCode()) {
                last[0] = tunable.get();
                entry.set(last[0]);
            }
        });
    }

    /** The button under a compound tunable's table that sends its staged edits, e.g. Tunables/TURRET/GAINS/Apply. */
    static final String APPLY = "Apply";

    /**
     * A compound value such as PidGains, as one number per field under its own table, e.g.
     * Tunables/TURRET/GAINS/kP, plus an Apply button. Dashboard edits are only staged: code keeps
     * the last applied value until Apply is pressed, then gets every staged edit at once. That way
     * the motor never runs a half-edited set of gains (a new kP with the old kD).
     */
    static void publishCompound(Tunable<Object> tunable, CompoundType type) {
        NetworkTable fieldTable = table(tunable).getSubTable(key(tunable));
        Map<String, Double> values = type.fieldsOf().apply(tunable.get());
        Map<String, Double> applied = new LinkedHashMap<>(); // in field order, for the log
        Map<String, DoubleEntry> entries = new LinkedHashMap<>();
        for (Field field : type.fields()) {
            double initial = values.get(field.name());
            applied.put(field.name(), initial);
            DoubleEntry entry = fieldTable.getDoubleTopic(field.name()).getEntry(initial);
            entry.set(initial);
            entries.put(field.name(), entry);
        }
        Map<String, Double> staged = new LinkedHashMap<>(applied);
        BooleanEntry apply = fieldTable.getBooleanTopic(APPLY).getEntry(false);
        apply.set(false);
        add(() -> {
            for (Map.Entry<String, DoubleEntry> e : entries.entrySet()) {
                double remote = e.getValue().get();
                if (Double.compare(remote, staged.get(e.getKey())) != 0) {
                    staged.put(e.getKey(), remote);
                    System.out.println("Tunable " + tunable.path() + "." + e.getKey() + " = " + remote
                            + " staged; press " + APPLY + " to use it");
                }
            }
            if (apply.get()) {
                apply.set(false); // a momentary button
                List<String> changed = new ArrayList<>();
                staged.forEach((name, value) -> {
                    if (Double.compare(value, applied.get(name)) != 0) {
                        changed.add(name + " = " + value);
                    }
                });
                if (!changed.isEmpty()) {
                    applied.putAll(staged);
                    tunable.tune(type.build().apply(applied), String.join(", ", changed));
                }
            }
            if (tunable.takeSetInCode()) {
                // Code's value replaces both the applied value and any unapplied edits
                applied.putAll(type.fieldsOf().apply(tunable.get()));
                staged.putAll(applied);
                applied.forEach((name, value) -> entries.get(name).set(value));
            }
        });
    }

    private static synchronized void add(Runnable binding) {
        bindings.add(binding);
    }

    /** "Tunables/TURRET" for TURRET.TURRET_P. */
    private static NetworkTable table(Tunable<?> tunable) {
        String path = tunable.path();
        String section = path.substring(0, path.lastIndexOf('.'));
        return NetworkTableInstance.getDefault().getTable(ROOT + "/" + section.replace('.', '/'));
    }

    private static String key(Tunable<?> tunable) {
        return tunable.path().substring(tunable.path().lastIndexOf('.') + 1);
    }

    private static void describe(Topic topic, String unit) {
        if (unit != null) {
            topic.setProperty("unit", "\"" + unit + "\"");
        }
    }
}
