package frc.utils.stormconfig;

import static edu.wpi.first.units.Units.Degrees;
import static org.junit.jupiter.api.Assertions.*;

import com.typesafe.config.ConfigFactory;

import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.measure.Angle;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.Test;

class TunableTest {

    /** A node over a one-file project; each test uses its own section so the shared backend doesn't mix them. */
    private static StormConfig.Node node(String base) {
        ConfigProject p = new ConfigProject(name -> {
            if (!name.equals("config.conf")) {
                throw new IllegalArgumentException("no file " + name);
            }
            return ConfigFactory.parseString(base);
        });
        return new StormConfig.Node(p.merged(List.of()), p.schema(), List.of());
    }

    /** Stands in for the dashboard: another publisher on the tunable's topic. */
    private static DoublePublisher dashboard(String table, String key) {
        return NetworkTableInstance.getDefault().getTable("Tunables/" + table).getDoubleTopic(key).publish();
    }

    @Test
    void dashboardChangesReachTheValueAndRunOnTuneOnce() {
        StormConfig.Node n = node("A { P = 1.5, Q = 2.5, _tunables = [\"P\", \"Q\"] }");
        Tunable<Double> p = n.tunable("A.P");
        Tunable<Double> q = n.tunable("A.Q");
        int[] calls = {0};
        n.section("A").onTune(() -> calls[0]++);

        TunableBackend.update();
        assertEquals(0, calls[0], "publishing the config value isn't a tune");

        dashboard("A", "P").set(3.0);
        dashboard("A", "Q").set(4.0);
        TunableBackend.update();
        assertEquals(3.0, p.get());
        assertEquals(4.0, q.get());
        assertEquals(1, calls[0], "one call per loop, however many values changed");

        TunableBackend.update();
        assertEquals(1, calls[0]);
    }

    @Test
    void setInCodeIsPublishedButIsNotATune() {
        StormConfig.Node n = node("B { ON = true, _tunables = [\"ON\"] }");
        Tunable<Boolean> on = n.tunable("B.ON");
        int[] calls = {0};
        n.section("B").onTune(() -> calls[0]++);

        on.set(false);
        TunableBackend.update();
        assertFalse(NetworkTableInstance.getDefault().getTable("Tunables/B").getBooleanTopic("ON").subscribe(true).get());
        assertEquals(0, calls[0]);
    }

    @Test
    void unitValuesShowInTheConfigUnit() {
        StormConfig.Node n = node("C { ANGLE = \"15 deg\", _tunables = [\"ANGLE\"] }");
        Tunable<Angle> angle = n.tunable("C.ANGLE");
        TunableBackend.update();
        assertEquals(15.0, NetworkTableInstance.getDefault().getTable("Tunables/C").getDoubleTopic("ANGLE").subscribe(0).get(), 1e-9);

        dashboard("C", "ANGLE").set(30.0);
        TunableBackend.update();
        assertEquals(30.0, angle.get().in(Degrees), 1e-9);
    }

    @Test
    void pidGainsTuneOneNumberPerGain() {
        StormConfig.Node n = node("E { GAINS = { _type = PidGains, kP = 1.0, kD = 0.5 }, _tunables = [\"GAINS\"] }");
        Tunable<PidGains> gains = n.tunable("E.GAINS");
        int[] calls = {0};
        n.section("E").onTune(() -> calls[0]++);
        TunableBackend.update();
        var kI = NetworkTableInstance.getDefault().getTable("Tunables/E/GAINS").getDoubleTopic("kI").subscribe(-1);
        assertEquals(0.0, kI.get(), "gains left out are published as 0");

        // Edits in separate loops are only staged; code keeps the applied gains
        dashboard("E/GAINS", "kP").set(2.0);
        TunableBackend.update();
        dashboard("E/GAINS", "kD").set(0.7);
        TunableBackend.update();
        assertEquals(new PidGains(1.0, 0, 0.5, 0, 0, 0, 0), gains.get());
        assertEquals(0, calls[0]);

        // Apply sends them all at once and resets the button
        var apply = NetworkTableInstance.getDefault().getTable("Tunables/E/GAINS").getBooleanTopic("Apply");
        apply.publish().set(true);
        TunableBackend.update();
        assertEquals(new PidGains(2.0, 0, 0.7, 0, 0, 0, 0), gains.get());
        assertEquals(1, calls[0]);
        assertFalse(apply.subscribe(true).get(), "Apply is a momentary button");

        // Apply with nothing new isn't a tune
        apply.publish().set(true);
        TunableBackend.update();
        assertEquals(1, calls[0]);

        gains.set(new PidGains(3.0, 0.1, 0.7, 0, 0, 0, 0));
        TunableBackend.update();
        assertEquals(0.1, kI.get(), "a value set in code is published field by field");
        assertEquals(1, calls[0]);
    }

    @Test
    void codeDefinedTunablesWorkLikeConfigTunables() {
        TunableTable table = new TunableTable("Panel");
        Tunable<Boolean> button = table.bool("HOME THE INTAKE", false);
        Tunable<Double> speed = table.number("speed", 0.5);
        int[] calls = {0};
        table.onTune(() -> calls[0]++);
        TunableBackend.update();
        assertEquals("Panel.HOME THE INTAKE", button.path());
        assertEquals(0.5, NetworkTableInstance.getDefault().getTable("Tunables/Panel").getDoubleTopic("speed").subscribe(0).get());

        // A dashboard button press reaches the value; code resets it, which isn't a tune
        var pressed = NetworkTableInstance.getDefault().getTable("Tunables/Panel").getBooleanTopic("HOME THE INTAKE");
        pressed.publish().set(true);
        TunableBackend.update();
        assertTrue(button.get());
        assertEquals(1, calls[0]);

        button.set(false);
        TunableBackend.update();
        assertFalse(pressed.subscribe(true).get(), "a value set in code is published");
        assertEquals(1, calls[0]);

        dashboard("Panel", "speed").set(0.8);
        TunableBackend.update();
        assertEquals(0.8, speed.get());

        assertThrows(IllegalArgumentException.class, () -> table.bool("a.b", false));
    }

    @Test
    void aFailingCallbackDoesNotStopTheOthers() {
        StormConfig.Node n = node("D { X = 1, _tunables = [\"X\"] }");
        Tunable<Integer> x = n.tunable("D.X");
        int[] calls = {0};
        n.section("D").onTune(() -> {
            throw new IllegalStateException("deliberate test failure");
        });
        n.section("D").onTune(() -> calls[0]++);

        // Capture the report instead of printing it (and starting the HAL) like the robot does
        List<String> reports = new ArrayList<>();
        var robotReporter = TunableSection.errorReporter;
        TunableSection.errorReporter = (message, trace) -> reports.add(message);
        try {
            dashboard("D", "X").set(7.0);
            TunableBackend.update();
        } finally {
            TunableSection.errorReporter = robotReporter;
        }
        assertEquals(7, x.get());
        assertEquals(1, calls[0], "the other callback still ran");
        assertEquals(List.of("onTune callback for D failed: java.lang.IllegalStateException: deliberate test failure"), reports);
    }
}
