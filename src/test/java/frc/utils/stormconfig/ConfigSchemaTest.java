package frc.utils.stormconfig;

import static edu.wpi.first.units.Units.Radians;
import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import com.typesafe.config.Config;
import com.typesafe.config.ConfigFactory;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.util.Color;

import frc.utils.stormconfig.ConfigSchema.ConfigSchemaException;
import frc.utils.stormconfig.ConfigSchema.ObjectShape;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.Test;

class ConfigSchemaTest {

    private static Config parse(String text) {
        return ConfigFactory.parseString(text);
    }

    /** A project made of in-memory files, by name. */
    private static ConfigProject project(Map<String, String> files) {
        return new ConfigProject(name -> {
            String text = files.get(name);
            if (text == null) {
                throw new IllegalArgumentException("no file " + name);
            }
            return parse(text);
        });
    }

    private static final List<String> SIM = List.of("robot.conf", "sim.conf");

    /** {@code base} as config.conf, an empty sim robot, and {@code override} as the sim file. */
    private static ConfigProject simProject(String base, String override) {
        return project(Map.of(
                "config.conf", base + "\nstormconfig { sim = \"robot.conf\", simExtra = \"sim.conf\" }",
                "robot.conf", "",
                "sim.conf", override));
    }

    /** Errors from layering {@code override} (as the sim file) on {@code base}. */
    private static List<String> check(String base, String override) {
        ConfigProject p = simProject(base, override);
        return p.check(p.schema(), SIM);
    }

    private static StormConfig.Node node(String base, String override) {
        ConfigProject p = simProject(base, override);
        return new StormConfig.Node(p.merged(SIM), p.schema(), SIM);
    }

    /** The schema of a project that is just this config.conf. */
    private static ObjectShape schemaOf(String base) {
        return project(Map.of("config.conf", base)).schema();
    }

    /** config.conf plus two robots. */
    private static ConfigProject twoRobots(String base, String robotA, String robotB) {
        return project(Map.of(
                "config.conf", base + "\nstormconfig.robots { \"aa\" = \"a.conf\", \"bb\" = \"b.conf\" }",
                "a.conf", robotA,
                "b.conf", robotB));
    }

    private static void assertOneError(List<String> errors, String containing) {
        assertEquals(1, errors.size(), errors.toString());
        assertTrue(errors.get(0).contains(containing), errors.get(0));
    }

    // ---------------------------------------------------------------- library behavior we rely on

    @Test
    void libraryKeepsNumberTextThroughMergeAndSubstitution() {
        // Typesafe Config parses 180.0 to the same Integer as 180; isDecimalLiteral depends on the
        // original text surviving. If a library upgrade breaks this, this test fails.
        Config c = ConfigFactory.parseString("b = 7.0\nc = 9").withFallback(parse("a = 180\nb = 1\nc = 1.5\nd = 1e3\nx = ${b}")).resolve();
        assertFalse(ConfigTypes.isDecimalLiteral(c.getValue("a")));
        assertTrue(ConfigTypes.isDecimalLiteral(c.getValue("b")));
        assertFalse(ConfigTypes.isDecimalLiteral(c.getValue("c")));
        assertTrue(ConfigTypes.isDecimalLiteral(c.getValue("d")));
        assertTrue(ConfigTypes.isDecimalLiteral(c.getValue("x")));
        assertEquals("7.0", ConfigTypes.numberText(c.getValue("b")));
    }

    // ---------------------------------------------------------------- scalar rules

    @Test
    void doubleNeedsDecimalPoint() {
        assertOneError(check("kP = 1.5", "kP = 52"), "write 52.0");
        assertEquals(List.of(), check("kP = 1.5", "kP = 52.0"));
    }

    @Test
    void intRejectsDecimalPoint() {
        assertOneError(check("canId = 1", "canId = 20.0"), "can't have a decimal point");
    }

    @Test
    void wholeNumberDoubleStaysDouble() {
        Object value = node("gear = 80.0", "").get("gear");
        assertEquals(Double.class, value.getClass());
    }

    @Test
    void stringCantReplaceNumber() {
        assertOneError(check("kP = 1.5", "kP = \"1.5\""), "should be double");
    }

    @Test
    void simFileTypoIsAnError() {
        assertOneError(check("SWERVE { STEER_KP = 1.0 }", "SWERVE.STEER_KPP = 2.0"), "can only override");
    }

    @Test
    void defaultsApplyWhenRobotDoesNotOverride() {
        assertEquals(List.of(), check("canId = 0\nkP = 0.0", "kP = 1.5"));
        assertEquals(0, (Integer) node("canId = 0\nkP = 0.0", "kP = 1.5").get("canId"));
    }

    // ---------------------------------------------------------------- the union of robot files

    @Test
    void robotOnlyKeyNeedNotBeInEveryRobot() {
        ConfigProject p = twoRobots("TURRET.LOG_PATH = \"Turret/\"", "TURRET.CAN_ID = 20", "");
        ObjectShape schema = p.schema();
        assertEquals(List.of(), p.checkAll(schema));

        StormConfig.Node a = new StormConfig.Node(p.merged(List.of("a.conf")), schema, List.of("a.conf"));
        a.require("TURRET", "Constants.TURRET");
        assertEquals(20, (Integer) a.get("TURRET.CAN_ID"));
    }

    @Test
    void usingAnUnconfiguredSectionFailsClearly() {
        ConfigProject p = twoRobots("TURRET.LOG_PATH = \"Turret/\"", "TURRET { CAN_ID = 20, GEAR = 80.0 }", "");
        StormConfig.Node b = new StormConfig.Node(p.merged(List.of("b.conf")), p.schema(), List.of("b.conf"));
        StormConfig.MissingConfigException e = assertThrows(StormConfig.MissingConfigException.class,
                () -> b.require("TURRET", "Constants.TURRET"));
        assertTrue(e.getMessage().contains("Constants.TURRET was used"), e.getMessage());
        assertTrue(e.getMessage().contains("TURRET.CAN_ID, TURRET.GEAR"), e.getMessage());
        assertTrue(e.getMessage().contains("Set them in b.conf"), e.getMessage());
    }

    @Test
    void keyHasOneTypeAcrossRobots() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class,
                () -> twoRobots("", "TURRET.GEAR = 80.0", "TURRET.GEAR = 80").schema());
        assertTrue(e.getMessage().contains("write 80.0"), e.getMessage());
    }

    @Test
    void nearMissKeysAreTypos() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class,
                () -> twoRobots("SWERVE.SNAP_TO_kP = 1.0", "SWERVE.SNAP_TO_KP = 2.0", "").schema());
        assertTrue(e.getMessage().contains("looks like a typo of SWERVE.SNAP_TO_kP"), e.getMessage());
    }

    @Test
    void simFileCantAddKeysEvenIfAnotherRobotHasThem() {
        ConfigProject p = project(Map.of(
                "config.conf", "toggles.useDrive = true\nstormconfig { robots { \"aa\" = \"a.conf\" }, sim = \"b.conf\", simExtra = \"sim.conf\" }",
                "a.conf", "TURRET.CAN_ID = 20",
                "b.conf", "",
                "sim.conf", "TURRET.CAN_ID = 5"));
        assertOneError(p.check(p.schema(), List.of("b.conf", "sim.conf")), "sim files can only override");
    }

    // ---------------------------------------------------------------- measures

    @Test
    void measureKeepsItsDimension() {
        assertOneError(check("offset = \"286 deg\"", "offset = \"1.5 m\""), "should be Angle");
        assertEquals(List.of(), check("offset = \"286 deg\"", "offset = \"5 rad\""));
    }

    @Test
    void measureDecodesToWpilibUnits() {
        Angle angle = node("offset = \"180 deg\"", "").get("offset");
        assertEquals(Math.PI, angle.baseUnitMagnitude(), 1e-9);
    }

    @Test
    void unknownUnitIsAnError() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class, () -> schemaOf("d = \"5 meters\""));
        assertTrue(e.getMessage().contains("unknown unit 'meters'"), e.getMessage());
    }

    // ---------------------------------------------------------------- compound types

    @Test
    void compoundAnglesNeedUnits() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class,
                () -> schemaOf("p = { _type = Pose2d, x = 1.0, y = 2.0, rotation = 90 }"));
        assertTrue(e.getMessage().contains("needs a unit"), e.getMessage());
    }

    @Test
    void compoundOverrideMergesFieldByField() {
        String base = "cam = { _type = Transform3d, x = 1.0, y = 2.0, z = 0.5, yaw = \"90 deg\" }";
        Transform3d t = node(base, "cam.yaw = \"180 deg\"").get("cam");
        assertEquals(1.0, t.getX(), 1e-9);
        assertEquals(Math.PI, t.getRotation().getZ(), 1e-9);
    }

    @Test
    void compoundTypeCantChange() {
        assertOneError(check("p = { _type = Pose2d, x = 1.0, y = 2.0 }", "p = { _type = Translation2d, x = 1.0, y = 2.0 }"),
                "should be Pose2d");
    }

    @Test
    void compoundUnknownFieldIsAnError() {
        List<String> errors = check("p = { _type = Pose2d, x = 1.0, y = 2.0 }", "p.z = 3.0");
        assertFalse(errors.isEmpty());
        assertTrue(errors.get(0).contains("unknown field 'z'"), errors.toString());
    }

    @Test
    void colorChannelsAreChecked() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class,
                () -> schemaOf("c = { _type = Color, r = 300, g = 0, b = 0 }"));
        assertTrue(e.getMessage().contains("0 to 255"), e.getMessage());
    }

    // ---------------------------------------------------------------- substitutions and lists

    @Test
    void substitutionUsesOverriddenValue() {
        String base = "SHARED.LOG_FOLDER = \"CustomLogs\"\nVISION.LOG_PATH = ${SHARED.LOG_FOLDER}\"/Vision/\"";
        String path = node(base, "SHARED.LOG_FOLDER = \"SimLogs\"").get("VISION.LOG_PATH");
        assertEquals("SimLogs/Vision/", path);
    }

    @Test
    void listElementsMustMatch() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class, () -> schemaOf("ids = [1, 2.5]"));
        assertTrue(e.getMessage().contains("same type"), e.getMessage());
    }

    @Test
    void listOfObjectsReadsAsRecords() {
        record Camera(String name, Transform3d offset) {}
        String base = "cams = [ { name = \"left\", offset = { _type = Transform3d, x = 0.0, y = 0.3, z = 0.5 } } ]";
        String override = "cams = [ { name = \"a\", offset = { _type = Transform3d, x = 0.0, y = 0.0, z = 0.0 } },"
                + " { name = \"b\", offset = { _type = Transform3d, x = 1.0, y = 0.0, z = 0.0 } } ]";
        List<Camera> cams = node(base, override).getList("cams", n -> new Camera(n.get("name"), n.get("offset")));
        assertEquals(2, cams.size());
        assertEquals("b", cams.get(1).name());
        assertEquals(1.0, cams.get(1).offset().getX(), 1e-9);
        assertOneError(check(base, "cams = [ { name = \"a\" } ]"), "missing");
    }

    @Test
    void listsOfValuesDecode() {
        StormConfig.Node n = node("""
                nums = [1.0, 2.5]
                angles = ["90 deg", "0.5 rot"]
                names = ["a", "b"]
                poses = [{ _type = Pose2d, x = 1.0, y = 2.0 }]
                """, "");
        assertEquals(List.of(1.0, 2.5), n.get("nums"));
        List<Angle> angles = n.get("angles");
        assertEquals(Math.PI / 2, angles.get(0).in(Radians), 1e-9);
        assertEquals(Math.PI, angles.get(1).in(Radians), 1e-9);
        assertEquals(List.of("a", "b"), n.get("names"));
        List<Pose2d> poses = n.get("poses");
        assertEquals(2.0, poses.get(0).getY(), 1e-9);
    }

    @Test
    void robotFileReplacesTheWholeList() {
        assertEquals(List.of(9.0), node("nums = [1.0, 2.5]", "nums = [9.0]").get("nums"));
    }

    @Test
    void emptyListIsAnError() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class, () -> schemaOf("ids = []"));
        assertTrue(e.getMessage().contains("at least one element"), e.getMessage());
    }

    // ---------------------------------------------------------------- every type decodes

    @Test
    void scalarsDecodeToTheirJavaTypes() {
        StormConfig.Node n = node("b = true\ni = 42\nl = 10000000000\nd = 1.5\ns = \"hi\"", "");
        assertEquals(Boolean.TRUE, n.get("b"));
        assertEquals(Integer.valueOf(42), n.get("i"));
        assertEquals(Long.valueOf(10000000000L), n.get("l"));
        assertEquals(Double.valueOf(1.5), n.get("d"));
        assertEquals("hi", n.get("s"));
    }

    @Test
    void compoundTypesDecodeEachField() {
        StormConfig.Node n = node("""
                t2 = { _type = Translation2d, x = 1.0, y = "50 cm" }
                t3 = { _type = Translation3d, x = 1.0, y = 2.0, z = 3.0 }
                r3 = { _type = Rotation3d, roll = "10 deg", pitch = "20 deg", yaw = "30 deg" }
                tf = { _type = Transform3d, x = 1.0, y = 2.0, z = 3.0, roll = "10 deg", pitch = "20 deg", yaw = "30 deg" }
                traj = { _type = TrajectoryConfig, maxVelocity = "4.5 m/s", maxAcceleration = "3 m/s^2" }
                r2 = { _type = Rotation2d, angle = "90 deg" }
                tf2 = { _type = Transform2d, x = 0.3, y = "-10 cm", rotation = "180 deg" }
                p3 = { _type = Pose3d, x = 1.0, y = 2.0, z = 3.0, roll = "10 deg", pitch = "20 deg", yaw = "30 deg" }
                p3flat = { _type = Pose3d, x = 1.0, y = 2.0, z = 0.5 }
                """, "");
        Translation2d t2 = n.get("t2");
        assertEquals(1.0, t2.getX(), 1e-9);
        assertEquals(0.5, t2.getY(), 1e-9);

        Translation3d t3 = n.get("t3");
        assertEquals(List.of(1.0, 2.0, 3.0), List.of(t3.getX(), t3.getY(), t3.getZ()));

        // Different angles per axis, so swapped fields would show
        Rotation3d r3 = n.get("r3");
        assertEquals(10.0, Math.toDegrees(r3.getX()), 1e-6);
        assertEquals(20.0, Math.toDegrees(r3.getY()), 1e-6);
        assertEquals(30.0, Math.toDegrees(r3.getZ()), 1e-6);

        Transform3d tf = n.get("tf");
        assertEquals(3.0, tf.getZ(), 1e-9);
        assertEquals(r3, tf.getRotation());

        TrajectoryConfig traj = n.get("traj");
        assertEquals(4.5, traj.getMaxVelocity(), 1e-9);
        assertEquals(3.0, traj.getMaxAcceleration(), 1e-9);

        Rotation2d r2 = n.get("r2");
        assertEquals(90.0, r2.getDegrees(), 1e-9);

        Transform2d tf2 = n.get("tf2");
        assertEquals(0.3, tf2.getX(), 1e-9);
        assertEquals(-0.1, tf2.getY(), 1e-9);
        assertEquals(180.0, Math.abs(tf2.getRotation().getDegrees()), 1e-9);

        Pose3d p3 = n.get("p3");
        assertEquals(new Translation3d(1.0, 2.0, 3.0), p3.getTranslation());
        assertEquals(r3, p3.getRotation());

        // Angles left out are 0
        Pose3d flat = n.get("p3flat");
        assertEquals(new Rotation3d(), flat.getRotation());
    }

    @Test
    void pidGainsLeftOutAreZero() {
        StormConfig.Node n = node("G = { _type = PidGains, kP = 40, kD = 0.8 }", "");
        assertEquals(new PidGains(40, 0, 0.8, 0, 0, 0, 0), n.get("G"));
    }

    @Test
    void pidGainsArePlainNumbers() {
        List<String> errors = check("G = { _type = PidGains, kP = 1.0 }", "G = { _type = PidGains, kP = \"40 V\", kQ = 1.0 }");
        assertEquals(2, errors.size(), errors.toString());
        assertTrue(errors.toString().contains("PidGains.kP must be a number"), errors.toString());
        assertTrue(errors.toString().contains("unknown field 'kQ'"), errors.toString());
    }

    @Test
    void robotFileCanChangeOneGain() {
        ConfigProject p = twoRobots("T.G = { _type = PidGains, kP = 1.0, kD = 0.5 }", "T.G.kP = 2.0", "");
        assertEquals(List.of(), p.checkAll(p.schema()));
        StormConfig.Node a = new StormConfig.Node(p.merged(List.of("a.conf")), p.schema(), List.of("a.conf"));
        assertEquals(new PidGains(2.0, 0, 0.5, 0, 0, 0, 0), a.get("T.G"));
    }

    @Test
    void substitutionCopiesAndExtendsObjectsAndLists() {
        String base = """
                SHARED.ARM_GAINS = { _type = PidGains, kP = 1.0, kD = 0.5, kG = 0.3 }
                LEFT.GAINS = ${SHARED.ARM_GAINS}
                RIGHT.GAINS = ${SHARED.ARM_GAINS} { kP = 1.2 }
                BASE = [1000.0, 2000.0]
                SPEEDS = ${BASE} [3000.0]
                """;
        StormConfig.Node n = node(base, "");
        assertEquals(new PidGains(1.0, 0, 0.5, 0, 0, 0, 0.3), n.get("LEFT.GAINS"));
        assertEquals(new PidGains(1.2, 0, 0.5, 0, 0, 0, 0.3), n.get("RIGHT.GAINS"));
        assertEquals(List.of(1000.0, 2000.0, 3000.0), n.get("SPEEDS"));

        // A later file changing the shared value changes every copy
        StormConfig.Node robot = node(base, "SHARED.ARM_GAINS.kD = 0.9");
        assertEquals(0.9, ((PidGains) robot.get("LEFT.GAINS")).kD());
        assertEquals(0.9, ((PidGains) robot.get("RIGHT.GAINS")).kD());
    }

    @Test
    void blockAndDottedKeysAreTheSame() {
        StormConfig.Node block = node("S {\n  A = 1.0\n  B = 2.0\n}", "");
        StormConfig.Node dotted = node("S.A = 1.0\nS.B = 2.0", "");
        assertEquals((Double) block.get("S.A"), dotted.get("S.A"));
        assertEquals((Double) block.get("S.B"), dotted.get("S.B"));

        // A block in one file, one dotted override in the next
        StormConfig.Node mixed = node("S {\n  A = 1.0\n  B = 2.0\n}", "S.B = 3.0");
        assertEquals(1.0, (Double) mixed.get("S.A"));
        assertEquals(3.0, (Double) mixed.get("S.B"));
    }

    // ---------------------------------------------------------------- the real files

    // ---------------------------------------------------------------- dashboard tunables

    // One key per line: schema order is line order
    private static final String TUNABLE_BASE = "T {\nP = \"40 V\"\nD = 0.8\nON = true\nPOSE { _type = Pose2d, x = 1.0, y = 2.0 }\n"
            + "GAINS { _type = PidGains, kP = 1.0 }\n}\n";

    @Test
    void tunablesListIsNotAValueAndComesOutInSchemaOrder() {
        ConfigProject p = twoRobots(TUNABLE_BASE + "T._tunables = [\"GAINS\", \"ON\", \"P\"]", "", "");
        ObjectShape schema = p.schema();
        assertFalse(schema.fields().get("T") instanceof ObjectShape t && t.fields().containsKey("_tunables"));
        assertEquals(List.of(), p.checkAll(schema));
        assertEquals(Map.of("T", List.of("P", "ON", "GAINS")), p.tunables(schema));
    }

    @Test
    void robotFilesAddTunablesToTheirSections() {
        ConfigProject p = twoRobots(TUNABLE_BASE + "T._tunables = [\"P\"]",
                "T { X = 1, _tunables = [\"X\"] }", "T._tunables = [\"D\"]");
        assertEquals(Map.of("T", List.of("P", "D", "X")), p.tunables(p.schema()));
    }

    @Test
    void tunableMistakesAreReported() {
        ConfigProject p = twoRobots(TUNABLE_BASE + "T._tunables = [\"Q\", \"POSE\"]\n_tunables = [\"T\"]", "", "");
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class, () -> p.tunables(p.schema()));
        assertTrue(e.getMessage().contains("T has no value Q"), e.getMessage());
        assertTrue(e.getMessage().contains("POSE is Pose2d; tunables can be boolean, int, double, String, a unit type like \"40 V\", or PidGains"),
                e.getMessage());
        assertTrue(e.getMessage().contains("goes inside a section"), e.getMessage());
    }

    @Test
    void simFileCanOnlyRepeatTunables() {
        ConfigProject ok = simProject(TUNABLE_BASE + "T._tunables = [\"P\"]", "T._tunables = [\"P\"]");
        assertEquals(Map.of("T", List.of("P")), ok.tunables(ok.schema()));
        ConfigProject bad = simProject(TUNABLE_BASE, "T._tunables = [\"D\"]");
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class, () -> bad.tunables(bad.schema()));
        assertTrue(e.getMessage().contains("sim files can't add tunables"), e.getMessage());
        assertEquals(List.of(), bad.check(bad.schema(), SIM));
    }

    @Test
    void misspelledReservedKeyIsAnError() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class,
                () -> schemaOf(TUNABLE_BASE + "T._tunable = [\"P\"]"));
        assertTrue(e.getMessage().contains("T._tunable: keys starting with _ are reserved"), e.getMessage());
    }

    @Test
    void measureTunablesShowInTheirConfigUnit() {
        assertEquals("deg", ConfigTypes.unitOf("15 deg"));
        assertNull(ConfigTypes.unitOf("hello"));
        Angle angle = (Angle) ConfigTypes.measure(15.0, "deg");
        assertEquals(15.0, ConfigTypes.in(angle, "deg"), 1e-12);
        assertEquals(Math.toRadians(15.0), ConfigTypes.in(angle, "rad"), 1e-12);
    }

    @Test
    void robotMacKeysMatchInAnyCase() {
        ConfigSchema.Meta meta = ConfigSchema.meta(parse("stormconfig.robots { \"00:80:2F:35:54:A0\" = \"a.conf\" }"));
        String mac = StormConfig.macString(new byte[] {0x00, (byte) 0x80, 0x2f, 0x35, 0x54, (byte) 0xa0});
        assertEquals("00:80:2f:35:54:a0", mac);
        assertEquals("a.conf", meta.robots().get(mac));
    }

    @Test
    void deployedConfigFilesPass() {
        File dir = new File("src/main/deploy");
        assumeTrue(new File(dir, ConfigProject.BASE_NAME).exists(), "no config.conf deployed yet");
        ConfigProject p = new ConfigProject(name -> ConfigFactory.parseFile(new File(dir, name)));
        ObjectShape schema = p.schema();
        assertEquals(List.of(), p.checkAll(schema));
        p.tunables(schema);

        // The sim robot is the one the team develops against: it and sim must set every section, so
        // no section of Constants fails on them. Other robots may leave out sections they don't use.
        String robot = p.meta().sim();
        assumeTrue(robot != null, "config.conf names no sim robot");
        List<List<String>> combos = new ArrayList<>(List.of(List.of(robot)));
        if (p.meta().simExtra() != null) {
            combos.add(List.of(robot, p.meta().simExtra()));
        }
        for (List<String> files : combos) {
            requireAll(new StormConfig.Node(p.merged(files), schema, files), schema, "");
        }
    }

    private static void requireAll(StormConfig.Node node, ObjectShape shape, String path) {
        node.require(path, path.isEmpty() ? "Constants" : path);
        shape.fields().forEach((key, field) -> {
            if (field instanceof ObjectShape obj) {
                requireAll(node, obj, path.isEmpty() ? key : path + "." + key);
            }
        });
    }
}
