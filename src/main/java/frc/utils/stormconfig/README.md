# StormConfig: how robot config works

StormConfig turns the `.conf` files in `src/main/deploy/` into `Constants.java`, so robot code reads
config values as ordinary typed Java constants:

```java
turretMotor.statorCurrentLimit(Constants.TURRET.CURRENT_LIMIT.in(Amps));
```

This page explains what happens between the `.conf` file and that line of code, and where to look
when you need to change something.

## Why bother?

Most teams start with a `Constants.java` because of the "no magic numbers" rule: a bare number like
`0.35` buried in subsystem code says nothing about what it means, and if it's used in two places,
someone will change one and miss the other. Giving it a name like `INTAKE_SPEED` in one place fixes
both. That works until a few common problems show up:

- **More than one robot.** The practice bot and the comp bot have different encoder offsets, CAN
  IDs, or a mechanism one of them doesn't have yet. Constants fill up with
  `if (isCompBot) ... else ...`, and it's easy to deploy the wrong values to the wrong robot.
- **Unit mix-ups.** Is `TURRET_OFFSET = 286` in degrees, radians or rotations? A bare `double`
  doesn't say, and the robot happily turns the wrong amount.
- **Mistakes found too late.** Plain JSON or `.properties` files read at startup fix the first
  problem, but now a typo in a key name or a `5` where you meant `5.0` only shows up when the robot
  boots, sometimes in the queue at an event.
- **Tuning is slow.** Changing a PID gain means edit, build, deploy, wait, test, repeat. During
  practice that loop eats most of the time.

StormConfig handles each of these with a few patterns:

| Problem | Pattern |
|---|---|
| More than one robot | One shared `config.conf` with the defaults, plus a small file per robot that sets only what's different. The robot picks its file at startup, so one build runs on every robot. |
| Unit mix-ups | Values are written with their unit (`"286 deg"`, `"40 A"`) and arrive in code as WPILib `Angle`, `Current` and so on. |
| Mistakes found too late | The build reads every config file and generates typed constants. A typo, a wrong type or a missing unit fails `./gradlew build` with the file and line, and a misspelled constant name won't compile. |
| Slow tuning | Values you mark as tunable show up on the dashboard. Change them live, and your code can react (for example by re-applying PID gains) without a redeploy. |

The trade-off is a code-generation step in the build and a few rules about what goes in the files.
The rest of this page covers those rules.

## The big picture

Config work happens at two different times, in two different programs:

```
 BUILD TIME (on your laptop, every ./gradlew build)
 ─────────────────────────────────────────────────
   config.conf + robot files ──► ConfigGenerator ──► Constants.java ──► compiled with robot code
                                  │
                                  └─ any mistake = build fails, with file:line

 RUN TIME (on the robot or in sim, at startup)
 ─────────────────────────────────────────────
   Constants is used for the first time
     └─► StormConfig.root() picks this robot's files, merges them, checks them
           └─► each constant reads its value: C.get("TURRET.CURRENT_LIMIT")
```

`Constants.java` does **not** contain the values themselves. It contains one typed field per key,
and each field asks StormConfig for its value when the robot starts. That's how one build of the
code runs on every robot: each robot reads its own values at startup.

The build-time step exists so that mistakes (a typo, a wrong type, a missing unit) fail the build
on your laptop instead of crashing the robot on the field.

## The config files

All in `src/main/deploy/`:

| File | What it holds |
|---|---|
| `config.conf` | Defaults shared by every robot, plus the `stormconfig { }` block that says which robot files exist |
| `myrobot.conf` (one per robot) | Values for one robot: CAN IDs, gains, gearing... Overrides `config.conf` |
| `myrobot.sim.conf` | Tweaks for simulation. Can only **change** existing keys, never add new ones |

The `stormconfig` block at the top of `config.conf` ties them together:

```hocon
stormconfig {
  # Robots this config knows about, keyed by the MAC address of any of the robot's network interfaces
  # (eth0 is the usual choice). If none match, the startup log lists the MACs it saw.
  robots {
    "00:80:2f:12:34:56" = "myrobot.conf"
  }
  # In simulation, load this robot's file, then simExtra on top of it
  sim = "myrobot.conf"
  simExtra = "myrobot.sim.conf"
  # Print the final merged config at startup
  debug = false
}
```

The files are [HOCON](https://github.com/lightbend/config/blob/main/HOCON.md), a relaxed JSON
format. How you write a value decides its Java type:

```hocon
TURRET {
  ENABLED = true                    # boolean
  MOTOR_CAN_ID = 12                 # int (no decimal point)
  GEAR_1 = 4.0                      # double (needs a decimal point or exponent)
  CAMERA_NAME = "turretCam"         # String (always quote strings)
  CURRENT_LIMIT = "50 A"            # WPILib unit type: Current
  E1_OFFSET = "286 deg"             # WPILib unit type: Angle
  HOME = { _type = Pose2d, x = 1.0, y = 2.0, rotation = "90 deg" }   # Pose2d
  GAINS = { _type = PidGains, kP = 40.0, kD = 0.8 }                   # PidGains
  SETPOINTS = [0.0, 45.0, 90.0]     # List<Double> (every element the same type)
}
```

`PidGains` holds `kP`, `kI`, `kD`, `kS`, `kV`, `kA` and `kG`. Any you leave out are 0. The gains
are plain numbers with no units, because a gain's unit depends on how the motor controller is set
up (position or velocity control, volts or duty cycle), so the config can't check it. A robot file
can change one gain and keep the rest: `TURRET.GAINS.kP = 45.0`.

For a heading, `HEADING = "90 deg"` gives an `Angle`, and `{ _type = Rotation2d, angle = "90 deg" }`
gives a `Rotation2d`. Either works; use the one your code wants. Angle fields left out of a
compound type are 0, so `{ _type = Pose3d, x = 1.0, y = 2.0, z = 0.5 }` has no rotation.

Comments start with `#`.

A section can be written as a block or with dotted keys. These two mean exactly the same thing:

```hocon
SWERVE {
  STEER_KP = 1.0
  STEER_KD = 0.1
}
```

```hocon
SWERVE.STEER_KP = 1.0
SWERVE.STEER_KD = 0.1
```

Either way the result is `Constants.SWERVE.STEER_KP` and `Constants.SWERVE.STEER_KD`. You can mix
the styles, even across files: `config.conf` can use a block while a robot file overrides one value
with a single dotted line. The block style is easier to read for a long section, and the dotted
style suits a robot file that changes only a value or two.

### Reusing a value with `${...}`

`${PATH}` inserts another key's value. Written next to a quoted string, the two are joined:

```hocon
SHARED.LOG_FOLDER = "CustomLogs"

VISION.LOG_PATH = ${SHARED.LOG_FOLDER}"/Vision/"   # "CustomLogs/Vision/"
SWERVE.LOG_PATH = ${SHARED.LOG_FOLDER}"/Swerve/"   # "CustomLogs/Swerve/"
```

- Put the `/` inside the quotes, as above, and leave no space between `}` and `"`. A space would
  become part of the string.
- Substitutions are resolved **after** all the files are merged. If a robot file sets
  `SHARED.LOG_FOLDER = "TestLogs"`, both paths become `"TestLogs/..."` on that robot, with no
  other changes.
- This only joins strings (and copies values). There is no arithmetic: `${A} * 2` won't work.
  Calculations go in Java (see [Common tasks](#common-tasks)).

Substitution works on objects and lists too, and you can change the copy as you make it. An
object followed by `{ ... }` is a copy with those fields replaced, which suits mechanisms that share
most of their gains:

```hocon
SHARED.ARM_GAINS = { _type = PidGains, kP = 1.0, kD = 0.5, kG = 0.3 }

LEFT_ARM.GAINS  = ${SHARED.ARM_GAINS}                # kP = 1.0, kD = 0.5, kG = 0.3
RIGHT_ARM.GAINS = ${SHARED.ARM_GAINS} { kP = 1.2 }   # kP = 1.2, kD = 0.5, kG = 0.3
```

A list followed by another list is the two joined:

```hocon
SHOOTER.BASE_SPEEDS = [1000.0, 2000.0]
SHOOTER.SPEEDS      = ${SHOOTER.BASE_SPEEDS} [3000.0]   # [1000.0, 2000.0, 3000.0]
```

As with strings, a robot file that changes `SHARED.ARM_GAINS` changes every copy of it.

### Lists

A list is written in `[ ]`, and every element must have the same type:

```hocon
SHOOTER.RPM_STEPS = [1000.0, 2500.0, 4000.0]      # List<Double>
SHOOTER.HOOD_ANGLES = ["10 deg", "25 deg"]        # List<Angle>
LEDS.ZONES = ["left", "center", "right"]          # List<String>
```

A list of objects becomes a list of small generated classes, one public final field per key, so
you read them like any other constant (`camera.name`, not `camera.name()`). The class is named
after the key, minus a trailing `s`:

```hocon
VISION.CAMERAS = [
  { name = "left",  offset = { _type = Transform3d, x = 0.0, y = 0.3, z = 0.5 } }
  { name = "right", offset = { _type = Transform3d, x = 0.0, y = -0.3, z = 0.5 } }
]
```

```java
for (Constants.VISION.CAMERA camera : Constants.VISION.CAMERAS) {
    addCamera(camera.name, camera.offset);
}
```

Rules for lists:

- **A robot file replaces the whole list.** Lists aren't merged element by element: if
  `config.conf` has three cameras and a robot file lists two, that robot has two.
- **A list can't be empty**, so the build can always tell the element type.
- **Every element of a list of objects needs the same fields.**
- **List values can't be tunables.**

### Which files a robot loads

`StormConfig.load()` in [StormConfig.java](StormConfig.java) decides:

- **In simulation:** `config.conf` + `stormconfig.sim` + `stormconfig.simExtra`
- **On a real robot:** `config.conf` + one robot file, found by:
  1. `robot = "file.conf"` in `~/.stormrc.conf` on the robot, if present (handy for testing a
     different file without editing `config.conf`)
  2. otherwise, the entry in `stormconfig.robots` matching one of the robot's MAC addresses
  3. otherwise, `config.conf` alone, with a WARNING printed

Watch the console at startup: it prints `Config: loading config.conf + myrobot.conf` so you can
see which files were picked.

### How overrides combine

[ConfigSchema.merge()](ConfigSchema.java) does the layering:

```java
Config merged = base;                          // config.conf
for (Config override : overrides) {            // robot file, then sim file
    merged = override.withFallback(merged);    // later file wins, key by key
}
return merged.resolve();                       // ${...} substitutions resolved last
```

Two things follow from this:

- **Overrides go key by key.** A robot file that sets only `TURRET.CURRENT_LIMIT` keeps every
  other `TURRET` value from `config.conf`.
- **Substitutions use the final value.** `LOG_PATH = ${SHARED.LOG_FOLDER}"/Vision/"` uses the
  robot file's `LOG_FOLDER` if it overrides it.

## The code, file by file

```
src/generate/java/frc/utils/generator/
    ConfigGenerator.java   build time only: writes Constants.java

src/main/java/frc/utils/stormconfig/       (used at build time AND run time)
    ConfigTypes.java       the type rules: units, Pose2d/Color/..., int vs double
    ConfigSchema.java      shapes, checking a config, merging files, decoding values
    ConfigProject.java     the whole set of files: schema, checks, tunables lists
    PidGains.java          the PidGains type (kP, kI, kD, kS, kV, kA, kG)
    StormConfig.java       run time: picks this robot's files, hands out values
    Tunable.java           \
    TunableSection.java     >  run time: values you can change from the dashboard
    TunableBackend.java    /
```

The generator and the robot share `ConfigTypes`, `ConfigSchema`, `ConfigProject` and `PidGains` (the
`compileGeneratorCode` task in `build.gradle` compiles them into the generator). Because the same code
checks the files at build time and at run time, the two can't disagree about what's valid.

### ConfigTypes.java: what types exist

[ConfigTypes.java](ConfigTypes.java) is the place to look when you ask "can I write X in a
config file?"

- **`UNITS`**: the unit table. Each entry maps a symbol to a WPILib unit, for example
  `"deg" → Degrees` or `"rot/s" → RotationsPerSecond`. `"15 deg"` becomes an `Angle`, and
  `"4.5 m/s"` becomes a `LinearVelocity`. The unit you write decides the Java type.
- **`COMPOUNDS`**: types built from several fields, written with `_type`:
  `Translation2d`, `Rotation2d`, `Pose2d`, `Transform2d`, `Translation3d`, `Rotation3d`,
  `Transform3d`, `Pose3d`, `Color`, `TrajectoryConfig`, `PidGains`. Each entry lists its fields
  and how to build the Java object. A field can have a default for when it's left out (angles
  default to 0, and so does every `PidGains` gain).
- **Number rules**: `42` is an int and `42.0` is a double. This is strict on purpose: a robot
  file can't quietly turn an int into a double.

### ConfigSchema.java: shapes, checking, merging

The central idea here is a **shape**: the type of every key, without its value. Shapes are small
records:

| Shape | Example in a .conf file | Java type |
|---|---|---|
| `Scalar` | `true`, `42`, `4.2`, `"text"` | `boolean`, `int`, `double`, `String` |
| `MeasureShape` | `"15 deg"` | `Angle` |
| `CompoundShape` | `{ _type = Pose2d, x = 1.0, y = 2.0 }` | `Pose2d` |
| `ObjectShape` | `TURRET { ... }` | a nested class, `Constants.TURRET` |
| `ListShape` | `[1, 2, 3]` or a list of objects | `List<...>` |

Main sections:

- **`shapeOfTree()`**: reads the shape of one config file tree and reports bad values (an unknown
  unit, a compound missing a field...).
- **`check()`**: checks a merged config against a shape. Called for every robot at build time, and
  again at startup.
- **`checkOverrideOnly()`**: the "sim file can't add keys" rule.
- **`decode()`**: turns a checked config value into the Java object `Constants` expects. This is
  what `C.get(...)` ends up calling.
- **`merge()`**: the layering shown above.

### ConfigProject.java: all the files together

[ConfigProject.java](ConfigProject.java) knows about `config.conf` and every robot file at once.

- **`schema()`**: builds the **union schema**: every key that appears in `config.conf` *or* any
  robot file, with one type each. This is what `Constants.java` is generated from, so a key that
  only one robot uses still gets a constant. It also enforces:
  - one type per key across all files (`CURRENT_LIMIT = 50.0` in one file and `"50 A"` in another is an error);
  - no near-duplicate keys (`SNAP_TO_kP` vs `SNAP_TO_KP` is flagged as a typo).
- **`checkAll()`**: checks every combination the robot can actually run with: `config.conf`
  alone, each robot file, and sim.
- **`merged()`**: `config.conf` plus a list of files, merged and cached.
- **`tunables()`**: reads the `_tunables` lists (see [Tunables](#tunables) below).
- **`definition()`**: where a key is first defined, which the generator uses to copy your
  comments into Javadoc.

### ConfigGenerator.java: writing Constants.java

`ConfigGenerator.java` (in `src/generate/java/frc/utils/generator/`, a separate source set so it
can be compiled and run before the robot code) runs as a Gradle task (`generateCode`) before Java
compiles.

- **`main()`**: loads the project, runs `schema()` and `checkAll()`, and stops the build with every
  error if anything is wrong.
- **`writeMembers()` / `writeMember()`**: walk the schema. Each `ObjectShape` becomes a nested
  class, and each value becomes a field like
  `public static final Angle E1_OFFSET = C.get("TURRET.E1_OFFSET");`.
  Values that only some robots set are grouped at the end of their class.
- **`writeRecord()`**: a list of objects becomes a small class with public final fields (and a
  readable `toString`) and a `List` of them.
- **`writeTunableHolder()`**: the extra code for tunables.
- **`docLines()`**: copies the `#` comments above a key into its Javadoc, so hovering over a
  constant in VS Code shows the comment from the `.conf` file.

Don't edit `Constants.java`: it is regenerated on every build, so it belongs in `.gitignore`.

### StormConfig.java: the run-time side

[StormConfig.java](StormConfig.java) is what generated code talks to. `Constants` starts with:

```java
private static final StormConfig.Node C = StormConfig.root();
```

- **`root()`** loads the config the first time it's called. That's the first time anything touches
  `Constants`.
- **`load()`** picks the files (see above), checks them again in case someone edited a file on the
  robot, and merges them.
- **`Node.get(path)`** returns one value, already converted to its Java type.
- **`Node.require(section, ...)`** runs when a section class like `Constants.TURRET` is first used.
  It checks that this robot sets every value in that section. If one is missing, you get a
  `MissingConfigException` that names the missing keys and the file to add them to, instead of a
  confusing `NullPointerException` later.

Why per section? Robot A might have no intake at all. Its file doesn't need `INTAKE` values, and
it only fails if its code actually uses `Constants.INTAKE`.

## Tunables

Some values need changing while the robot runs, like PID gains during tuning. A section lists them
with `_tunables`:

```hocon
TURRET {
  GAINS = { _type = PidGains, kP = 40.0, kD = 0.8 }
  SPEED = "90 deg/s"
  _tunables = ["GAINS", "SPEED"]
}
```

A tunable gets a **method** instead of a field, so you can't forget that it changes:

```java
Constants.TURRET.GAINS()         // current value; Constants.TURRET.GAINS won't compile
Constants.TURRET.onTune(this::configurePid);   // run when the dashboard changes any TURRET tunable
```

Code that reads a tunable each time it uses it needs nothing extra. Code that **copies** a tunable
somewhere, like PID gains sent to a motor controller, must copy it again when it changes. Put the
copying in a method, call it once at startup, and register it with `onTune`:

```java
public class Turret extends SubsystemBase {
    private final TalonFX motor = new TalonFX(Constants.TURRET.MOTOR_CAN_ID);

    public Turret() {
        configurePid();                              // once at startup
        Constants.TURRET.onTune(this::configurePid); // again whenever a TURRET tunable changes
    }

    private void configurePid() {
        PidGains gains = Constants.TURRET.GAINS();
        motor.getConfigurator().apply(new Slot0Configs()
                .withKP(gains.kP()).withKI(gains.kI()).withKD(gains.kD())
                .withKS(gains.kS()).withKV(gains.kV()).withKA(gains.kA()).withKG(gains.kG()));
    }
}
```

`onTune` callbacks run on the main robot thread, so they're safe to use like `periodic()` code.

**Setup:** tunables only update if `Robot.java` calls the backend once per loop:

```java
@Override
public void robotPeriodic() {
    CommandScheduler.getInstance().run();
    TunableBackend.update(); // dashboard changes to tunables, then their onTune callbacks
}
```

How it works:

- **[Tunable.java](Tunable.java)** holds the current value. `get()` just returns a field; it never
  touches the network.
- **[TunableBackend.java](TunableBackend.java)** is the only class that talks to NetworkTables. It
  publishes each tunable under `Tunables/SECTION/KEY` (e.g. `Tunables/TURRET/SPEED`). Its
  `update()` runs once per loop (see Setup above): it picks up dashboard changes,
  publishes values that code changed, then runs the callbacks.
- **[TunableSection.java](TunableSection.java)** holds a section's `onTune` callbacks and runs them
  at most once per loop, after all of that loop's changes are in.

Unit values show on the dashboard as a plain number in the unit your config file uses. For
`"90 deg/s"` you type degrees per second; for `"50 A"` you type amps.

`PidGains` shows as one number per gain, under the key's own table (`Tunables/TURRET/GAINS/kP`,
`.../kI` and so on), plus an **Apply** button (`Tunables/TURRET/GAINS/Apply`). Editing a gain only
*stages* it: the robot log says `staged; press Apply`, and code keeps the gains it had. Pressing
Apply sends every staged gain at once, so `GAINS()` returns the new set and `onTune` runs once.
That way the motor never runs a half-edited set, like a new kP with the old kD. In Elastic, show
the gains as Text Displays and Apply as a Toggle Button; the robot resets Apply after reading it.

Dashboard changes are **not saved**. When you find good values, copy them into the `.conf` file.

Some tunables don't belong in a config file at all, like a "HOME THE INTAKE" button or a test
speed whose starting value never changes per robot. Make those in code with
**[TunableTable.java](TunableTable.java)**:

```java
private final TunableTable table = new TunableTable("MotorTester");
public final Tunable<Boolean> homeIntake = table.bool("homeIntake", false);
public final Tunable<Double> testSpeed = table.number("testSpeed", 0.2);
```

They are ordinary `Tunable`s, shown under `Tunables/MotorTester/homeIntake` and so on, with
`get()`, `set()` and `onTune` working as above. A table named like a config section (e.g. `TURRET`)
shares that section's `onTune`. Keys can't contain `.`. This is a stopgap: WPILib 2027 formally
introduces tunables, and when we move to it `TunableTable` will be updated or replaced by WPILib's
own way of making tunables in code.

WPILib 2027 adds its own tunables. When we switch, only `TunableBackend` should need rewriting;
robot code and `Constants` stay the same.

## Common tasks

**Add a constant.** Add it to `config.conf` (or only to the robot files that need it), with a
comment above it, then build. It appears as `Constants.SECTION.KEY`.

**Skip the `Constants.` prefix.** Each section is a nested class inside `Constants`, so a wildcard
import lets a file name the sections directly:

```java
import static frc.robot.Constants.*;

motor.statorCurrentLimit(TURRET.CURRENT_LIMIT.in(Amps));   // instead of Constants.TURRET.CURRENT_LIMIT
```

Both styles work, and you can mix them: a file with the import can still write
`Constants.TURRET.CURRENT_LIMIT` where spelling it out reads more clearly. Watch for two sections
with the same name. If you also write `import static frc.robot.CodeConstants.*;` and both classes
have a `TURRET`, a bare `TURRET` won't compile; write `Constants.TURRET` or `CodeConstants.TURRET`
there.

**Give one robot a different value.** Set the same key in that robot's file. Keep the same type:
`"50 A"` stays a current and `40.0` stays a double.

**Add a robot.** Create `newbot.conf`, add its MAC address to `stormconfig.robots` in
`config.conf`, and build. The build checks the new file right away.

**Add a unit.** Add a line to `UNITS` in [ConfigTypes.java](ConfigTypes.java).

**Add a compound type** (another WPILib class). Add a `compound(...)` entry in
[ConfigTypes.java](ConfigTypes.java), using the existing ones as examples.

**Compute a value from other values.** `.conf` files have no math. Put the calculation in a
hand-written class next to `Constants`, built from `Constants` values:

```java
public final class CodeConstants {
    public static final class TURRET {
        public static final double GEAR_RATIO = Constants.TURRET.GEAR_1 * Constants.TURRET.GEAR_2;
    }
}
```

## When the build fails

Config errors look like this, with the file and line:

```
Build Failed: config errors in src/main/deploy:
  myrobot.conf:41 SWERVE.SNAP_TO_kP: should be double but is 5 (write 5.0)
```

Common causes:

| Message mentions | Usually means |
|---|---|
| `should be double but is 5` | You wrote `5` where the key is a double; write `5.0` |
| `unknown unit` | A typo in the unit, or a unit that isn't in `UNITS` yet |
| `looks like a typo of` | Two keys differ only by case or `_`; pick one spelling |
| `sim files can only override keys` | The sim file sets a key the sim robot's config doesn't have |
| `a key has one type in every file` | Two files give the same key different types |

## Tests

The tests live in `src/test/java/frc/utils/`. Run them all with `./gradlew test`; they also run
on every `./gradlew build`.

- `stormconfig/ConfigSchemaTest` covers the file rules, using small inline configs. Read it to see
  exactly what is allowed.
- `stormconfig/TunableTest` covers tunables, using a fake dashboard.
- `generator/ConfigGeneratorTest` checks the generated `Constants.java`, including that it
  compiles.

## Moving StormConfig to another project

StormConfig lives in three folders. Copy all three into the other robot project:

| Folder | What's in it |
|---|---|
| `src/main/java/frc/utils/stormconfig/` | the config code, tunables, `PidGains`, and this README |
| `src/generate/java/frc/utils/generator/` | `ConfigGenerator.java` |
| `src/test/java/frc/utils/` | the `stormconfig/` and `generator/` tests |

They have to be three separate folders because Gradle builds each one differently. Code in
`src/main/java` goes into the robot program. Tests use JUnit, which the robot program doesn't have.
The generator has to be built and run before the robot code, because the robot code needs the
`Constants.java` it writes.

Then, in the other project's `build.gradle`:

1. Add the HOCON library to `dependencies`:

   ```groovy
   implementation 'com.typesafe:config:1.4.3'
   ```

2. Copy the code-generation block: the `sourceSets { generate ... test ... }` section, the
   `compileGeneratorCode` and `generateCode` tasks, and the part that makes `compileJava` depend on
   `generateCode`. It starts at the comment "Additions to handle code generation for the .conf
   config files".

And in the robot code:

3. Create `src/main/deploy/config.conf` with a `stormconfig { ... }` block naming the robots (see
   [The config files](#the-config-files)).
4. Call `TunableBackend.update()` in `Robot.robotPeriodic()` (see [Tunables](#tunables)).
5. Build. The generator writes `src/main/java/frc/robot/Constants.java`, in package `frc.robot`.
   If the project already has a hand-written `Constants.java` there, rename it first (for example
   to `CodeConstants.java`) and move its values over as you go.
