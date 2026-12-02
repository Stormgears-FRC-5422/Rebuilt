package frc.robot.elastic;

import frc.utils.stormconfig.Tunable;
import frc.utils.stormconfig.TunableTable;

/**
 * Dashboard buttons for testing mechanisms, under Tunables/MotorTester. Commands bound to a button
 * usually reset it with set(false) when they end.
 */
public class ElasticMotorController {
  private final TunableTable table = new TunableTable("MotorTester");

  public final Tunable<Boolean> cruiseIntake = table.bool("INTAKE CRUISE (SAFE)", false);
  public final Tunable<Boolean> homeButton = table.bool("HOME THE INTAKE", false);
  public final Tunable<Boolean> goToIdle = table.bool("INTAKE IDLE", false);
  public final Tunable<Boolean> rumble = table.bool("RUMBLE", false);
  public final Tunable<Boolean> intakeDown = table.bool("INTAKE DOWN", false);
  public final Tunable<Boolean> intakeUp = table.bool("INTAKE UP", false);
  public final Tunable<Boolean> tester = table.bool("wtv", false);
  public final Tunable<Boolean> shootButton = table.bool("shoot", false);
  public final Tunable<Boolean> homeIntake = table.bool("homeintake", false);
  public final Tunable<Boolean> visionCmd = table.bool("vision cmd", false);
  public final Tunable<Boolean> outtakeIntake = table.bool("outtake intake", false);
  public final Tunable<Boolean> outtakeShooter = table.bool("outtakeshooter", false);
  public final Tunable<Boolean> enabled = table.bool("Enabled", false);
  public final Tunable<Double> motor1 = table.number("Motor 1 Output", 0.0);
  public final Tunable<Boolean> hopperIsEmpty = table.bool("Toggle lights tester", false);
  public final Tunable<Boolean> alignNarrow = table.bool("narrow", false);
  public final Tunable<Boolean> intakeGoToDegrees = table.bool("go to position cmd", false);
  // public final Tunable<String> lightState = table.string("Light State", "IDLE");
  // public final Tunable<Double> motor2 = table.number("Motor 2 Output", 0.0);

  // Climber controls
  public final Tunable<Boolean> homeClimber = table.bool("HOME CLIMBER", false);
  public final Tunable<Boolean> climberSequence = table.bool("CLIMBER SEQUENCE", false);
  public final Tunable<Boolean> climberManualUp = table.bool("CLIMBER MANUAL UP", false);
  public final Tunable<Boolean> climberManualDown = table.bool("CLIMBER MANUAL DOWN", false);

  // Drive bypass controls
  public final Tunable<Boolean> zeroModule2Steer = table.bool("ZERO MODULE 2 STEER", false);

  // Diagnostic controls
  public final Tunable<Boolean> diagShooter = table.bool("DIAG SHOOTER", false);
  public final Tunable<Boolean> diagHopper = table.bool("DIAG HOPPER", false);
  public final Tunable<Boolean> diagIntakeRoller = table.bool("DIAG INTAKE ROLLER", false);
  public final Tunable<Boolean> diagIntakeUpDown = table.bool("DIAG INTAKE UPDOWN", false);
  public final Tunable<Boolean> systemCheck = table.bool("SYSTEM CHECK", false);
}
