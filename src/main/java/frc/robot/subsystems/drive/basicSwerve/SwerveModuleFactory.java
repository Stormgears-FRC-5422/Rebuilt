package frc.robot.subsystems.drive.basicSwerve;

import frc.robot.Constants;
import frc.robot.subsystems.drive.basicSwerve.config.ModuleConfig;
import frc.utils.stormconfig.PidGains;

/**
 * Factory for creating SwerveModule instances based on configuration.
 * Uses Constants.Drive.moduleType to determine which implementation to create.
 */
public class SwerveModuleFactory {

    /**
     * Create a swerve module instance based on configuration
     * @param index Module index (0-3)
     * @param config Module hardware configuration
     * @param driveGains Drive motor PID gains
     * @param steerGains Steer motor PID gains
     * @return Vendor-specific SwerveModuleBase implementation
     */
    public static SwerveModuleBase createModule(int index, ModuleConfig config,
                                                PidGains driveGains,
                                                PidGains steerGains) {
        String moduleType = Constants.Drive.moduleType;
        System.out.println("Creating module " + index + " (" + config.name + ") of type: " + moduleType);

        return switch (moduleType.toLowerCase()) {
            case "sparkmax" -> new SparkMaxSwerveModule(index, config, driveGains, steerGains);
            case "talonfx", "kraken" -> new TalonFXSwerveModule(index, config, driveGains, steerGains);
            default -> throw new IllegalArgumentException("Unknown module type: " + moduleType +
                ". Valid options: SparkMax, TalonFX");
        };
    }
}
