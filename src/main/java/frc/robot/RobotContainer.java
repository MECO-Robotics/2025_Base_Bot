// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.drive.DriveCommands;
import frc.robot.constants.Constants;
import frc.robot.constants.drive.DrivetrainConstants;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  private static final double AUTO_LOOP_PERIOD_SECONDS = 0.020;

  // Subsystems
  public final CommandSwerveDrivetrain drivetrain = DrivetrainConstants.createDrivetrain();
  private final SwerveRequest.FieldCentric drive =
      new SwerveRequest.FieldCentric()
          .withDeadband(DrivetrainConstants.MAX_SPEED * 0.05)
          .withRotationalDeadband(DrivetrainConstants.MAX_ANGULAR_RATE * 0.05) // Add a 5% deadband
          .withDriveRequestType(
              DriveRequestType.Velocity); // Use closed-loop control for drive motors
  private final SwerveRequest.ApplyRobotSpeeds choreoDrive = new SwerveRequest.ApplyRobotSpeeds();
  private final PPHolonomicDriveController choreoController =
      new PPHolonomicDriveController(
          new PIDConstants(10, 0, 0), new PIDConstants(7, 0, 0), AUTO_LOOP_PERIOD_SECONDS);

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);
  private final CommandXboxController coPilot = new CommandXboxController(1);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;
  private final LoggedDashboardChooser<Command> sysIdChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    RobotController.setBrownoutVoltage(6.0);

    registerNamedCommands();
    // Keep PathPlanner's built-in chooser behavior (default option is "None").
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
    sysIdChooser = new LoggedDashboardChooser<>("SysId");
    configureAuto();
    if (Constants.ENABLE_SYSID_AUTOS) {
      configureSysIdChooser();
    }

    SmartDashboard.putBoolean("Flywheel Spinning?", false);
    // Publish before the first shot so Elastic can discover the status at startup.
    SmartDashboard.putBoolean("Shooter/Feeding", false);

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    Trigger teleopEnabled = new Trigger(DriverStation::isTeleopEnabled);
    // ************************** DRIVETRAIN KEYBINDS **************************
    // Default command, normal field-relative drive
    drivetrain.setDefaultCommand(
        // Drivetrain will execute this command periodically
        drivetrain.applyRequest(
            () ->
                drive
                    .withVelocityX(
                        DriverStation.isTeleopEnabled()
                            ? -controller.getLeftY() * DrivetrainConstants.MAX_SPEED
                            : 0.0) // Drive
                    // forward
                    // with negative
                    // Y (forward)
                    .withVelocityY(
                        DriverStation.isTeleopEnabled()
                            ? -controller.getLeftX() * DrivetrainConstants.MAX_SPEED
                            : 0.0) // Drive left
                    // with
                    // negative X
                    // (left)
                    .withRotationalRate(
                        DriverStation.isTeleopEnabled()
                            ? -controller.getRightX() * DrivetrainConstants.MAX_ANGULAR_RATE
                            : 0.0) // Drive
            // counterclockwise
            // with
            // negative
            // X
            // (left)
            ));
    // Reset heading
    controller.start().and(teleopEnabled).onTrue(DriveCommands.resetHeading(drivetrain));
  }

  private void registerNamedCommands() {
    // something like: 'NamedCommands.registerCommand("DeployIntake",
    // IntakeCommands.deployRack(intakeRack));'

  }

  public void configureAuto() {
    // Unlike PathPlanner/Choreo routines, this stationary option does not reset
    // odometry, so it must wait for an absolute vision-aligned field pose.
    autoChooser.addDefaultOption("Fender I HARDLY KNOW HER -JAVI", Commands.none());
    // Refresh the logged selection after replacing PathPlanner's initial "None"
    // default so an immediate autonomous start receives the coordinated shot.
    autoChooser.periodic();
  }

  private void configureSysIdChooser() {
    sysIdChooser.addDefaultOption("Disabled", null);
    sysIdChooser.addOption(
        "Translation Quasistatic Forward",
        drivetrain.sysIdQuasistatic(
            CommandSwerveDrivetrain.SysIdRoutineType.TRANSLATION, SysIdRoutine.Direction.kForward));
    sysIdChooser.addOption(
        "Translation Quasistatic Reverse",
        drivetrain.sysIdQuasistatic(
            CommandSwerveDrivetrain.SysIdRoutineType.TRANSLATION, SysIdRoutine.Direction.kReverse));
    sysIdChooser.addOption(
        "Translation Dynamic Forward",
        drivetrain.sysIdDynamic(
            CommandSwerveDrivetrain.SysIdRoutineType.TRANSLATION, SysIdRoutine.Direction.kForward));
    sysIdChooser.addOption(
        "Translation Dynamic Reverse",
        drivetrain.sysIdDynamic(
            CommandSwerveDrivetrain.SysIdRoutineType.TRANSLATION, SysIdRoutine.Direction.kReverse));
    sysIdChooser.addOption(
        "Steer Quasistatic Forward",
        drivetrain.sysIdQuasistatic(
            CommandSwerveDrivetrain.SysIdRoutineType.STEER, SysIdRoutine.Direction.kForward));
    sysIdChooser.addOption(
        "Steer Quasistatic Reverse",
        drivetrain.sysIdQuasistatic(
            CommandSwerveDrivetrain.SysIdRoutineType.STEER, SysIdRoutine.Direction.kReverse));
    sysIdChooser.addOption(
        "Steer Dynamic Forward",
        drivetrain.sysIdDynamic(
            CommandSwerveDrivetrain.SysIdRoutineType.STEER, SysIdRoutine.Direction.kForward));
    sysIdChooser.addOption(
        "Steer Dynamic Reverse",
        drivetrain.sysIdDynamic(
            CommandSwerveDrivetrain.SysIdRoutineType.STEER, SysIdRoutine.Direction.kReverse));
    sysIdChooser.addOption(
        "Rotation Quasistatic Forward",
        drivetrain.sysIdQuasistatic(
            CommandSwerveDrivetrain.SysIdRoutineType.ROTATION, SysIdRoutine.Direction.kForward));
    sysIdChooser.addOption(
        "Rotation Quasistatic Reverse",
        drivetrain.sysIdQuasistatic(
            CommandSwerveDrivetrain.SysIdRoutineType.ROTATION, SysIdRoutine.Direction.kReverse));
    sysIdChooser.addOption(
        "Rotation Dynamic Forward",
        drivetrain.sysIdDynamic(
            CommandSwerveDrivetrain.SysIdRoutineType.ROTATION, SysIdRoutine.Direction.kForward));
    sysIdChooser.addOption(
        "Rotation Dynamic Reverse",
        drivetrain.sysIdDynamic(
            CommandSwerveDrivetrain.SysIdRoutineType.ROTATION, SysIdRoutine.Direction.kReverse));
  }

  public void updateDashboardOutputs() {
    // TODO: Dashboard outputs when season comes out
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    if (Constants.ENABLE_SYSID_AUTOS) {
      Command sysIdCommand = sysIdChooser.get();
      if (sysIdCommand != null) {
        return sysIdCommand;
      }
    }
    Command autoCommand = autoChooser.get();
    return autoCommand != null ? autoCommand : Commands.none();
  }

  /** Cancels remaining auto/default commands and leaves all actuators neutral. */
  public void stopAutonomousOutputs() {
    edu.wpi.first.wpilibj2.command.CommandScheduler.getInstance().cancelAll();
    drivetrain.stop();
  }

  /** Logs robot and component transforms for the custom Robot_Remy asset. */
  public void updateVisualization() {
    if (Constants.currentMode != Constants.Mode.REAL) {
      // simulation.visualizationPeriodic();
    }
  }

  /** Enters simulation Teleop without resetting the pose, fuel, or score. */
  public void simulationTeleopInit() {
    if (Constants.currentMode == Constants.Mode.SIM) {
      // simulation.teleopInit();
    }
  }

  /** Runs simulation-specific autonomous setup if simulation is active. */
  public void simulationAutonomousInit(Command autonomousCommand) {
    if (Constants.currentMode != Constants.Mode.REAL) {
      // simulation.autonomousInit(autonomousCommand);
    }
  }

  /** Runs simulation periodic updates and telemetry if simulation is active. */
  public void simulationPeriodic() {
    if (Constants.currentMode != Constants.Mode.REAL) {
      // simulation.simulationPeriodic();
    }
  }
}
