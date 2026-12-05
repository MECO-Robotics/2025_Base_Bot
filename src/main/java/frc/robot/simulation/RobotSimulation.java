package frc.robot.simulation;

import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.constants.Constants;
import java.util.Arrays;
import org.ironmaple.simulation.SimulatedArena;

// TODO: find alternative simulation project

/** Runtime simulation integration hooks with a no-op implementation for non-sim modes. */
public interface RobotSimulation {
  void bindCommandHooks();

  void visualizationPeriodic();

  void autonomousInit(Command autonomousCommand);

  default void teleopInit() {}

  void simulationPeriodic();

  static void configureArenaOverride(Constants.Mode mode) {
    if (mode == Constants.Mode.SIM || mode == Constants.Mode.REPLAY) {
      SimulatedArena.overrideInstance(new PracticeRebuiltArena());
    }
  }

  // static RobotSimulation create(CommandSwerveDrivetrain drive, PositionJoint intakeRack,
  // PositionJoint hood,
  // 		Flywheel shooterFlywheel, FuelTransportSim transport) {
  // 	if (Constants.currentMode == Constants.Mode.SIM && drive.getSimulation() != null) {
  // 		return new MapleRobotSimulation(drive, intakeRack, hood, shooterFlywheel, transport);
  // 	}
  // 	return new NoopRobotSimulation(drive, intakeRack, hood, shooterFlywheel);
  // }

  class NoopRobotSimulation implements RobotSimulation {
    // private final RobotRemyVisualizer robotRemyVisualizer;

    // NoopRobotSimulation(CommandSwerveDrivetrain drive, PositionJoint intakeRack, PositionJoint
    // hood,
    // 		Flywheel shooterFlywheel) {
    // 	robotRemyVisualizer = new RobotRemyVisualizer(drive::getPhysicsPose, hood::getPosition,
    // 			shooterFlywheel::getPosition, intakeRack::getPosition, () -> 0);
    // }

    @Override
    public void bindCommandHooks() {
      // IntakeCommands.setIntakeSimulation(null);
      // ShooterCommands.setLaunchedFuelSimulation(null);
    }

    @Override
    public void visualizationPeriodic() {}

    @Override
    public void autonomousInit(Command autonomousCommand) {}

    @Override
    public void simulationPeriodic() {}
  }

  class MapleRobotSimulation implements RobotSimulation {
    // private final CommandSwerveDrivetrain drive;
    // private final IntakeSim intakeSim;
    // private final PositionJoint intakeRack;
    // private final Pose2d practiceStartingPose;
    private boolean wasEnabled;
    private boolean wasDsAttached;
    private double lastEjectSeconds = Double.NEGATIVE_INFINITY;

    // MapleRobotSimulation(CommandSwerveDrivetrain drive, PositionJoint intakeRack, PositionJoint
    // hood,
    // 		Flywheel shooterFlywheel) {
    // 	this.drive = drive;
    // 	this.intakeRack = intakeRack;

    // 	practiceStartingPose = drive.getPhysicsPose();
    // 	wasEnabled = DriverStation.isEnabled();
    // 	wasDsAttached = DriverStation.isDSAttached();
    // 	// MapleSim creates an empty arena. Populate starting fuel immediately so
    // 	// teleop-only simulation sessions do not require entering autonomous first.
    // 	SimulatedArena.getInstance().resetFieldForAuto();

    // 	//TODO: update for 2027 for new game
    // 	//intakeSim = new IntakeSim(drive.getSimulation(), transport::canCollect);
    // }

    @Override
    public void bindCommandHooks() {}

    @Override
    public void visualizationPeriodic() {}

    @Override
    public void autonomousInit(Command autonomousCommand) {
      resetMapleAutonomousPose(autonomousCommand);
    }

    @Override
    public void simulationPeriodic() {
      // boolean enabled = DriverStation.isEnabled();
      // boolean attached = DriverStation.isDSAttached();
      // if ((wasEnabled && !enabled) || (wasDsAttached && !attached)) {
      // 	drive.resetPose(practiceStartingPose);
      // }
      // wasEnabled = enabled;
      // wasDsAttached = attached;
      // intakeSim.update();
      // Pose3d[] arenaFuelPoses = SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel");

      // Set<GamePieceProjectile> projectiles = SimulatedArena.getInstance().gamePieceLaunched();
      // Pose3d[] fuelProjectilePoses = projectiles.stream()
      // 		.filter(projectile ->
      // "Fuel".equals(projectile.getType())).map(GamePieceProjectile::getPose3d)
      // 		.toArray(Pose3d[]::new);

      // TODO: update for 2027 when game releases

      // Logger.recordOutput("FieldSimulation/FuelPositions", fuelPoses);
      // Logger.recordOutput("FieldSimulation/HopperFuelPositions", hopperFuelPoses);
      // Logger.recordOutput("FieldSimulation/HopperFuelCount", hopperFuelPoses.length);
      // launchedFuelSim.publishScores();
      // Logger.recordOutput("FieldSimulation/FuelProjectilePositions", fuelProjectilePoses);
      // Logger.recordOutput("FieldSimulation/FuelProjectileCount", fuelProjectilePoses.length);
    }

    private void resetMapleAutonomousPose(Command autonomousCommand) {
      if (!(autonomousCommand instanceof PathPlannerAuto pathPlannerAuto)) {
        return;
      }

      Pose2d startingPose = pathPlannerAuto.getStartingPose();
      if (startingPose == null) {
        return;
      }

      // Pose2d allianceAdjustedPose = drive.shouldFlipAutoPath()
      // 		? FlippingUtil.flipFieldPose(startingPose)
      // 		: startingPose;
      // drive.resetSimulationPoseOnly(allianceAdjustedPose);
    }

    private Pose3d[] concat(Pose3d[] first, Pose3d[] second) {
      if (second.length == 0) {
        return first;
      }
      Pose3d[] result = Arrays.copyOf(first, first.length + second.length);
      System.arraycopy(second, 0, result, first.length, second.length);
      return result;
    }
  }
}
