// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package team5427.frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.ironmaple.simulation.SimulatedArena;
import org.littletonrobotics.junction.Logger;
import team5427.frc.robot.Constants.DriverConstants;
import team5427.frc.robot.io.CharacterizationControls;
import team5427.frc.robot.io.DriverProfiles;
import team5427.frc.robot.io.OperatorControls;
import team5427.frc.robot.io.PilotingControls;
import team5427.frc.robot.subsystems.Swerve.DrivingConstants;
import team5427.frc.robot.subsystems.Swerve.SwerveSubsystem;
import team5427.frc.robot.subsystems.intake.IntakeSubsystem;
import team5427.frc.robot.subsystems.vision.VisionSubsystem;
import team5427.frc.robot.subsystems.vision.io.QuestNav;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  private SendableChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    try {
      Constants.config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      System.out.println("Robot Config not loading from GUI Settings");
      e.printStackTrace();
      return;
    }

    switch (Constants.currentMode) {
      case REAL:
        SwerveSubsystem.getInstance(RobotPose.getInstance()::addOdometryMeasurement);
        IntakeSubsystem.getInstance();
        break;
      case REPLAY:
        SwerveSubsystem.getInstance(RobotPose.getInstance()::addOdometryMeasurement);
        IntakeSubsystem.getInstance();
        break;
      case SIM:
        SwerveSubsystem.getInstance(RobotPose.getInstance()::addOdometryMeasurement);
        SimulatedArena.getInstance()
            .addDriveTrainSimulation(SwerveSubsystem.getInstance().getKDriveSimulation());
        SimulatedArena.getInstance().clearGamePieces();
        IntakeSubsystem.getInstance(SwerveSubsystem.getInstance()::getKDriveSimulation);
        break;
      default:
        break;
    }
    VisionSubsystem.getInstance(
        RobotPose.getInstance()::addVisionMeasurement,
        () -> RobotPose.getInstance().getAdaptivePose(),
        () -> RobotPose.getInstance().getGyroHeading());
    QuestNav.getInstance().setPose(new Pose2d(10 * Math.random(), 4, Rotation2d.kZero));

    AutoBuilder.configure(
        RobotPose.getInstance()::getAdaptivePose,
        RobotPose.getInstance()::resetAllPose,
        SwerveSubsystem.getInstance()::getCurrentChassisSpeeds,
        (speeds, driveFF) -> SwerveSubsystem.getInstance().setInputSpeeds(speeds, driveFF),
        new PPHolonomicDriveController(
            new PIDConstants(DrivingConstants.kTranslationalKp.get(), 0.0, 0.0),
            new PIDConstants(DrivingConstants.kRotationKp.get(), 0.0, 0.0)),
        Constants.config,
        () -> {
          return DriverStation.getAlliance().isEmpty()
              && DriverStation.getAlliance().get() == Alliance.Red;
        },
        SwerveSubsystem.getInstance());

    autoChooser();

    buttonBindings();
    createEventTriggers();
    createNamedCommands();
  }

  private void buttonBindings() {
    new PilotingControls(
        DriverProfiles.kSelectedDriverState.modeType.equals(DriverProfiles.DriverModeType.SINGLE)
            ? new CommandXboxController(DriverConstants.kDriverJoystickPort)
            : new CommandXboxController(DriverConstants.kDriverJoystickPort));
    new OperatorControls(
        DriverProfiles.kSelectedDriverState.modeType.equals(DriverProfiles.DriverModeType.SINGLE)
            ? new CommandXboxController(DriverConstants.kDriverJoystickPort)
            : new CommandXboxController(DriverConstants.kOperatorJoystickPort));
    new CharacterizationControls(
        DriverProfiles.kSelectedDriverState.modeType.equals(DriverProfiles.DriverModeType.SINGLE)
            ? new CommandXboxController(DriverConstants.kCharacterizationJoystickPort)
            : new CommandXboxController(DriverConstants.kCharacterizationJoystickPort));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return autoChooser.getSelected();
  }

  public void createEventTriggers() {}

  public void createNamedCommands() {}

  public void resetSimulationField() {
    if (Constants.currentMode != Constants.Mode.SIM) return;
    Pose2d pose = new Pose2d(3, 3, Rotation2d.kZero);

    SwerveSubsystem.getInstance().getKDriveSimulation().setSimulationWorldPose(pose);
    RobotPose.getInstance().resetAllPose(pose);
    SwerveSubsystem.getInstance().resetGyro(Rotation2d.kZero);
    SimulatedArena.getInstance().resetFieldForAuto();
  }

  public void updateSimulation() {
    if (Constants.currentMode != Constants.Mode.SIM) return;

    SimulatedArena.getInstance().simulationPeriodic();
    Logger.recordOutput(
        "FieldSimulation/RobotPosition",
        SwerveSubsystem.getInstance().getKDriveSimulation().getSimulatedDriveTrainPose());
    Logger.recordOutput(
        "FieldSimulation/Coral", SimulatedArena.getInstance().getGamePiecesArrayByType("Coral"));
    Logger.recordOutput(
        "FieldSimulation/Algae", SimulatedArena.getInstance().getGamePiecesArrayByType("Algae"));
  }

  public void autoChooser() {
    // Pathfinding.setPathfinder(new LocalADStarAK());
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) -> {
          Logger.recordOutput(
              "Odometry/Trajectory", activePath.toArray(new Pose2d[activePath.size()]));
        });
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> {
          Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
        });

    SendableChooser<Boolean> chooser = new SendableChooser<>();
    chooser.setDefaultOption("Not Flipped", false);
    chooser.addOption("Flipped", true);

    SmartDashboard.putData(chooser);
    chooser.setDefaultOption("Not Flipped", false);
    chooser.onChange(
        (Boolean flip) -> {
          autoChooser =
              AutoBuilder.buildAutoChooserWithOptionsModifier(
                  autoStream ->
                      autoStream.map(
                          auto -> {
                            auto = new PathPlannerAuto(auto.getName(), flip);
                            return auto;
                          }));
          SmartDashboard.putData("Auto Chooser", autoChooser);
        });

    autoChooser =
        AutoBuilder.buildAutoChooserWithOptionsModifier(
            autoStream ->
                autoStream.map(
                    auto -> {
                      auto = new PathPlannerAuto(auto.getName(), chooser.getSelected());
                      return auto;
                    }));
  }
}
