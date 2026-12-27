package team5427.frc.robot.io;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import team5427.frc.robot.Constants.DriverConstants;
import team5427.frc.robot.Superstructure;
import team5427.frc.robot.Superstructure.SwerveStates;
import team5427.frc.robot.subsystems.swerve.SwerveSubsystem;

public class CharacterizationControls {
  private CommandXboxController joy;
  private SwerveSubsystem swerve;

  public CharacterizationControls() {
    joy = new CommandXboxController(DriverConstants.kCharacterizationJoystickPort);
    swerve = SwerveSubsystem.getInstance();
    initalizeTriggers();
  }

  public CharacterizationControls(CommandXboxController joy) {
    this.joy = joy;
    swerve = SwerveSubsystem.getInstance();
    initalizeTriggers();
  }

  private void initalizeTriggers() {
    joy.a().whileTrue(characterize(swerve.driveCharacterizationQuasistatic(Direction.kForward)).withTimeout(8.0));
    joy.b().whileTrue(characterize(swerve.driveCharacterizationQuasistatic(Direction.kReverse)).withTimeout(8.0));
    joy.x().whileTrue(characterize(swerve.driveCharacterizationDynamic(Direction.kForward)).withTimeout(8.0));
    joy.y().whileTrue(characterize(swerve.driveCharacterizationDynamic(Direction.kReverse)).withTimeout(8.0));
    joy.leftBumper().whileTrue(characterize(swerve.steerCharacterizationQuasistatic(Direction.kForward)).withTimeout(8.0));
    joy.rightBumper().whileTrue(characterize(swerve.steerCharacterizationQuasistatic(Direction.kReverse)).withTimeout(8.0));
    joy.leftTrigger().whileTrue(characterize(swerve.steerCharacterizationDynamic(Direction.kForward)).withTimeout(8.0));
    joy.rightTrigger().whileTrue(characterize(swerve.steerCharacterizationDynamic(Direction.kReverse)).withTimeout(8.0));
  }

  private Command characterize(Command c) {
    SwerveStates[] before = new SwerveStates[1];
    return Commands.sequence(
            Commands.runOnce(() -> {
              before[0] = Superstructure.getSelectedSwerveState();
              Superstructure.requestSwerveState(SwerveStates.CHARACTERIZING);
            }),
            c)
        .finallyDo(() -> Superstructure.requestSwerveState(before[0]));
  }
}
