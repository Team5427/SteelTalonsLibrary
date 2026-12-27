package team5427.lib.systems.sysid;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public interface DrivetrainSysId {
  public double[] getWheelRadiusCharacterizationPositions();

  public Command driveCharacterizationDynamic(SysIdRoutine.Direction direction);

  public Command steerCharacterizationDynamic(SysIdRoutine.Direction direction);

  // public void runDrivetrainAngularCharacterizationDynamic(SysIdRoutine.Direction direction);

  public Command driveCharacterizationQuasistatic(SysIdRoutine.Direction direction);

  public Command steerCharacterizationQuasistatic(SysIdRoutine.Direction direction);

  // public void runDrivetrainAngularCharacterizationQuasistatic(SysIdRoutine.Direction direction);
}
