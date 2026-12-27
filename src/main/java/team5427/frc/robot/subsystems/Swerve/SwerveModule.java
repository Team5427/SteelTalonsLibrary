package team5427.frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.littletonrobotics.junction.Logger;
import team5427.frc.robot.Constants;
import team5427.frc.robot.subsystems.Swerve.io.ModuleIOInputsAutoLogged;
import team5427.frc.robot.subsystems.swerve.io.ModuleIO;
import team5427.frc.robot.subsystems.swerve.io.talon.ModuleIOTalonFXReal;
import team5427.frc.robot.subsystems.swerve.io.talon.ModuleIOTalonFXSim;

public class SwerveModule {
  private ModuleIO io;
  private int index;
  public ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  // Don't know if we need to use turn relative offset if we have cancoder module
  // offsets
  public Rotation2d turnRelativeOffset = null;

  public SwerveModule(int index) {
    this.index = index;
    switch (Constants.currentMode) {
      case SIM:
        throw (new Error(
            "Swerve Module idx of "
                + index
                + " is not assigned a SwerveModuleSimulation in a simulated environment"));
      case REAL:
        io = new ModuleIOTalonFXReal(index);
        break;
      case REPLAY:
        io = new ModuleIOTalonFXReal(index);
        break;
      default:
        break;
    }
    inputs.currentModuleState = new SwerveModuleState(0, getCancoderRotation());
  }

  public SwerveModule(int index, SwerveModuleSimulation simulation) {
    this.index = index;
    switch (Constants.currentMode) {
      case SIM:
        io = new ModuleIOTalonFXSim(index, simulation);
        break;
      case REAL:
        throw (new Error(
            "Swerve Module idx of "
                + index
                + " is assigned a SwerveModuleSimulation in a non-simulated environment"));
      case REPLAY:
        break;
      default:
        break;
    }
    inputs.currentModuleState = new SwerveModuleState(0, getCancoderRotation());
  }

  public ModuleIO getModuleIO() {
    return io;
  }

  public void setModuleState(SwerveModuleState state) {
    SwerveModuleState newState = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
    switch (Constants.currentMode) {
      case REPLAY:
      case REAL:
        if (io != null) {
          newState.optimize(inputs.absolutePosition);
          io.setModuleState(newState);
        }
        break;
      case SIM:
        if (io != null) {
          newState.optimize(inputs.absolutePosition);
          io.setModuleState(newState);
        }
        break;
      default:
        break;
    }
  }

  public void setModuleState(SwerveModuleState state, DriveFeedforwards driveFeedforwards) {
    SwerveModuleState newState = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
    switch (Constants.currentMode) {
      case REPLAY:
      case REAL:
        if (io != null) {
          newState.optimize(inputs.absolutePosition);
          io.setDriveFeedForward(
              driveFeedforwards.robotRelativeForcesX()[index],
              driveFeedforwards.robotRelativeForcesY()[index]);
          io.setModuleState(newState);
        }
        break;
      case SIM:
        if (io != null) {
          io.setDriveFeedForward(
              driveFeedforwards.robotRelativeForcesX()[index],
              driveFeedforwards.robotRelativeForcesY()[index]);
          newState.optimize(inputs.absolutePosition);
          io.setModuleState(newState);
        }
        break;
      default:
        break;
    }
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Swerve/Module" + Integer.toString(index), inputs);

    // Calculate positions for odometry
    int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      odometryPositions[i] =
          new SwerveModulePosition(
              inputs.odometryDrivePositionsMeters[i], inputs.odometryTurnPositions[i]);
    }
  }

  public SwerveModulePosition getModulePosition() {
    return inputs.currentModulePosition;
  }

  public SwerveModuleState getModuleState() {
    return inputs.currentModuleState;
  }

  public Rotation2d getCancoderRotation() {
    return inputs.absolutePosition;
  }

  /** Returns the module positions received this cycle. */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Returns the timestamps of the samples received this cycle. */
  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getSimAngle() {
    if (turnRelativeOffset == null) {
      return new Rotation2d();
    } else {
      return inputs.steerPosition.plus(turnRelativeOffset);
    }
  }

  /*
   * Returns the drive motor position in rotations
   */
  public double drivePosition() {
    return inputs.driveMotorRotations;
  }

  /** Runs the module with the specified output while controlling to zero degrees. */
  public void runDriveCharacterization(double output) {
    io.setDriveSpeedSetpoint(Volts.of(output));
    io.setSteerPositionSetpoint(new Rotation2d(0));
  }

  /** Runs the module with the specified output while moving at zero speed. */
  public void runSteerCharacterization(double output) {
    // Characterizing TorqueCurrentFOC for steer usually doesnt work.
    io.setSteerPositionSetpoint(Volts.of(output));
    // io.setSteerPositionSetpoint(Volts.of(output));
    io.setDriveSpeedSetpoint(MetersPerSecond.of(0.0));
  }

  /** Returns the module position in radians. */
  public Rotation2d getWheelRadiusCharacterizationPosition() {
    return inputs.driveMotorPosition;
  }

  /** Returns the module velocity in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    return inputs.driveMotorRotationsPerSecond;
  }
}
