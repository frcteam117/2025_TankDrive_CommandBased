package frc.robot.subsystems.manipulator.arm;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.manipulator.arm.ArmConstants.*;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
// import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;

public class Arm extends SubsystemBase {
  private final ArmIO armIO;
  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();
  private final SysIdRoutine sysId;
  // private LoggedMechanismLigament2d mechanismArm;

  public Arm(ArmIO armIO) {
    this.armIO = armIO;

    // mechanismArm = new LoggedMechanismLigament2d("arm", .7, 90, 4, new Color8Bit("#C0A310"));
    // mechanismElevator.append(mechanismArm);

    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism((voltage) -> runOpenLoop(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    armIO.updateInputs(armInputs);
    Logger.processInputs("Arm", armInputs);
    // mechanismArm.setAngle(
    // Rotation2d.fromRadians(armInputs.angleRads).minus(Rotation2d.fromDegrees(90)));
  }

  /** Runs the arm at the desired velocity. */
  public void runClosedLoop(double radians) {
    Logger.recordOutput("Arm/SetpointRadians", radians);
    armIO.setGoalAngle(radians);
  }

  /** Runs the drive in open loop. */
  public void runOpenLoop(double volts) {
    armIO.setVoltage(volts);
  }

  /** Stops the drive. */
  public void stop() {
    runOpenLoop(0.0);
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return sysId.quasistatic(direction);
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return sysId.dynamic(direction);
  }

  /** Resets the current arm angle. */
  public void resetAngle(double radians) {
    armIO.resetAngle(radians);
  }

  public void resetVelocity(double velocity) {
    armIO.resetVelocity(velocity);
  }

  /** Returns the angle of the arm in radians. */
  @AutoLogOutput
  public double getAngleRads() {
    return armInputs.angleRads;
  }

  /** Returns the velocity of the arm in radians/second. */
  @AutoLogOutput
  public double getVelocityRadsPerSec() {
    return armInputs.velocityRadsPerSec;
  }
}
