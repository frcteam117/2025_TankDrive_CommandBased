package frc.robot.subsystems.manipulator.elevator;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.manipulator.elevator.ElevatorConstants.*;

import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class Elevator extends SubsystemBase {
  private final ElevatorIO elevatorIO;
  private final ElevatorIOInputsAutoLogged elevatorInputs = new ElevatorIOInputsAutoLogged();
  private final SysIdRoutine sysId;
  private LoggedMechanism2d mechanism;
  private LoggedMechanismRoot2d mechanismRoot;
  private LoggedMechanismLigament2d mechanismElevator;

  public Elevator(ElevatorIO elevatorIO) {
    mechanismElevator =
        new LoggedMechanismLigament2d("elevator", .1, 90, 4, new Color8Bit("#C05510"));
    mechanism = new LoggedMechanism2d(mechanismWidthMax, mechanismHeightMax);
    mechanismRoot = mechanism.getRoot("elevatorBase", mechanismWidthMax / 2, 0);
    mechanismRoot.append(mechanismElevator);
    this.elevatorIO = elevatorIO;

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
    elevatorIO.updateInputs(elevatorInputs);
    Logger.processInputs("Elevator", elevatorInputs);
    mechanismElevator.setLength(elevatorInputs.positionMeters);
    Logger.recordOutput("Elevator/Mechanism", mechanism);

    tunedP.updateIfChanged();
    tunedI.updateIfChanged();
    Logger.recordOutput("Elevator/Tuned/numbersTuned", numbersTuned);
    Logger.recordOutput("Elevator/Tuned/kP", tunedP.get());
    Logger.recordOutput("Elevator/Tuned/kI", tunedI.get());
    Logger.recordOutput("Elevator/Tuned/kD", tunedD.get());
  }

  /** Runs the elevator at the desired velocity. */
  public void runClosedLoop(double meters) {
    Logger.recordOutput("Elevator/SetpointMeters", Meters.of(meters));
    elevatorIO.setGoalPosition(meters);
  }

  /** Runs the drive in open loop. */
  public void runOpenLoop(double volts) {
    elevatorIO.setVoltage(volts);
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

  /** Resets the current elevator position. */
  public void setPosition(double meters) {
    elevatorIO.resetPosition(meters);
  }

  /** Returns the position of the elevator in meters. */
  @AutoLogOutput
  public double getPositionMeters() {
    return elevatorInputs.positionMeters;
  }

  /** Returns the velocity of the elevator in meters/second. */
  @AutoLogOutput
  public double getVelocityMetersPerSec() {
    return elevatorInputs.velocityMetersPerSec;
  }

  public LoggedMechanismLigament2d getMechanism() {
    return mechanismElevator;
  }
}
