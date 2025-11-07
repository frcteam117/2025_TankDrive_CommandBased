package frc.robot.subsystems.manipulator;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.manipulator.arm.Arm;
import frc.robot.subsystems.manipulator.elevator.Elevator;
import org.littletonrobotics.junction.Logger;

public class Manipulator extends SubsystemBase {
  private final Elevator elevator;
  private final Arm arm;

  public Manipulator(Elevator elevator, Arm arm) {
    this.elevator = elevator;
    this.arm = arm;
  }

  @Override
  public void periodic() {
    Logger.recordOutput(
        "Maipulator",
        new Pose3d[] {
          new Pose3d(0, 0, elevator.getPositionMeters() * 30 / 54, Rotation3d.kZero),
          new Pose3d(0, 0, elevator.getPositionMeters(), Rotation3d.kZero),
          new Pose3d(
              0.089575,
              0.029992,
              0.301244 + elevator.getPositionMeters(),
              new Rotation3d(0, -arm.getAngleRads(), 0))
        });
  }

  public Elevator getElevator() {
    return elevator;
  }

  public Arm getArm() {
    return arm;
  }
}
