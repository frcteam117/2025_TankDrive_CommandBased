// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot.commands;

import static frc.robot.subsystems.drive.DriveConstants.maxSpeedMetersPerSec;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import frc.robot.subsystems.drive.Drive;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class DriveCommands {
  private static final double DEADBAND = 0.1;
  private static final double FF_RAMP_RATE = 0.1; // Volts/Sec

  private DriveCommands() {}

  /**
   * Standard joystick drive, where X is the forward-backward axis (positive = forward) and Z is the
   * left-right axis (positive = counter-clockwise).
   */
  public static Command arcadeDrive(
      Drive drive, DoubleSupplier xSupplier, DoubleSupplier zSupplier) {
    return Commands.run(
        () -> {
          // Apply deadband
          double x = MathUtil.applyDeadband(xSupplier.getAsDouble(), DEADBAND);
          double z = MathUtil.applyDeadband(zSupplier.getAsDouble(), DEADBAND);

          // Calculate speeds
          var speeds = DifferentialDrive.arcadeDriveIK(x, z, true);

          // Apply output
          drive.runClosedLoop(
              speeds.left * maxSpeedMetersPerSec, speeds.right * maxSpeedMetersPerSec);
        },
        drive);
  }

  /** Measures the velocity feedforward constants for the drive. */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return Commands.sequence(
        // Reset data
        Commands.runOnce(
            () -> {
              velocitySamples.clear();
              voltageSamples.clear();
              timer.restart();
            }),

        // Accelerate and gather data
        Commands.run(
                () -> {
                  double voltage = timer.get() * FF_RAMP_RATE;
                  drive.runOpenLoop(voltage, voltage);
                  velocitySamples.add(drive.getCharacterizationVelocity());
                  voltageSamples.add(voltage);
                },
                drive)

            // When cancelled, calculate and print results
            .finallyDo(
                () -> {
                  int n = velocitySamples.size();
                  double sumX = 0.0;
                  double sumY = 0.0;
                  double sumXY = 0.0;
                  double sumX2 = 0.0;
                  for (int i = 0; i < n; i++) {
                    sumX += velocitySamples.get(i);
                    sumY += voltageSamples.get(i);
                    sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                    sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
                  }
                  double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
                  double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

                  NumberFormat formatter = new DecimalFormat("#0.00000");
                  System.out.println("********** Drive FF Characterization Results **********");
                  System.out.println("\tkS: " + formatter.format(kS));
                  System.out.println("\tkV: " + formatter.format(kV));
                }));
  }

  public static Command pathToReef(Supplier<Pose2d> poseSupplier, BooleanSupplier getButton) {
    Pose2d waypoint;
    Pose2d waypoint1;
    Pose2d waypoint2;
    double x = poseSupplier.get().getX();
    double y = poseSupplier.get().getY();
    final boolean stop = false;

    if (x < 4.489) {
      if (y < (0.5774 * x) + 1.4343) {
        waypoint = new Pose2d(3.389, 2.1207, Rotation2d.fromDegrees(60));
        waypoint1 = new Pose2d(3.534, 2.373, Rotation2d.fromDegrees(60));
        waypoint2 = new Pose2d(3.809, 2.849, Rotation2d.fromDegrees(60));
      } else if (y < (-0.5774 * x) + 6.6177) {
        waypoint = new Pose2d(2.289, 4.026, Rotation2d.fromDegrees(0));
        waypoint1 = new Pose2d(2.58, 4.026, Rotation2d.fromDegrees(0));
        waypoint2 = new Pose2d(3.13, 4.026, Rotation2d.fromDegrees(0));
      } else {
        waypoint = new Pose2d(3.389, 5.93126, Rotation2d.fromDegrees(300));
        waypoint1 = new Pose2d(3.534, 5.679, Rotation2d.fromDegrees(300));
        waypoint2 = new Pose2d(3.809, 5.203, Rotation2d.fromDegrees(300));
      }
    } else if (x < 8.775) {
      if (y < (-0.5774 * x) + 6.6177) {
        waypoint = new Pose2d(5.589, 2.12074, Rotation2d.fromDegrees(120));
        waypoint1 = new Pose2d(5.444, 2.373, Rotation2d.fromDegrees(120));
        waypoint2 = new Pose2d(5.169, 2.849, Rotation2d.fromDegrees(120));
      } else if (y < (0.5774 * x) + 1.4343) {
        waypoint = new Pose2d(6.689, 4.026, Rotation2d.fromDegrees(180));
        waypoint1 = new Pose2d(6.398, 4.026, Rotation2d.fromDegrees(180));
        waypoint2 = new Pose2d(5.848, 4.026, Rotation2d.fromDegrees(180));
      } else {
        waypoint = new Pose2d(5.589, 5.93126, Rotation2d.fromDegrees(240));
        waypoint1 = new Pose2d(5.444, 5.679, Rotation2d.fromDegrees(240));
        waypoint2 = new Pose2d(5.169, 5.203, Rotation2d.fromDegrees(240));
      }
    } else if (x > 13.061) {
      if (y < (-0.5774 * x) + 11.56677) {
        waypoint = new Pose2d(14.161, 2.12074, Rotation2d.fromDegrees(120));
        waypoint1 = new Pose2d(14.016, 2.373, Rotation2d.fromDegrees(120));
        waypoint2 = new Pose2d(13.741, 2.849, Rotation2d.fromDegrees(120));
      } else if (y < (0.5774 * x) - 3.51477) {
        waypoint = new Pose2d(15.261, 4.026, Rotation2d.fromDegrees(180));
        waypoint1 = new Pose2d(14.97, 4.026, Rotation2d.fromDegrees(180));
        waypoint2 = new Pose2d(14.42, 4.026, Rotation2d.fromDegrees(180));
      } else {
        waypoint = new Pose2d(14.161, 5.93126, Rotation2d.fromDegrees(240));
        waypoint1 = new Pose2d(14.016, 5.679, Rotation2d.fromDegrees(240));
        waypoint2 = new Pose2d(13.741, 5.203, Rotation2d.fromDegrees(240));
      }
    } else if (x > 8.775) {
      if (y < (0.5774 * x) - 3.51477) {
        waypoint = new Pose2d(11.961, 2.12074, Rotation2d.fromDegrees(60));
        waypoint1 = new Pose2d(12.106, 2.373, Rotation2d.fromDegrees(60));
        waypoint2 = new Pose2d(12.381, 2.849, Rotation2d.fromDegrees(60));
      } else if (y < (-0.5774 * x) + 11.56677) {
        waypoint = new Pose2d(10.861, 4.026, Rotation2d.fromDegrees(0));
        waypoint1 = new Pose2d(11.152, 4.026, Rotation2d.fromDegrees(0));
        waypoint2 = new Pose2d(11.702, 4.026, Rotation2d.fromDegrees(0));
      } else {
        waypoint = new Pose2d(11.961, 5.93126, Rotation2d.fromDegrees(300));
        waypoint1 = new Pose2d(12.106, 5.679, Rotation2d.fromDegrees(300));
        waypoint2 = new Pose2d(12.381, 5.203, Rotation2d.fromDegrees(300));
      }
    } else {
      return Commands.none();
    }

    PathConstraints constraints = new PathConstraints(3, 3, 5, 3, 12);
    PathConstraints constraintsSlow = new PathConstraints(1.8, 1.2, 3, 2, 12);
    // PathPlannerPath path =
    //     new PathPlannerPath(
    //         waypoints,
    //         constraints,
    //         null, // The ideal starting state, this is only relevant for pre-planned paths, so
    // can
    //         // be null for on-the-fly paths.
    //         new GoalEndState(
    //             0.0,
    //             Rotation2d.fromDegrees(
    //                 0)) // Goal end state. You can set a holonomic rotation here. If using a
    //         // differential drivetrain, the rotation will have no effect.
    //         );
    // path.preventFlipping = true;
    Command pathCommand =
        AutoBuilder.pathfindToPose(waypoint, constraints, constraintsSlow.maxVelocity());
    PathPlannerAuto pathAuto = new PathPlannerAuto(pathCommand);
    // if (algaePosition == 2) {
    // pathAuto
    //     .nearFieldPosition(waypoint1.getTranslation(), 0.2)
    //     .onTrue(
    //         AutoBuilder.pathfindThenFollowPath(path, constraintsSlow));
    // .alongWith(elevator.commandElevatorTo(ElevatorConstants.posAlgaeOnReef2))
    // .alongWith(arm.commandArmTo(ArmConstants.posDown))
    // .alongWith(intake.intakeAlgae())
    // .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
    // .until(
    //     () -> {
    //       return !getButton.getAsBoolean();
    //     }));
    // } else {
    // .until(() -> {return !getButton.getAsBoolean();})
    //     );
    // }
    // pathAuto
    // pathAuto.until(
    //     () -> {
    //       return !getButton.getAsBoolean();
    //     });

    WrapperCommand wrapperAuto =
        pathAuto.finallyDo(
            () -> {
              List<Waypoint> waypointsSlow =
                  PathPlannerPath.waypointsFromPoses(poseSupplier.get(), waypoint1, waypoint2);
              PathPlannerPath pathSlow =
                  new PathPlannerPath(
                      waypointsSlow,
                      constraintsSlow,
                      null, // The ideal starting state, this is only relevant for pre-planned
                      // paths, so
                      // can
                      // be null for on-the-fly paths.
                      new GoalEndState(
                          0.0,
                          Rotation2d.fromDegrees(
                              0)) // Goal end state. You can set a holonomic rotation here. If using
                      // a
                      // differential drivetrain, the rotation will have no effect.
                      );
              pathSlow.preventFlipping = true;
              Command pathSlowCommand = AutoBuilder.followPath(pathSlow);
              // .alongWith(elevator.commandElevatorTo(ElevatorConstants.posAlgaeOnReef1))
              // .alongWith(arm.commandArmTo(ArmConstants.posDown))
              // .alongWith(intake.intakeAlgae())
              ParallelRaceGroup pathSlowCommandGroup =
                  pathSlowCommand
                      .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                      .onlyWhile(getButton);

              pathSlowCommandGroup.schedule();
            });
    ParallelRaceGroup finalPath =
        wrapperAuto
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
            .until(pathAuto.nearFieldPosition(waypoint1.getTranslation(), 0.65))
            .onlyWhile(getButton);
    return finalPath;
  }
}
