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

package frc.robot;

import static frc.robot.subsystems.vision.VisionConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveIOSpark;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIONavX;
import frc.robot.subsystems.manipulator.Manipulator;
import frc.robot.subsystems.manipulator.arm.Arm;
import frc.robot.subsystems.manipulator.arm.ArmIO;
import frc.robot.subsystems.manipulator.arm.ArmIOSim;
import frc.robot.subsystems.manipulator.elevator.Elevator;
import frc.robot.subsystems.manipulator.elevator.ElevatorIO;
import frc.robot.subsystems.manipulator.elevator.ElevatorIOSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Vision vision;
  private final Manipulator manipulator;

  // Controller
  private final CommandPS5Controller controller = new CommandPS5Controller(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        drive = new Drive(new DriveIOSpark(), new GyroIONavX());
        vision =
            new Vision(
                drive::addVisionMeasurement, new VisionIOPhotonVision(camera0Name, robotToCamera0));
        manipulator = new Manipulator(new Elevator(new ElevatorIO() {}), new Arm(new ArmIO() {}));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive = new Drive(new DriveIOSim(), new GyroIO() {});
        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(camera0Name, robotToCamera0, drive::getPose));
        manipulator = new Manipulator(new Elevator(new ElevatorIOSim()), new Arm(new ArmIOSim()));
        break;

      default:
        // Replayed robot, disable IO implementations
        drive = new Drive(new DriveIO() {}, new GyroIO() {});
        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {});
        manipulator = new Manipulator(new Elevator(new ElevatorIO() {}), new Arm(new ArmIO() {}));
        break;
    }

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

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
    // Default command, normal arcade drive
    controller
        .square()
        .onTrue(
            Commands.runOnce(() -> {})
                .finallyDo(
                    () ->
                        DriveCommands.pathToReef(drive::getPose, controller.square()::getAsBoolean)
                            .schedule()));
    controller
        .button(1)
        .onTrue(
            Commands.runOnce(
                () -> {
                  manipulator.getElevator().runClosedLoop(0);
                  manipulator.getArm().runClosedLoop(Units.degreesToRadians(15));
                  // arm.resetAngle(arm.getAngleRads() + .5);
                  // arm.resetVelocity(1);
                  // arm.runClosedLoop(2);
                },
                manipulator));
    controller
        .button(2)
        .onTrue(
            Commands.runOnce(
                () -> {
                  manipulator.getElevator().runClosedLoop(Units.inchesToMeters(20));
                  manipulator.getArm().runClosedLoop(Units.degreesToRadians(55));
                },
                manipulator));
    controller
        .button(3)
        .onTrue(
            Commands.runOnce(
                () -> {
                  manipulator.getElevator().runClosedLoop(Units.inchesToMeters(40));
                  manipulator.getArm().runClosedLoop(Units.degreesToRadians(85));
                },
                manipulator));
    controller
        .button(4)
        .onTrue(
            Commands.runOnce(
                () -> {
                  manipulator.getElevator().runClosedLoop(Units.inchesToMeters(54));
                  manipulator.getArm().runClosedLoop(Units.degreesToRadians(108));
                },
                manipulator));
    controller
        .povUp()
        .whileTrue(
            Commands.startEnd(
                () -> {
                  manipulator.getElevator().runOpenLoop(3);
                },
                () -> {
                  manipulator.getElevator().stop();
                },
                manipulator));
    controller
        .povDown()
        .whileTrue(
            Commands.startEnd(
                () -> {
                  manipulator.getElevator().runOpenLoop(-3);
                },
                () -> {
                  manipulator.getElevator().stop();
                },
                manipulator));
    // elevator.setDefaultCommand(
    //     Commands.run(
    //         () -> {
    //           elevator.runOpenLoop(controller.getRawAxis(2) / 10);
    //         },
    //         elevator));
    drive.setDefaultCommand(
        DriveCommands.arcadeDrive(
            drive, () -> -controller.getLeftY(), () -> -controller.getRawAxis(4)));

    // drive.setDefaultCommand(
    //   DriveCommands.arcadeDrive(
    //       drive, () -> -controller.getLeftY() * .9, () -> -controller.getRawAxis(4) * .58));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
