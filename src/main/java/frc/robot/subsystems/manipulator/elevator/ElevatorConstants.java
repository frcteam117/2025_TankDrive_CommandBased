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

package frc.robot.subsystems.manipulator.elevator;

import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.util.TunableDouble;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class ElevatorConstants {
  public static final double maxV = 10;
  public static final double maxA = 16;
  public static final double maxP = 2.5;
  public static final double minP = 0;

  // Mechanism 2d config
  public static final double mechanismWidthMax = 1.7;
  public static final double mechanismHeightMax = 3.35;

  // Device CAN IDs
  public static final int LeaderCanId = 1;
  public static final int FollowerCanId = 2;

  // Motor configuration
  public static final int currentLimit = 15;
  public static final boolean leftInverted = false;
  public static final boolean rightInverted = true;
  public static final DCMotor gearbox = DCMotor.getNEO(2);

  // Velocity PID configuration
  public static final double realKp = 0.0;
  public static final double realKd = 0.0;
  public static final double realKs = 0.0;
  public static final double realKv = 0.1;
  public static final double realKa = 0.227;
  public static final double realkG = 0;

  public static final double simKp = 1;
  public static final double simKd = 0.0;
  public static final double simKs = 0.0;
  public static final double simKv = 0.05;
  public static final double simKa = 0.001;
  public static final double simKg = 0.0098;
  public static int numbersTuned = 0;
  public static final TunableDouble tunedP =
      new TunableDouble(
          (value) -> {
            numbersTuned++;
          },
          "Elevator/tunedP",
          simKp);
  public static final TunableDouble tunedI =
      new TunableDouble(
          (value) -> {
            numbersTuned++;
          },
          "Elevator/tunedI",
          0.0);
  public static final LoggedNetworkNumber tunedD =
      new LoggedNetworkNumber("/Tuning/Elevator/tunedD", simKd);
}
