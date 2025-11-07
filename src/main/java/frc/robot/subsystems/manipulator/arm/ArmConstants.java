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

package frc.robot.subsystems.manipulator.arm;

import edu.wpi.first.math.system.plant.DCMotor;

public class ArmConstants {
  public static final double maxV = 4;
  public static final double maxA = 18;
  public static final double maxP = 2.5;
  public static final double minP = 0;

  // Mechanism 2d config
  public static final double mechanismWidthMax = .6;
  public static final double mechanismHeightMax = 3;
  public static final double mechanismWidth = .1;
  public static final double mechanismHeight = .5;

  // Device CAN IDs
  public static final int LeaderCanId = 1;
  public static final int FollowerCanId = 2;

  // Motor configuration
  public static final int currentLimit = 15;
  public static final boolean leftInverted = false;
  public static final boolean rightInverted = true;
  public static final DCMotor gearbox = DCMotor.getNEO(1);

  // Velocity PID configuration
  public static final double realKp = 0.0;
  public static final double realKd = 0.0;
  public static final double realKs = 0.0;
  public static final double realKv = 0.1;
  public static final double realKa = 0.227;
  public static final double realkG = 0;

  public static final double simKp = 1;
  public static final double simKd = 0;
  public static final double simKs = 0.0;
  public static final double simKv = 0.155;
  public static final double simKa = 0.2;
  public static final double simKg = 4.2403846 - simKs;
}
