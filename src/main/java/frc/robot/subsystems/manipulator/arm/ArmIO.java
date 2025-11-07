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

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;

public interface ArmIO {
  @AutoLog
  public static class ArmIOInputs {
    public double angleRads = 0.0;
    public double velocityRadsPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double[] currentAmps = new double[] {};
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ArmIOInputs inputs) {}

  /** Run open loop at the specified voltage. */
  public default void setVoltage(double volts) {}

  /** Run open loop at the specified voltage. */
  public default void setVoltage(Voltage volts) {
    this.setVoltage(volts.in(Volts));
  }

  /** Run closed loop to reach specified angle. */
  public default void setGoalAngle(double angleRads) {}

  /** Run closed loop to reach specified angle. */
  public default void setGoalAngle(Angle angle) {
    this.setGoalAngle(angle.in(Radians));
  }

  /** Run closed loop to reach specified velocity. */
  public default void setGoalVelocity(double velocityRadsPerSec) {}

  /** Run closed loop to reach specified velocity. */
  public default void setGoalVelocity(AngularVelocity velocity) {
    this.setGoalVelocity(velocity.in(RadiansPerSecond));
  }

  /** Run closed loop to reach specified state. */
  public default void setGoalState(double angleRads, double velocityRadsPerSec) {}

  /** Run closed loop to reach specified state. */
  public default void setGoalState(Angle angle, AngularVelocity velocity) {
    this.setGoalState(angle.in(Radians), velocity.in(RadiansPerSecond));
  }

  /** Run closed loop to reach specified state. */
  public default void setGoalState(State state) {
    this.setGoalState(state.position, state.velocity);
  }

  /** Resets the arm angle in the code to the given angle. */
  public default void resetAngle(double angleRad) {}

  /** Resets the arm angle in the code to the given angle. */
  public default void resetAngle(Angle angle) {
    this.resetAngle(angle.in(Radians));
  }

  /**
   * Resets the arm velocity in the code to the given velocity.
   *
   * @param velocity in radians/second
   */
  public default void resetVelocity(double velocity) {}

  /** Resets the arm velocity in the code to the given velocity. */
  public default void resetVelocity(AngularVelocity velocity) {
    this.resetVelocity(velocity.in(RadiansPerSecond));
  }

  /** Resets the arm state in the code to the given state. */
  public default void resetState(double angleRad, double velocityRadpS) {}

  /** Resets the arm state in the code to the given state. */
  public default void resetState(Angle angle, AngularVelocity velocity) {
    this.resetState(angle.in(Radians), velocity.in(RadiansPerSecond));
  }

  /** Resets the arm state in the code to the given state. */
  public default void resetState(State state) {
    this.resetState(state.position, state.velocity);
  }
}
