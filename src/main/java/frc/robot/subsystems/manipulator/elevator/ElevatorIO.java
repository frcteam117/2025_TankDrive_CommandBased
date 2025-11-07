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

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;

public interface ElevatorIO {
  @AutoLog
  public static class ElevatorIOInputs {
    /** Meters */
    public double positionMeters = 0.0;

    public double velocityMetersPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double[] currentAmps = new double[] {};
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ElevatorIOInputs inputs) {}

  /** Run open loop at the specified voltage. */
  public default void setVoltage(double volts) {}

  /** Run open loop at the specified voltage. */
  public default void setVoltage(Voltage volts) {
    this.setVoltage(volts.in(Volts));
  }

  /** Run closed loop to reach specified position. */
  public default void setGoalPosition(double heightMeters) {}

  /** Run closed loop to reach specified position. */
  public default void setGoalPosition(Distance height) {
    this.setGoalPosition(height.in(Meters));
  }

  /** Run closed loop to reach specified velocity. */
  public default void setGoalVelocity(double velocityMetersPerSec) {}

  /** Run closed loop to reach specified velocity. */
  public default void setGoalVelocity(LinearVelocity velocity) {
    this.setGoalVelocity(velocity.in(MetersPerSecond));
  }

  /** Run closed loop to reach specified state. */
  public default void setGoalState(double heightMeters, double velocityMetersPerSec) {}

  /** Run closed loop to reach specified state. */
  public default void setGoalState(Distance height, LinearVelocity velocity) {
    this.setGoalState(height.in(Meters), velocity.in(MetersPerSecond));
  }

  /** Run closed loop to reach specified state. */
  public default void setGoalState(State state) {
    this.setGoalState(state.position, state.velocity);
  }

  /**
   * Resets the elevator position in the code to the given position.
   *
   * @param heightM in meters
   */
  public default void resetPosition(double heightM) {}

  /** Resets the elevator position in the code to the given position. */
  public default void resetPosition(Distance height) {
    this.resetPosition(height.in(Meters));
  }

  /** Resets the elevator velocity in the code to the given velocity. */
  public default void resetVelocity(double velocityMpS) {}

  /** Resets the elevator velocity in the code to the given velocity. */
  public default void resetVelocity(LinearVelocity velocity) {
    this.resetVelocity(velocity.in(MetersPerSecond));
  }

  /** Resets the elevator state in the code to the given state. */
  public default void resetState(double heightM, double velocityMpS) {}

  /** Resets the elevator state in the code to the given state. */
  public default void resetState(Distance height, LinearVelocity velocity) {
    this.resetState(height.in(Meters), velocity.in(MetersPerSecond));
  }

  /** Resets the elevator state in the code to the given state. */
  public default void resetState(State state) {
    this.resetState(state.position, state.velocity);
  }
}
