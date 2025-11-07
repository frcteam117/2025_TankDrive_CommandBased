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

import static frc.robot.subsystems.manipulator.elevator.ElevatorConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import org.littletonrobotics.junction.Logger;

public class ElevatorIOSim implements ElevatorIO {
  private ElevatorSim sim =
      new ElevatorSim(simKv, simKa, gearbox, 0, Units.inchesToMeters(54), true, 0.0, 0.0, 0.0);

  private double appliedVolts = 0.0;
  private boolean closedLoop = false;
  private PIDController pid = new PIDController(simKp, 0.0, simKd);
  private TrapezoidProfile profile = new TrapezoidProfile(new Constraints(maxV, maxA));
  private State goalState = new State(0, 0);
  private State lastGoalState =
      new State(sim.getPositionMeters(), sim.getVelocityMetersPerSecond());

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    State currentState = new State(sim.getPositionMeters(), sim.getVelocityMetersPerSecond());
    State nextState = currentState;
    if (closedLoop) {
      nextState = profile.calculate(0.02, lastGoalState, goalState);
      Logger.recordOutput("Elevator/nextStatePosition", nextState.position);
      Logger.recordOutput("Elevator/nextStateVelocity", nextState.velocity);
      Logger.recordOutput("Elevator/goalStatePosition", goalState.position);
      Logger.recordOutput("Elevator/goalStateVelocity", goalState.velocity);

      double ffVolts =
          (simKs * Math.signum(nextState.velocity))
              + (simKv * nextState.velocity)
              + (simKa * (nextState.velocity - lastGoalState.velocity) / 0.02)
              + simKg;
      // (simKs * Math.signum(nextState.velocity)) + (simKv * nextState.velocity) + simKg;
      // (simKv * nextState.velocity) + simKg;
      appliedVolts = ffVolts + pid.calculate(currentState.position, lastGoalState.position);
    }

    lastGoalState = nextState;
    // Update simulation state
    sim.setInput(MathUtil.clamp(appliedVolts, -12.0, 12.0));
    sim.update(0.02);

    inputs.positionMeters = sim.getPositionMeters();
    inputs.velocityMetersPerSec = sim.getVelocityMetersPerSecond();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = new double[] {sim.getCurrentDrawAmps()};
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }

  @Override
  public void setGoalPosition(double meters) {
    closedLoop = true;
    profile = new TrapezoidProfile(new Constraints(maxV, maxA));
    this.goalState = new State(meters, 0);
  }

  @Override
  public void setGoalVelocity(double metersPerSec) {
    closedLoop = true;
    profile =
        new TrapezoidProfile(
            new Constraints(Math.abs(metersPerSec) < maxV ? metersPerSec : maxV, maxA));
    this.goalState = new State(metersPerSec >= 0 ? maxP : minP, 0);
  }

  @Override
  public void setGoalState(State state) {
    closedLoop = true;
    profile = new TrapezoidProfile(new Constraints(maxV, maxA));
    this.goalState = state;
  }

  @Override
  public void resetPosition(double meters) {
    sim.setState(meters, sim.getVelocityMetersPerSecond());
  }

  @Override
  public void resetVelocity(double metersPerSec) {
    sim.setState(sim.getPositionMeters(), metersPerSec);
  }

  @Override
  public void resetState(double meters, double metersPerSec) {
    sim.setState(meters, metersPerSec);
  }
}
