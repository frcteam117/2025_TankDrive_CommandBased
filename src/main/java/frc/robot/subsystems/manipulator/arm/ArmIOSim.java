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

import static frc.robot.subsystems.manipulator.arm.ArmConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import org.littletonrobotics.junction.Logger;

public class ArmIOSim implements ArmIO {
  private SingleJointedArmSim sim =
      new SingleJointedArmSim(
          gearbox,
          8.0,
          SingleJointedArmSim.estimateMOI(.5, 3),
          0.5,
          Units.degreesToRadians(15),
          Units.degreesToRadians(108),
          true,
          0,
          0,
          0);

  private double appliedVolts = 0.0;
  private boolean closedLoop = false;
  private ProfiledPIDController profile =
      new ProfiledPIDController(simKp, 0.0, simKd, new Constraints(maxV, maxA));
  private ArmFeedforward feedforward = new ArmFeedforward(simKs, simKg, simKv, simKa, 0.02);

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    if (closedLoop) {
      appliedVolts =
          profile.calculate(sim.getAngleRads())
              + feedforward.calculateWithVelocities(
                  sim.getAngleRads(), sim.getVelocityRadPerSec(), profile.getSetpoint().velocity)
      // feedforward.calculateWithVelocities(sim.getAngleRads(), 1, 1)
      ;
    }
    Logger.recordOutput("Arm/GoalPosition", profile.getGoal().position);
    Logger.recordOutput("Arm/GoalVelocity", profile.getGoal().velocity);
    Logger.recordOutput("Arm/SetpointPosition", profile.getSetpoint().position);
    Logger.recordOutput("Arm/SetpointVelocity", profile.getSetpoint().velocity);
    // Update simulation state

    sim.setInput(MathUtil.clamp(appliedVolts, -12.0, 12.0));
    sim.update(0.02);

    inputs.angleRads = sim.getAngleRads();
    inputs.velocityRadsPerSec = sim.getVelocityRadPerSec();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = new double[] {sim.getCurrentDrawAmps()};
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }

  @Override
  public void setGoalAngle(double radians) {
    closedLoop = true;
    profile.setConstraints(new Constraints(maxV, maxA));
    profile.setGoal(radians);
  }

  @Override
  public void setGoalVelocity(double radiansPerSec) {
    closedLoop = true;
    profile.setConstraints(
        new Constraints(Math.abs(radiansPerSec) < maxV ? radiansPerSec : maxV, maxA));
    profile.setGoal(new State(radiansPerSec >= 0 ? maxP : minP, 0));
  }

  @Override
  public void setGoalState(State state) {
    closedLoop = true;
    profile.setConstraints(new Constraints(maxV, maxA));
    profile.setGoal(state);
  }

  @Override
  public void resetAngle(double radians) {
    sim.setState(radians, sim.getVelocityRadPerSec());
    profile.reset(radians, sim.getVelocityRadPerSec());
  }

  @Override
  public void resetVelocity(double radiansPerSec) {
    sim.setState(sim.getAngleRads(), radiansPerSec);
    profile.reset(sim.getAngleRads(), radiansPerSec);
  }

  @Override
  public void resetState(double radians, double radiansPerSec) {
    sim.setState(radians, radiansPerSec);
    profile.reset(radians, radiansPerSec);
  }
}
