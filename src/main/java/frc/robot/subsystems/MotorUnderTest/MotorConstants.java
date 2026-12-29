// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.MotorUnderTest;

import edu.wpi.first.math.system.plant.DCMotor;

public final class MotorConstants {
  // Placeholder values: replace with the actual motor and flywheel characteristics.
  public static final DCMotor SIM_MOTOR = DCMotor.getKrakenX60Foc(1);
  // Simulation-only manufacturing variation, expressed as a uniform +/- fraction.
  public static final double SIM_MOTOR_PARAMETER_VARIATION = 0.05;
  public static final double FLYWHEEL_MOMENT_OF_INERTIA_KG_METERS_SQUARED = 0.01;
  // Motor rotations per flywheel rotation.
  public static final double FLYWHEEL_GEAR_RATIO = 1.0;

  private MotorConstants() {}
}
