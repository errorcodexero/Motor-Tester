// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Monitor;

import edu.wpi.first.math.system.plant.DCMotor;

public final class MonitorConstants {
  public static final DCMotor GENERATOR = DCMotor.getMiniCIM(1);
  public static final double LOAD_RESISTANCE_OHMS = 2.6;
  public static final double ANALOG_VOLTAGE_RATIO = 1.0 / 3.0;
  // Simulation-only uniform +/- errors at the analog input.
  public static final double SIM_GAIN_VARIATION = 0.02;
  public static final double SIM_OFFSET_VOLTS = 0.005;
  public static final double SIM_NOISE_VOLTS = 0.01;
  // Generator rotations per motor-under-test rotation.
  public static final double GENERATOR_TO_MOTOR_SPEED_RATIO = 4.25;

  private MonitorConstants() {}
}
