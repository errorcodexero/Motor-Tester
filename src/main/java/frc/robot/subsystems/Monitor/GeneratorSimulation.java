// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Monitor;

import edu.wpi.first.math.MathUtil;

public final class GeneratorSimulation {
  private GeneratorSimulation() {}

  public static double loadVoltage(double motorVelocityRadPerSec) {
    var generator = MonitorConstants.GENERATOR;
    double generatorVelocity =
        motorVelocityRadPerSec * MonitorConstants.GENERATOR_TO_MOTOR_SPEED_RATIO;
    double generatedVoltage = generatorVelocity / generator.KvRadPerSecPerVolt;
    return generatedVoltage
        * MonitorConstants.LOAD_RESISTANCE_OHMS
        / (generator.rOhms + MonitorConstants.LOAD_RESISTANCE_OHMS);
  }

  public static double analogVoltage(double motorVelocityRadPerSec) {
    return MathUtil.clamp(
        loadVoltage(motorVelocityRadPerSec) * MonitorConstants.ANALOG_VOLTAGE_RATIO, 0.0, 5.0);
  }

  // Viscous damping reflected to the motor-under-test shaft, in N m per rad/s.
  public static double motorShaftDamping() {
    var generator = MonitorConstants.GENERATOR;
    double ratio = MonitorConstants.GENERATOR_TO_MOTOR_SPEED_RATIO;
    return generator.KtNMPerAmp
        * ratio
        * ratio
        / (generator.KvRadPerSecPerVolt
            * (generator.rOhms + MonitorConstants.LOAD_RESISTANCE_OHMS));
  }
}
