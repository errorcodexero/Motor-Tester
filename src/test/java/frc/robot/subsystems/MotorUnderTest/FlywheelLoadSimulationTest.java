// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.MotorUnderTest;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.LinearSystemSim;
import java.util.Random;
import org.junit.jupiter.api.Test;

class FlywheelLoadSimulationTest {
  @Test
  void motorVariationChangesResponseAndIsReproducible() {
    var first = MotorIOHardware.createFlywheelSim(MotorIOHardware.variedMotor(new Random(1)));
    var repeat = MotorIOHardware.createFlywheelSim(MotorIOHardware.variedMotor(new Random(1)));
    var other = MotorIOHardware.createFlywheelSim(MotorIOHardware.variedMotor(new Random(2)));
    first.setInput(6.0);
    repeat.setInput(6.0);
    other.setInput(6.0);
    for (int i = 0; i < 150; i++) {
      first.update(0.02);
      repeat.update(0.02);
      other.update(0.02);
    }
    assertEquals(first.getOutput(0), repeat.getOutput(0), 1e-9);
    assertTrue(Math.abs(first.getOutput(0) - other.getOutput(0)) > 0.01);
  }

  @Test
  void generatorSlowsFlywheelInBothDirections() {
    double forward = runLoaded(6.0);
    double reverse = runLoaded(-6.0);
    var unloaded =
        new LinearSystemSim<>(
            LinearSystemId.createFlywheelSystem(
                MotorConstants.SIM_MOTOR,
                MotorConstants.FLYWHEEL_MOMENT_OF_INERTIA_KG_METERS_SQUARED,
                MotorConstants.FLYWHEEL_GEAR_RATIO));
    unloaded.setInput(6.0);
    for (int i = 0; i < 150; i++) {
      unloaded.update(0.02);
    }
    assertTrue(forward > 0.0 && forward < unloaded.getOutput(0));
    assertEquals(-forward, reverse, 1e-9);
  }

  private double runLoaded(double volts) {
    var loaded = MotorIOHardware.createFlywheelSim();
    loaded.setInput(volts);
    for (int i = 0; i < 150; i++) {
      loaded.update(0.02);
    }
    return loaded.getOutput(0);
  }
}
