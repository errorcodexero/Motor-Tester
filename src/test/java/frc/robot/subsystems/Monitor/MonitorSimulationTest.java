// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Monitor;

import static edu.wpi.first.units.Units.Volts;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.Test;

class MonitorSimulationTest {
  @Test
  void analogInputTracksLoadedGeneratorAndDivider() {
    assertTrue(HAL.initialize(500, 0));
    double[] velocity = {30.0};
    Monitor monitor = new Monitor(() -> velocity[0]);
    try {
      double resistance = 12.0 / 89.0;
      double freeSpeed = 5840.0 * 2.0 * Math.PI / 60.0;
      double backEmf = velocity[0] * 4.25 * (12.0 - 3.0 * resistance) / freeSpeed;
      double expectedInput = backEmf * 2.6 / (2.6 + resistance) / 3.0;
      monitor.periodic();
      assertEquals(expectedInput, monitor.voltage.in(Volts), 0.01);

      velocity[0] = 0.0;
      monitor.periodic();
      assertEquals(0.0, monitor.voltage.in(Volts), 0.01);

      velocity[0] = -1000.0;
      monitor.periodic();
      assertEquals(0.0, monitor.voltage.in(Volts), 0.01);

      velocity[0] = 10000.0;
      monitor.periodic();
      assertEquals(5.0, monitor.voltage.in(Volts), 0.01);
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(monitor);
      monitor.io.close();
    }
  }

  @Test
  void generatorBrakingMatchesElectricalLoad() {
    double speed = 1000.0;
    double current = GeneratorSimulation.loadVoltage(speed) / 2.6;
    double brakingTorque = current * 1.41 / 89.0 * 4.25;
    assertEquals(brakingTorque, GeneratorSimulation.motorShaftDamping() * speed, 1e-9);
  }
}
