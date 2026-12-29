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
import java.util.Random;
import org.junit.jupiter.api.Test;

class MonitorSimulationTest {
  @Test
  void analogInputTracksLoadedGeneratorAndDivider() {
    assertTrue(HAL.initialize(500, 0));
    double[] velocity = {30.0};
    Monitor monitor = new Monitor(() -> velocity[0], new Random(123));
    try {
      double resistance = 12.0 / 89.0;
      double freeSpeed = 5840.0 * 2.0 * Math.PI / 60.0;
      double backEmf = velocity[0] * 4.25 * (12.0 - 3.0 * resistance) / freeSpeed;
      Random expectedRandom = new Random(123);
      double gain = 1.0 + (2.0 * expectedRandom.nextDouble() - 1.0) * 0.02;
      double offset = (2.0 * expectedRandom.nextDouble() - 1.0) * 0.005;
      double noise = (2.0 * expectedRandom.nextDouble() - 1.0) * 0.01;
      double expectedInput = backEmf * 2.6 / (2.6 + resistance) / 3.0 * gain + offset + noise;
      monitor.periodic();
      assertEquals(expectedInput, monitor.voltage.in(Volts), 0.01);

      velocity[0] = 0.0;
      monitor.periodic();
      assertTrue(monitor.voltage.in(Volts) >= 0.0 && monitor.voltage.in(Volts) <= 0.02);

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
  void noiseVariesBetweenSamplesAndStaysBounded() {
    assertTrue(HAL.initialize(500, 0));
    Monitor monitor = new Monitor(() -> 30.0, new Random(456));
    try {
      double nominal = GeneratorSimulation.analogVoltage(30.0);
      double min = Double.POSITIVE_INFINITY;
      double max = Double.NEGATIVE_INFINITY;
      for (int i = 0; i < 50; i++) {
        monitor.periodic();
        double value = monitor.voltage.in(Volts);
        min = Math.min(min, value);
        max = Math.max(max, value);
        assertTrue(Math.abs(value - nominal) < nominal * 0.02 + 0.02);
      }
      assertTrue(max - min > 0.005);
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(monitor);
      monitor.io.close();
    }
  }

  @Test
  void resettingVariationChangesTheRunCalibration() {
    assertTrue(HAL.initialize(500, 0));
    long seed = 456;
    Random expected = new Random(seed);
    double firstGain = 1.0 + (2.0 * expected.nextDouble() - 1.0) * 0.02;
    double firstOffset = (2.0 * expected.nextDouble() - 1.0) * 0.005;
    double secondGain = 1.0 + (2.0 * expected.nextDouble() - 1.0) * 0.02;
    double secondOffset = (2.0 * expected.nextDouble() - 1.0) * 0.005;
    double noise = (2.0 * expected.nextDouble() - 1.0) * 0.01;
    Monitor monitor = new Monitor(() -> 30.0, new Random(seed));
    try {
      monitor.resetSimulationVariation();
      monitor.periodic();
      double nominal = GeneratorSimulation.analogVoltage(30.0);
      assertTrue(Math.abs(firstGain - secondGain) + Math.abs(firstOffset - secondOffset) > 0.001);
      assertEquals(nominal * secondGain + secondOffset + noise, monitor.voltage.in(Volts), 0.002);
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
