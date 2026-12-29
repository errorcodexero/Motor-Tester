// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.RoboRioSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Monitor.Monitor;
import frc.robot.subsystems.MotorUnderTest.MotorIO;
import frc.robot.subsystems.MotorUnderTest.MotorIOHardware;
import org.junit.jupiter.api.Test;

class MotorIOHardwareTest {
  @Test
  void flywheelRespondsToMotorVoltage() throws InterruptedException {
    assertTrue(HAL.initialize(500, 0));
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    RoboRioSim.setVInVoltage(9.0);
    MotorIOHardware motor = new MotorIOHardware();
    MotorIO.MotorInputs inputs = new MotorIO.MotorInputs();
    Monitor monitor = new Monitor(motor::getSimRotorVelocityRadPerSec);
    try {
      motor.setVoltage(Volts.of(6.0));
      runSimulation(motor, inputs);
      double forwardVelocity = inputs.velocity.in(RotationsPerSecond);
      assertTrue(forwardVelocity > 1.0, "Flywheel should accelerate forwards");
      assertTrue(inputs.supplyVoltage.in(Volts) > 8.0, "Battery voltage should reach the Talon");
      assertTrue(
          motor.testMotor.getPosition().getValueAsDouble() > 0.1, "Rotor position should advance");
      double velocityBeforeReset = motor.getSimRotorVelocityRadPerSec();
      motor.resetSimulationVariation();
      assertEquals(velocityBeforeReset, motor.getSimRotorVelocityRadPerSec(), 1e-9);
      monitor.periodic();
      assertTrue(monitor.voltage.in(Volts) > 0.01, "Generator should produce a positive signal");

      motor.setVoltage(Volts.of(-6.0));
      runSimulation(motor, inputs);
      double reverseVelocity = inputs.velocity.in(RotationsPerSecond);
      assertTrue(reverseVelocity < -1.0, "Flywheel should reverse");
      monitor.periodic();
      assertEquals(0.0, monitor.voltage.in(Volts), 0.02);

      motor.stop();
      runSimulation(motor, inputs);
      assertTrue(
          Math.abs(inputs.velocity.in(RotationsPerSecond)) < Math.abs(reverseVelocity),
          "Flywheel should slow when stopped");
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(monitor);
      monitor.io.close();
      motor.testMotor.close();
      DriverStationSim.resetData();
      RoboRioSim.resetData();
    }
  }

  private static void runSimulation(MotorIOHardware motor, MotorIO.MotorInputs inputs)
      throws InterruptedException {
    for (int i = 0; i < 100; i++) {
      DriverStationSim.notifyNewData();
      motor.updateInputs(inputs);
      Thread.sleep(20);
    }
  }
}
