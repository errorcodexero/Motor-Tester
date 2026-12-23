// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Monitor.Monitor;
import frc.robot.subsystems.MotorUnderTest.Motor;
import frc.robot.subsystems.MotorUnderTest.MotorIOHardware;

public class RobotContainer {

  private Motor motor;
  private Monitor monitor;

  public RobotContainer() {
    var motorIO = new MotorIOHardware();
    motor = new Motor(motorIO);
    monitor = new Monitor(motorIO::getSimRotorVelocityRadPerSec);
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
        motor.setVoltage(Volts.of(1.0)).withTimeout(3),
        motor.setVoltage(Volts.of(2.0)).withTimeout(3),
        motor.setVoltage(Volts.of(3.0)).withTimeout(3),
        motor.setVoltage(Volts.of(4.0)).withTimeout(3),
        motor.setVoltage(Volts.of(5.0)).withTimeout(3),
        motor.setVoltage(Volts.of(6.0)).withTimeout(3),
        motor.setVoltage(Volts.of(7.0)).withTimeout(3),
        motor.setVoltage(Volts.of(8.0)).withTimeout(3),
        motor.setVoltage(Volts.of(9.0)).withTimeout(3),
        motor.setVoltage(Volts.of(10.0)).withTimeout(3),
        motor.setVoltage(Volts.of(11.0)).withTimeout(3),
        motor.setVoltage(Volts.of(12.0)).withTimeout(3));
  }
}
