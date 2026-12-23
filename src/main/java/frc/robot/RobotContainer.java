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
import frc.robot.subsystems.Motor;
import frc.robot.subsystems.MotorIOHardware;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class RobotContainer {

  private Motor motor;

  private final LoggedDashboardChooser<Command> testBindings_;

  public RobotContainer() {
    motor = new Motor(new MotorIOHardware(1));

    testBindings_ = new LoggedDashboardChooser<>("Test Mode Choices");
    testBindings_.addDefaultOption("Run Voltages", motor.runVoltages());
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
        motor.setVoltage(Volts.of(1.0)).withTimeout(10),
        motor.setVoltage(Volts.of(2.0)).withTimeout(10),
        motor.setVoltage(Volts.of(3.0)).withTimeout(10),
        motor.setVoltage(Volts.of(4.0)).withTimeout(10),
        motor.setVoltage(Volts.of(5.0)).withTimeout(10),
        motor.setVoltage(Volts.of(6.0)).withTimeout(10),
        motor.setVoltage(Volts.of(7.0)).withTimeout(10));
  }
}
