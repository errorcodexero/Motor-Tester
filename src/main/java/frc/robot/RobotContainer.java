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

public class RobotContainer {

  private Motor motor;

  public RobotContainer() {
    motor = new Motor(new MotorIOHardware(1));
  }

  public Command getAutonomousCommand() {
    return Commands.sequence(
        motor.setVoltage(Volts.of(1.5)).withTimeout(10),
        Commands.runOnce(() -> motor.generateCSVFile("/U/logs/motorLogFile1.csv"), motor)
        /*motor.setVoltage(Volts.of(2.5)).withTimeout(10),
        Commands.runOnce(() -> motor.generateCSVFile("/U/logs/motorLogFile2.csv"), motor),
        motor.setVoltage(Volts.of(3.5)).withTimeout(10),
        Commands.runOnce(() -> motor.generateCSVFile("/U/logs/motorLogFil3.csv"), motor)*/
        );
  }
}
