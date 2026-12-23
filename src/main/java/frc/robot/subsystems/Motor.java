// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class Motor extends SubsystemBase {
  public final MotorIO io;
  public MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

  public Motor(MotorIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Motor", inputs);
  }

  public Command setVoltage(Voltage volts) {
    return Commands.startEnd(() -> io.setVoltage(volts), () -> io.stop());
  }

  public Command stop() {
    return Commands.runOnce(() -> io.stop());
  }

  public Command runVoltages() {
    LoggedNetworkNumber voltage1 = new LoggedNetworkNumber("First Voltage", 0);
    LoggedNetworkNumber voltage2 = new LoggedNetworkNumber("Second Voltage", 0);
    LoggedNetworkNumber voltage3 = new LoggedNetworkNumber("Third Voltage", 0);
    LoggedNetworkNumber voltage4 = new LoggedNetworkNumber("Fourth Voltage", 0);

    return Commands.sequence(
        setVoltage(Volts.of(voltage1.get())).withTimeout(5),
        setVoltage(Volts.of(voltage2.get())).withTimeout(5),
        setVoltage(Volts.of(voltage3.get())).withTimeout(5),
        setVoltage(Volts.of(voltage4.get())).withTimeout(5));
  }
}
