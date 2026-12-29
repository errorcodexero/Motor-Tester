// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.MotorUnderTest;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Relay;
import edu.wpi.first.wpilibj.Relay.Direction;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Motor extends SubsystemBase {
  public final MotorIO io;
  public MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();
  public Relay relay = new Relay(0, Direction.kForward);
  public long lasttime = 0;
  public boolean relayon = false;

  public Motor(MotorIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Motor", inputs);
  }

  public Command setLoad(boolean on) {
    return Commands.runOnce(() -> relay.set(on ? Relay.Value.kForward : Relay.Value.kOff));
  }

  public boolean isLoadEnabled() {
    return relay.get() != Relay.Value.kOff;
  }

  public Command setVoltage(Voltage volts) {
    return Commands.startEnd(() -> io.setVoltage(volts), () -> io.stop());
  }

  public Command stop() {
    return Commands.runOnce(() -> io.stop());
  }
}
