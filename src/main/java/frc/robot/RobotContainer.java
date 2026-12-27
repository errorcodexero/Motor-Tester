// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.StoreDataCommand;
import frc.robot.commands.VoltageDataPointCommand;
import frc.robot.subsystems.Monitor.Monitor;
import frc.robot.subsystems.MotorUnderTest.Motor;
import frc.robot.subsystems.MotorUnderTest.MotorIOHardware;
import frc.robot.subsystems.Recorder.Recorder;

public class RobotContainer {
  private Motor motor;
  private Monitor monitor;
  private Recorder recorder = new Recorder();

  private final double EndVoltageRange = 7.0;
  private final double VoltageStep = 1.0;

  public RobotContainer() {
    var motorIO = new MotorIOHardware();
    motor = new Motor(motorIO);
    monitor = new Monitor(motorIO::getSimRotorVelocityRadPerSec);
  }

  public Command getAutonomousCommand() {
    SequentialCommandGroup seq = new SequentialCommandGroup();

    seq.addCommands(motor.setLoad(false));
    addVoltageDataPoints(seq);

    seq.addCommands(motor.setLoad(true));
    addVoltageDataPoints(seq);

    seq.addCommands(new StoreDataCommand("/home/lvuser/data.csv", recorder));

    return seq;
  }

  private void addVoltageDataPoints(SequentialCommandGroup seq) {
    for (double voltage = 0.0; voltage <= EndVoltageRange; voltage += VoltageStep) {
      seq.addCommands(
          new VoltageDataPointCommand(
              Volts.of(voltage), Seconds.of(3), Seconds.of(3), motor, monitor, recorder));
    }
  }
}
