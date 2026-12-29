// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.StoreDataCommand;
import frc.robot.commands.VoltageDataPointCommand;
import frc.robot.subsystems.Monitor.Monitor;
import frc.robot.subsystems.MotorUnderTest.Motor;
import frc.robot.subsystems.MotorUnderTest.MotorIOHardware;
import frc.robot.subsystems.Recorder.Recorder;
import java.util.function.Function;

public class RobotContainer {
  private static final String MOTOR_NAME_KEY = "Motor Name";
  private Motor motor;
  private Monitor monitor;
  private final MotorIOHardware motorIO;
  private Recorder recorder = new Recorder();

  private final double EndVoltageRangeUnloaded = 12.0;
  private final double EndVoltageRangeLoaded = 7.0;
  private final double VoltageStep = 1.0;

  public RobotContainer() {
    SmartDashboard.setDefaultString(MOTOR_NAME_KEY, "");
    motorIO = new MotorIOHardware();
    motor = new Motor(motorIO);
    monitor = new Monitor(motorIO::getSimRotorVelocityRadPerSec);
  }

  public Command getAutonomousCommand() {
    return createNamedTest(
        SmartDashboard.getString(MOTOR_NAME_KEY, ""), this::createAutonomousCommand);
  }

  static Command createNamedTest(String input, Function<String, Command> testFactory) {
    String name = input.strip();
    if (!Recorder.isValidMotorName(name)) {
      DriverStation.reportWarning(
          "Motor test skipped: enter a valid Motor Name in Elastic.", false);
      return null;
    }
    return testFactory.apply(name);
  }

  private Command createAutonomousCommand(String motorName) {
    SequentialCommandGroup seq = new SequentialCommandGroup();

    seq.addCommands(
        Commands.runOnce(
            () -> {
              motorIO.resetSimulationVariation();
              monitor.resetSimulationVariation();
            }));
    seq.addCommands(Commands.runOnce(recorder::clear, recorder));
    seq.addCommands(motor.setLoad(false));
    addVoltageDataPoints(seq, EndVoltageRangeUnloaded);

    seq.addCommands(motor.setLoad(true));
    addVoltageDataPoints(seq, EndVoltageRangeLoaded);

    seq.addCommands(new StoreDataCommand(motorName, recorder));

    return seq;
  }

  private void addVoltageDataPoints(SequentialCommandGroup seq, double end) {
    for (double voltage = 0.0; voltage <= end; voltage += VoltageStep) {
      seq.addCommands(
          new VoltageDataPointCommand(
              Volts.of(voltage), Seconds.of(3), Seconds.of(3), motor, monitor, recorder));
    }
  }
}
