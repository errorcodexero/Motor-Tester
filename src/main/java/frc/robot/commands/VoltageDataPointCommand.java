// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.commands;

import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Monitor.Monitor;
import frc.robot.subsystems.MotorUnderTest.Motor;
import frc.robot.subsystems.Recorder.Recorder;
import java.util.LinkedHashMap;
import java.util.Map;

/** Applies a voltage, waits, then records the monitor voltage and motor measurements. */
public class VoltageDataPointCommand extends Command {
  private final Voltage voltage;
  private final double delaySeconds;
  private final Motor motor;
  private final Monitor monitor;
  private final Recorder recorder;
  private final Timer timer = new Timer();
  private boolean recorded;

  public VoltageDataPointCommand(
      Voltage voltage, double delaySeconds, Motor motor, Monitor monitor, Recorder recorder) {
    this.voltage = voltage;
    this.delaySeconds = delaySeconds;
    this.motor = motor;
    this.monitor = monitor;
    this.recorder = recorder;
    addRequirements(motor);
  }

  @Override
  public void initialize() {
    recorded = false;
    motor.io.setVoltage(voltage);
    timer.restart();
  }

  @Override
  public void execute() {
    if (!recorded && timer.hasElapsed(delaySeconds)) {
      Map<String, Double> data = new LinkedHashMap<>();
      data.put("appliedVoltage", voltage.in(Volts));
      data.put("monitorVoltage", monitor.voltage != null ? monitor.voltage.in(Volts) : Double.NaN);
      data.put("motorVoltage", motor.inputs.outputVoltage.in(Volts));
      data.put("motorVelocityRPS", motor.inputs.velocity.in(RotationsPerSecond));
      data.put("motorTemperatureC", motor.inputs.deviceTemp.in(Celsius));
      recorder.addDataPoint(data);
      recorded = true;
    }
  }

  @Override
  public boolean isFinished() {
    return recorded;
  }

  @Override
  public void end(boolean interrupted) {
    motor.io.stop();
  }
}
