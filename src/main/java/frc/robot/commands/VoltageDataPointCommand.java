// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.commands;

import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Monitor.Monitor;
import frc.robot.subsystems.MotorUnderTest.Motor;
import frc.robot.subsystems.Recorder.Recorder;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Applies a voltage, waits for settling, then summarizes finite measurements over a time window.
 * Statistics are NaN if no finite samples were collected.
 */
public class VoltageDataPointCommand extends Command {
  private final Voltage voltage;
  private final double frontPorchSeconds;
  private final double measurementSeconds;
  private final Motor motor;
  private final Monitor monitor;
  private final Recorder recorder;
  private final Timer timer = new Timer();
  private final Map<String, List<Double>> samples = new LinkedHashMap<>();
  private boolean recorded;

  public VoltageDataPointCommand(
      Voltage voltage,
      Time frontPorch,
      Time measurementPeriod,
      Motor motor,
      Monitor monitor,
      Recorder recorder) {
    this.voltage = voltage;
    frontPorchSeconds = frontPorch.in(Seconds);
    measurementSeconds = measurementPeriod.in(Seconds);
    if (!Double.isFinite(frontPorchSeconds)
        || frontPorchSeconds < 0
        || !Double.isFinite(measurementSeconds)
        || measurementSeconds <= 0
        || !Double.isFinite(frontPorchSeconds + measurementSeconds)) {
      throw new IllegalArgumentException("Invalid front porch or measurement period");
    }
    this.motor = motor;
    this.monitor = monitor;
    this.recorder = recorder;
    samples.put("monitorVoltage", new ArrayList<>());
    samples.put("motorVoltage", new ArrayList<>());
    samples.put("motorVelocityRPS", new ArrayList<>());
    samples.put("motorTemperatureC", new ArrayList<>());
    addRequirements(motor);
  }

  @Override
  public void initialize() {
    recorded = false;
    samples.values().forEach(List::clear);
    motor.io.setVoltage(voltage);
    timer.restart();
  }

  @Override
  public void execute() {
    if (recorded) {
      return;
    }
    double elapsed = timer.get();
    if (elapsed >= frontPorchSeconds + measurementSeconds) {
      Map<String, Number> data = new LinkedHashMap<>();
      data.put("appliedVoltage", voltage.in(Volts));
      data.put("loadEnabled", motor.isLoadEnabled() ? 1 : 0);
      samples.forEach((name, values) -> addStatistics(data, name, values));
      recorder.addDataPoint(data);
      samples.values().forEach(List::clear);
      recorded = true;
    } else if (elapsed >= frontPorchSeconds) {
      addSample("monitorVoltage", monitor.voltage != null ? monitor.voltage.in(Volts) : Double.NaN);
      addSample("motorVoltage", motor.inputs.outputVoltage.in(Volts));
      addSample("motorVelocityRPS", motor.inputs.velocity.in(RotationsPerSecond));
      addSample("motorTemperatureC", motor.inputs.deviceTemp.in(Celsius));
    }
  }

  private void addSample(String name, double value) {
    if (Double.isFinite(value)) {
      samples.get(name).add(value);
    }
  }

  private static void addStatistics(Map<String, Number> data, String name, List<Double> values) {
    double average = Double.NaN;
    double median = Double.NaN;
    double standardDeviation = Double.NaN;
    if (!values.isEmpty()) {
      average = values.stream().mapToDouble(Double::doubleValue).average().orElseThrow();
      Collections.sort(values);
      int middle = values.size() / 2;
      median =
          values.size() % 2 == 0
              ? (values.get(middle - 1) + values.get(middle)) / 2.0
              : values.get(middle);
      double sumSquaredDeviations = 0.0;
      for (double value : values) {
        double difference = value - average;
        sumSquaredDeviations += difference * difference;
      }
      standardDeviation = Math.sqrt(sumSquaredDeviations / values.size());
    }
    data.put(name + "Average", average);
    data.put(name + "Median", median);
    data.put(name + "StandardDeviation", standardDeviation);
  }

  @Override
  public boolean isFinished() {
    return recorded;
  }

  @Override
  public void end(boolean interrupted) {
    timer.stop();
    motor.io.stop();
    samples.values().forEach(List::clear);
  }
}
