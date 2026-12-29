// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.commands;

import static edu.wpi.first.units.Units.Celsius;
import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.Monitor.Monitor;
import frc.robot.subsystems.MotorUnderTest.Motor;
import frc.robot.subsystems.MotorUnderTest.MotorIO;
import frc.robot.subsystems.Recorder.Recorder;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class VoltageDataPointCommandTest {
  @TempDir Path tempDir;
  private TestMotorIO io;
  private Motor motor;
  private Monitor monitor;
  private Recorder recorder;

  @BeforeEach
  void setUp() {
    assertTrue(HAL.initialize(500, 0));
    SimHooks.pauseTiming();
    io = new TestMotorIO();
    motor = new Motor(io);
    monitor = new Monitor(() -> 0.0);
    recorder = new Recorder();
  }

  @AfterEach
  void tearDown() {
    CommandScheduler.getInstance().unregisterSubsystem(motor, monitor, recorder);
    motor.relay.close();
    monitor.io.close();
    SimHooks.resumeTiming();
  }

  @Test
  void csvIncludesRelayStateAsSecondColumn() throws IOException {
    var command =
        new VoltageDataPointCommand(
            Volts.of(2), Seconds.zero(), Milliseconds.of(10), motor, monitor, recorder);
    for (boolean enabled : new boolean[] {false, true}) {
      motor.setLoad(enabled).initialize();
      command.initialize();
      setMeasurements(1);
      command.execute();
      SimHooks.stepTiming(0.02);
      command.execute();
      command.end(false);
    }
    Path path = tempDir.resolve("load.csv");
    recorder.storeData(path.toString());
    List<String> lines = Files.readAllLines(path);
    assertEquals(3, lines.size());
    assertEquals("appliedVoltage", lines.get(0).split(",")[0]);
    assertEquals("loadEnabled", lines.get(0).split(",")[1]);
    assertEquals("0", lines.get(1).split(",")[1]);
    assertEquals("1", lines.get(2).split(",")[1]);
  }

  @Test
  void measuresOnlyInsideWindowAndRecordsStatistics() throws IOException {
    var command =
        new VoltageDataPointCommand(
            Volts.of(6), Seconds.of(1), Seconds.of(1), motor, monitor, recorder);
    command.initialize();
    assertEquals(6.0, io.voltage.in(Volts), 1e-9);
    setMeasurements(99);
    command.execute();
    SimHooks.stepTiming(1.0);
    for (double value : new double[] {1, 2, 4, 9}) {
      setMeasurements(value);
      command.execute();
      SimHooks.stepTiming(0.25);
    }
    setMeasurements(99);
    command.execute();
    assertTrue(command.isFinished());
    command.end(false);
    assertTrue(io.stopped);
    Map<String, Double> row = row();
    assertEquals(6.0, row.get("appliedVoltage"), 1e-9);
    assertEquals(4.0, row.get("monitorVoltageAverage"), 1e-9);
    assertEquals(3.0, row.get("monitorVoltageMedian"), 1e-9);
    assertEquals(Math.sqrt(9.5), row.get("monitorVoltageStandardDeviation"), 1e-9);
    assertEquals(8.0, row.get("motorVoltageAverage"), 1e-9);
    assertEquals(6.0, row.get("motorVelocityRPSMedian"), 1e-9);
    assertEquals(4.0 * Math.sqrt(9.5), row.get("motorTemperatureCStandardDeviation"), 1e-9);
  }

  @Test
  void ignoresMissingMeasurementsAndClearsSamplesOnReuse() throws IOException {
    var command =
        new VoltageDataPointCommand(
            Volts.of(2), Seconds.zero(), Milliseconds.of(100), motor, monitor, recorder);
    command.initialize();
    setMeasurements(10);
    command.execute();
    command.end(true);
    command.initialize();
    setMeasurements(3);
    monitor.voltage = null;
    command.execute();
    SimHooks.stepTiming(0.05);
    setMeasurements(5);
    command.execute();
    SimHooks.stepTiming(0.05);
    command.execute();
    command.end(false);
    Map<String, Double> row = row();
    assertEquals(5.0, row.get("monitorVoltageAverage"), 1e-9);
    assertEquals(8.0, row.get("motorVoltageMedian"), 1e-9);
    assertEquals(2.0, row.get("motorVoltageStandardDeviation"), 1e-9);
  }

  @Test
  void emptyWindowRecordsMissingStatisticsAndRejectsInvalidTimes() throws IOException {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new VoltageDataPointCommand(
                Volts.of(1), Seconds.of(-1), Seconds.of(1), motor, monitor, recorder));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new VoltageDataPointCommand(
                Volts.of(1), Seconds.zero(), Seconds.zero(), motor, monitor, recorder));
    var command =
        new VoltageDataPointCommand(
            Volts.of(1), Seconds.zero(), Milliseconds.of(10), motor, monitor, recorder);
    command.initialize();
    SimHooks.stepTiming(0.02);
    command.execute();
    assertTrue(command.isFinished());
    command.end(false);
    assertTrue(Double.isNaN(row().get("motorVoltageAverage")));
  }

  private void setMeasurements(double value) {
    monitor.voltage = Volts.of(value);
    motor.inputs.outputVoltage = Volts.of(value * 2);
    motor.inputs.velocity = RotationsPerSecond.of(value * 2);
    motor.inputs.deviceTemp = Celsius.of(value * 4);
  }

  private Map<String, Double> row() throws IOException {
    Path path = tempDir.resolve("data.csv");
    recorder.storeData(path.toString());
    List<String> lines = Files.readAllLines(path);
    assertEquals(2, lines.size());
    String[] columns = lines.get(0).split(",");
    String[] values = lines.get(1).split(",");
    Map<String, Double> row = new LinkedHashMap<>();
    for (int i = 0; i < columns.length; i++) {
      row.put(columns[i], Double.valueOf(values[i]));
    }
    return row;
  }

  private static class TestMotorIO implements MotorIO {
    Voltage voltage;
    boolean stopped;

    @Override
    public void setVoltage(Voltage voltage) {
      this.voltage = voltage;
      stopped = false;
    }

    @Override
    public void stop() {
      stopped = true;
    }
  }
}
