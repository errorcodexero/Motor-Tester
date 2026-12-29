// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Monitor;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.AnalogInputSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.MotorTestConstants;
import java.util.Random;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class Monitor extends SubsystemBase {
  public final AnalogInput io;
  public Voltage voltage;
  private final DoubleSupplier motorVelocityRadPerSec;
  private final AnalogInputSim analogSim;
  private final Random simRandom;
  private double simGain;
  private double simOffset;

  public Monitor(DoubleSupplier motorVelocityRadPerSec) {
    this(motorVelocityRadPerSec, new Random());
  }

  Monitor(DoubleSupplier motorVelocityRadPerSec, Random simRandom) {
    this.io = new AnalogInput(MotorTestConstants.kAnalogInputID);
    this.motorVelocityRadPerSec = motorVelocityRadPerSec;
    this.simRandom = simRandom;
    analogSim = RobotBase.isSimulation() ? new AnalogInputSim(io) : null;
    resetSimulationVariation();
  }

  public void resetSimulationVariation() {
    if (analogSim != null) {
      simGain = 1.0 + randomError(MonitorConstants.SIM_GAIN_VARIATION);
      simOffset = randomError(MonitorConstants.SIM_OFFSET_VOLTS);
    }
  }

  private double randomError(double magnitude) {
    return (2.0 * simRandom.nextDouble() - 1.0) * magnitude;
  }

  @Override
  public void periodic() {
    if (analogSim != null) {
      double loadVoltage = GeneratorSimulation.loadVoltage(motorVelocityRadPerSec.getAsDouble());
      double measuredVoltage =
          loadVoltage * MonitorConstants.ANALOG_VOLTAGE_RATIO * simGain
              + simOffset
              + randomError(MonitorConstants.SIM_NOISE_VOLTS);
      analogSim.setVoltage(MathUtil.clamp(measuredVoltage, 0.0, 5.0));
    }
    voltage = Volts.of(io.getVoltage());
    Logger.recordOutput("Voltage", voltage);
  }
}
