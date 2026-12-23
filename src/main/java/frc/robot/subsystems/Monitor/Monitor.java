// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Monitor;

import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.AnalogInputSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.MotorTestConstants;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

public class Monitor extends SubsystemBase {
  public final AnalogInput io;
  public Voltage voltage;
  private final DoubleSupplier motorVelocityRadPerSec;
  private final AnalogInputSim analogSim;

  public Monitor(DoubleSupplier motorVelocityRadPerSec) {
    this.io = new AnalogInput(MotorTestConstants.kAnalogInputID);
    this.motorVelocityRadPerSec = motorVelocityRadPerSec;
    analogSim = RobotBase.isSimulation() ? new AnalogInputSim(io) : null;
  }

  @Override
  public void periodic() {
    if (analogSim != null) {
      analogSim.setVoltage(GeneratorSimulation.analogVoltage(motorVelocityRadPerSec.getAsDouble()));
    }
    voltage = Volts.of(io.getVoltage());
    Logger.recordOutput("Voltage", voltage);
  }
}
