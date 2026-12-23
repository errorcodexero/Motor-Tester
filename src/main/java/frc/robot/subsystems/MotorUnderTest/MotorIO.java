// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.MotorUnderTest;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;

public interface MotorIO {
  @AutoLog
  public static class MotorInputs {
    public Voltage supplyVoltage = Volts.zero();
    public Voltage outputVoltage = Volts.zero();

    public Current statorCurrent = Amps.zero();
    public Current supplyCurrent = Amps.zero();

    public AngularVelocity velocity = RotationsPerSecond.zero();
    public Temperature deviceTemp = Celsius.zero();
  }

  public default void updateInputs(MotorInputs inputs) {}

  public default void setVoltage(Voltage volts) {}

  public default void stop() {}
}
