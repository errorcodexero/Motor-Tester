// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.*;

public class MotorIOHardware implements MotorIO {
  public final TalonFX testMotor;
  public final VoltageOut voltageControl;

  // public final AnalogInput loadSensor;

  public StatusSignal<Voltage> supplyVoltageSignal;
  public StatusSignal<Voltage> outputVoltageSignal;
  public StatusSignal<Current> statorCurrentSignal;
  public StatusSignal<Current> supplyCurrentSignal;
  public StatusSignal<AngularVelocity> velocitySignal;
  public StatusSignal<Temperature> deviceTempSignal;

  public MotorIOHardware(int canid) {
    testMotor = new TalonFX(canid);
    voltageControl = new VoltageOut(0);
    var testConfigs = new TalonFXConfiguration();

    testMotor.getConfigurator().apply(testConfigs);
    // loadSensor = new AnalogInput(0);

    supplyVoltageSignal = testMotor.getSupplyVoltage();
    outputVoltageSignal = testMotor.getMotorVoltage();
    statorCurrentSignal = testMotor.getStatorCurrent();
    supplyCurrentSignal = testMotor.getSupplyCurrent();
    velocitySignal = testMotor.getVelocity();
    deviceTempSignal = testMotor.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50,
        velocitySignal,
        statorCurrentSignal,
        supplyCurrentSignal,
        deviceTempSignal,
        outputVoltageSignal,
        supplyVoltageSignal);

    ParentDevice.optimizeBusUtilizationForAll(testMotor);
  }

  @Override
  public void updateInputs(MotorInputs inputs) {
    BaseStatusSignal.refreshAll(
        supplyVoltageSignal,
        outputVoltageSignal,
        statorCurrentSignal,
        supplyCurrentSignal,
        velocitySignal,
        deviceTempSignal);

    inputs.deviceTemp = deviceTempSignal.getValue();
    inputs.outputVoltage = outputVoltageSignal.getValue();
    inputs.supplyVoltage = supplyVoltageSignal.getValue();
    inputs.statorCurrent = statorCurrentSignal.getValue();
    inputs.supplyCurrent = supplyCurrentSignal.getValue();
    inputs.velocity = velocitySignal.getValue();
    // inputs.loadVoltage = loadSensor.getVoltage() / (0.1089);
  }

  @Override
  public void setVoltage(Voltage volts) {
    testMotor.setControl(voltageControl.withOutput(volts));
  }

  @Override
  public void stop() {
    testMotor.stopMotor();
  }
}
