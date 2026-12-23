// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.MotorUnderTest;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.LinearSystemSim;
import frc.robot.subsystems.Monitor.GeneratorSimulation;
import frc.robot.subsystems.MotorTestConstants;

public class MotorIOHardware implements MotorIO {
  public final TalonFX testMotor;
  public final VoltageOut voltageControl;

  public StatusSignal<Voltage> supplyVoltageSignal;
  public StatusSignal<Voltage> outputVoltageSignal;
  public StatusSignal<Current> statorCurrentSignal;
  public StatusSignal<Current> supplyCurrentSignal;
  public StatusSignal<AngularVelocity> velocitySignal;
  public StatusSignal<Temperature> deviceTempSignal;

  // Simulated hardware state
  private TalonFXSimState motorSimState;
  private LinearSystemSim<N1, N1, N1> flywheelSim;

  public MotorIOHardware() {
    testMotor = new TalonFX(MotorTestConstants.kMotorCanID);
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

    if (RobotBase.isSimulation()) {
      setupSimulation();
    }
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

    if (RobotBase.isSimulation()) {
      updateSimulation();
    }
  }

  @Override
  public void setVoltage(Voltage volts) {
    testMotor.setControl(voltageControl.withOutput(volts));
  }

  @Override
  public void stop() {
    testMotor.stopMotor();
  }

  private void setupSimulation() {
    motorSimState = testMotor.getSimState();
    flywheelSim = createFlywheelSim();
  }

  static LinearSystemSim<N1, N1, N1> createFlywheelSim() {
    var plant =
        LinearSystemId.createFlywheelSystem(
            MotorConstants.SIM_MOTOR,
            MotorConstants.FLYWHEEL_MOMENT_OF_INERTIA_KG_METERS_SQUARED,
            MotorConstants.FLYWHEEL_GEAR_RATIO);
    var a = plant.getA().copy();
    double gearing = MotorConstants.FLYWHEEL_GEAR_RATIO;
    a.set(
        0,
        0,
        a.get(0, 0)
            - GeneratorSimulation.motorShaftDamping()
                * gearing
                * gearing
                / MotorConstants.FLYWHEEL_MOMENT_OF_INERTIA_KG_METERS_SQUARED);
    return new LinearSystemSim<>(new LinearSystem<>(a, plant.getB(), plant.getC(), plant.getD()));
  }

  public double getSimRotorVelocityRadPerSec() {
    return flywheelSim.getOutput(0) * MotorConstants.FLYWHEEL_GEAR_RATIO;
  }

  private void updateSimulation() {
    motorSimState.setSupplyVoltage(RobotController.getMeasureBatteryVoltage());
    flywheelSim.setInput(motorSimState.getMotorVoltage());
    double previousVelocity = flywheelSim.getOutput(0);
    flywheelSim.update(TimedRobot.kDefaultPeriod);
    double velocity = flywheelSim.getOutput(0);
    double rotorRotationsPerRadian = MotorConstants.FLYWHEEL_GEAR_RATIO / (2.0 * Math.PI);
    motorSimState.addRotorPosition(
        (previousVelocity + velocity) / 2.0 * TimedRobot.kDefaultPeriod * rotorRotationsPerRadian);
    motorSimState.setRotorVelocity(velocity * rotorRotationsPerRadian);
  }
}
