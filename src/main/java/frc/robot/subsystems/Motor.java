// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.units.Measure;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.io.FileWriter;
import java.io.IOException;

import org.littletonrobotics.junction.Logger;

public class Motor extends SubsystemBase {
  public final MotorIO io;
  public MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

  public Motor(MotorIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Motor", inputs);
  }

  public Command setVoltage(double volts) {
    return Commands.runOnce(() -> io.setVoltage(volts));
  }


  public String[] motorInputArray = {
    inputs.supplyVoltage.toString(),
    inputs.outputVoltage.toString(),
    inputs.supplyCurrent.toString(),
    inputs.statorCurrent.toString(),
    inputs.deviceTemp.toString(),
    inputs.velocity.toString()
  };

  private void generateCSVFile(String fileName) {
    try {
      FileWriter writer = new FileWriter(fileName);
      writer.write(motorInputArray[0]);
      writer.write(motorInputArray[1]);
      writer.write(motorInputArray[2]);
      writer.write(motorInputArray[3]);
      writer.write(motorInputArray[4]);
      writer.write(motorInputArray[5]);

      writer.flush();
      writer.close();
    }
    catch(IOException e) {
    }
    generateCSVFile("/Users/cruzy/Desktop/Robotics/generated");
  }
}
