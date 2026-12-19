// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import org.littletonrobotics.junction.Logger;

public class Motor extends SubsystemBase {
  public final MotorIO io;
  public MotorInputsAutoLogged inputs = new MotorInputsAutoLogged();

  private Double timestamp = 0.0;

  public Motor(MotorIO io) {
    this.io = io;
  }

  public ArrayList<String> arrayList = new ArrayList<>();

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Motor", inputs);
    timestamp += 0.02;
    arrayList.add(
        "at " + timestamp.toString() + " output voltage " + inputs.outputVoltage.toString() + ", ");
    arrayList.add("supply voltage " + inputs.supplyVoltage.toString() + ", ");
    arrayList.add("supply current " + inputs.supplyCurrent.toString() + ", ");
    arrayList.add("stator current " + inputs.statorCurrent.toString() + ", ");
    arrayList.add("velocity " + inputs.velocity.toString() + ",  ");
    arrayList.add("tempurature " + inputs.deviceTemp.toString() + "/n");
  }

  public Command setVoltage(Voltage volts) {
    return Commands.startEnd(() -> io.setVoltage(volts), () -> io.stop());
  }

  public Command stop() {
    return Commands.runOnce(() -> io.stop());
  }

  public void generateCSVFile(String fileName) {
    try {
      FileWriter writer = new FileWriter(fileName);

      for (var i = 0; i < 500; i += 6) {
        writer.write(arrayList.get(i));
        writer.write(arrayList.get(i + 1));
        writer.write(arrayList.get(i + 2));
        writer.write(arrayList.get(i + 3));
        writer.write(arrayList.get(i + 4));
        writer.write(arrayList.get(i + 5));
      }

      writer.flush();
      writer.close();
    } catch (IOException e) {
    }
  }
}
