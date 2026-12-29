// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Recorder.Recorder;
import java.io.IOException;
import java.nio.file.Path;

/** Stores the recorder's data points to a CSV file. */
public class StoreDataCommand extends InstantCommand {
  public StoreDataCommand(String motorName, Recorder recorder) {
    super(
        () -> {
          try {
            recorder.storeUniqueData(Path.of("."), motorName);
          } catch (IOException e) {
            DriverStation.reportError(
                "Failed to store recorded data for " + motorName + ": " + e.getMessage(), false);
          }
        },
        recorder);
  }

  @Override
  public boolean runsWhenDisabled() {
    return true;
  }
}
