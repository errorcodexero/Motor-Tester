// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Recorder;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class RecorderTest {
  @TempDir Path directory;

  @Test
  void numberedFilesNeverOverwriteExistingResults() throws IOException {
    assertTrue(HAL.initialize(500, 0));
    Recorder recorder = new Recorder();
    try {
      recorder.addDataPoint(Map.of("voltage", 3.0));
      Files.writeString(directory.resolve("Falcon-1.csv"), "original");
      Files.writeString(directory.resolve("Falcon-3.csv"), "other");
      assertEquals(
          directory.resolve("Falcon-2.csv"), recorder.storeUniqueData(directory, "Falcon"));
      assertEquals(
          directory.resolve("Falcon-4.csv"), recorder.storeUniqueData(directory, "Falcon"));
      assertEquals(directory.resolve("other-1.csv"), recorder.storeUniqueData(directory, "other"));
      assertEquals("original", Files.readString(directory.resolve("Falcon-1.csv")));
      assertEquals("other", Files.readString(directory.resolve("Falcon-3.csv")));
      assertEquals(
          "voltage\n3.0\n",
          Files.readString(directory.resolve("Falcon-2.csv")).replace("\r\n", "\n"));
      assertThrows(
          IllegalArgumentException.class, () -> recorder.storeUniqueData(directory, "../outside"));
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(recorder);
    }
  }
}
