// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Recorder;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.file.FileAlreadyExistsException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public class Recorder extends SubsystemBase {
  private final List<Map<String, Number>> rows = new ArrayList<>();
  private final Set<String> columns = new LinkedHashSet<>();

  /** Appends one data point; columns are the union of all names, in first-seen order. */
  public synchronized void addDataPoint(Map<String, ? extends Number> data) {
    rows.add(new LinkedHashMap<>(data));
    columns.addAll(data.keySet());
  }

  /**
   * Writes all recorded data points, in the order added, to a CSV file. Missing values are empty.
   */
  public synchronized void storeData(String filename) throws IOException {
    Path path = Path.of(filename);
    Path parent = path.toAbsolutePath().getParent();
    if (parent != null) {
      Files.createDirectories(parent);
    }

    try (BufferedWriter out = Files.newBufferedWriter(path)) {
      writeData(out);
    }
  }

  /** Writes a new numbered CSV without overwriting existing results. */
  public synchronized Path storeUniqueData(Path directory, String motorName) throws IOException {
    if (!isValidMotorName(motorName)) {
      throw new IllegalArgumentException("Invalid motor name");
    }
    Files.createDirectories(directory);
    for (long number = 1; number > 0; number++) {
      Path path = directory.resolve(motorName + "-" + number + ".csv");
      try (BufferedWriter out =
          Files.newBufferedWriter(path, StandardOpenOption.CREATE_NEW, StandardOpenOption.WRITE)) {
        writeData(out);
        return path;
      } catch (FileAlreadyExistsException e) {
        // Try the next number.
      }
    }
    throw new IOException("No available output file number");
  }

  public static boolean isValidMotorName(String name) {
    return name != null
        && !name.isBlank()
        && !name.equals(".")
        && !name.equals("..")
        && name.chars().noneMatch(c -> c < 32 || c == 127 || "\\/:*?\"<>|".indexOf(c) >= 0);
  }

  private void writeData(BufferedWriter out) throws IOException {
    out.write(String.join(",", columns));
    out.newLine();
    for (Map<String, Number> row : rows) {
      List<String> values = new ArrayList<>();
      for (String col : columns) {
        Number v = row.get(col);
        values.add(v == null ? "" : v.toString());
      }
      out.write(String.join(",", values));
      out.newLine();
    }
  }

  /** Discards all recorded data. */
  public synchronized void clear() {
    rows.clear();
    columns.clear();
  }
}
