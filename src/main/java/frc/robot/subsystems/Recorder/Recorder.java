// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.Recorder;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.io.IOException;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

public class Recorder extends SubsystemBase {
  private final List<Map<String, Double>> rows = new ArrayList<>();
  private final Set<String> columns = new LinkedHashSet<>();

  /** Appends one data point; columns are the union of all names, in first-seen order. */
  public synchronized void addDataPoint(Map<String, Double> data) {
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

    try (PrintWriter out = new PrintWriter(Files.newBufferedWriter(path))) {
      out.println(String.join(",", columns));
      for (Map<String, Double> row : rows) {
        List<String> values = new ArrayList<>();
        for (String col : columns) {
          Double v = row.get(col);
          values.add(v == null ? "" : v.toString());
        }
        out.println(String.join(",", values));
      }
    }
  }

  /** Discards all recorded data. */
  public synchronized void clear() {
    rows.clear();
    columns.clear();
  }
}
