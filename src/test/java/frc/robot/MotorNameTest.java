// Copyright (c) 2026 FRC 1425 Error Code Xero
// http://github.com/errorcodexero
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;

class MotorNameTest {
  @Test
  void dashboardNameGatesTestAndIsCaptured() {
    assertTrue(HAL.initialize(500, 0));
    AtomicInteger starts = new AtomicInteger();
    AtomicReference<String> captured = new AtomicReference<>();
    var factory =
        (java.util.function.Function<String, edu.wpi.first.wpilibj2.command.Command>)
            name -> {
              starts.incrementAndGet();
              captured.set(name);
              return Commands.none();
            };
    SmartDashboard.putString("Motor Name", "   ");
    assertNull(RobotContainer.createNamedTest(SmartDashboard.getString("Motor Name", ""), factory));
    assertNull(RobotContainer.createNamedTest("../motor", factory));
    assertEquals(0, starts.get());

    SmartDashboard.putString("Motor Name", "  Test motor  ");
    assertNotNull(
        RobotContainer.createNamedTest(SmartDashboard.getString("Motor Name", ""), factory));
    SmartDashboard.putString("Motor Name", "other");
    assertEquals("Test motor", captured.get());
    assertEquals(1, starts.get());
  }
}
