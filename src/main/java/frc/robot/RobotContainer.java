// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.Motor;
import frc.robot.subsystems.MotorIOHardware;

public class RobotContainer {

  private Motor motor;
  public RobotContainer() {
    motor= new Motor(new MotorIOHardware(0));
  }
  
  public Command getAutonomousCommand() {
    return Commands.sequence();
  }
}
