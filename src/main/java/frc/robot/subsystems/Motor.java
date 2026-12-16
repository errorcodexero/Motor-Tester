package frc.robot.subsystems;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.units.measure.*;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Motor extends SubsystemBase {
    public final MotorIO io;
    public MotorInputsAutoLogged inputs= new MotorInputsAutoLogged();

    public Motor(MotorIO io){
        this.io = io;
    }

    public void periodic(){
        io.updateInputs(inputs);
        Logger.processInputs("Motor",inputs);
    }

    public Command setVoltage(double volts){
        return Commands.runOnce(()->io.setVoltage(volts));
    }
}
