package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.units.measure.*;

public interface MotorIO {
    @AutoLog
    public static class MotorInputs{
        public Voltage supplyVoltage = Volts.zero();
        public Voltage outputVoltage = Volts.zero();

        public Current statorCurrent = Amps.zero();
        public Current supplyCurrent = Amps.zero();

        public AngularVelocity velocity = RotationsPerSecond.zero();
        public Temperature deviceTemp = Celsius.zero();
    }
    public default void updateInputs(MotorInputs inputs){}
    public default void setVoltage(double volts){}
} 
