package frc.robot.subsystems;

public class MotorIOHardware implements MotorIO {
    public final TalonFX testMotor;
    
    public MotorIOHardware(int canid){
        testMotor = new TalonFX(canid);
    }
}
