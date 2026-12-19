package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.Logger;
import org.opencv.core.Mat;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.VelocityUnit;
import edu.wpi.first.units.measure.Velocity;

public class ElevatorTests {

    /*
      
    
       va - vb = vr (difference is rotation)  | 50 - 25 = 25 vr is the "twist"
       va - vr = va - (va - vb) = vb          | 50 - 25 = 25 
       vb - vr = vb - (va - vb) = 2vb - va    | 25 - 25 =  0 vb is the common "feed"

       |  50 - -25 =  75 | -50 - -25 = -25 |  50 - -25 =  75 |  50 - -25 =  75 |  50 - -25 =  75 
       |  50 -  75 = -25 | -50 - -25 = -25 |  50 -  25 =  25 |  50 -  25 =  25 |  50 -  25 =  25 
       | -25 -  75 =-100 | -25 - -25 =   0 | -25 -  25 =   0 | -25 -  25 =   0 | -25 -  25 =   0 
                     NC
       
     */
    @Test
    public void ControlTest1() {
        Calc(0.0, 0.0); // all left 1/2
        Calc(0.5, 0.0); // all left 1/2
        Calc(1.0, 0.0); // all left
        Calc(1.0, 0.5); // all left
        Calc(1.0, 1.0); // left + right - straight up
        Calc(0.5, 1.0); // left + right - straight up, 1/2 speed
        Calc(0.0, 1.0); // +L

    }

    @Test
    public void ControlTestQI() {
        Calc(0.00, 0.00); // 
        Calc(1.00, 0.00); // 
        Calc(1.00, 0.25); // 
        Calc(1.00, 0.50); // 
        Calc(1.00, 0.75); // 
        Calc(1.00, 1.00); // 
        Calc(0.75, 1.00); // 
        Calc(0.50, 1.00); // 
        Calc(0.25, 1.00); // 
        Calc(0.00, 1.00); // 
    }
    
    @Test
    public void ControlTestQII() {
        Calc(1.00, -0.00); // 
        Calc(1.00, -0.25); // 
        Calc(1.00, -0.50); // 
        Calc(1.00, -0.75); // 
        Calc(1.00, -1.00); // 
        Calc(0.75, -1.00); // 
        Calc(0.50, -1.00); // 
        Calc(0.25, -1.00); // 
        Calc(0.00, -1.00); // 
    }

    @Test
    public void ControlTestQIII() {
        Calc(-0.00, -1.00); // 
        Calc(-0.25, -1.00); // 
        Calc(-0.50, -1.00); // 
        Calc(-0.75, -1.00); // 
        Calc(-1.00, -1.00); // 
        Calc(-1.00, -0.75); // 
        Calc(-1.00, -0.50); // 
        Calc(-1.00, -0.25); // 
        Calc(-1.00, -0.00); // 
    }
    @Test
    public void ControlTestQIV() {
        Calc(-1.00, 0.00); // 
        Calc(-1.00, 0.25); // 
        Calc(-1.00, 0.50); // 
        Calc(-1.00, 0.75); // 
        Calc(-1.00, 1.00); // 
        Calc(-0.75, 1.00); // 
        Calc(-0.50, 1.00); // 
        Calc(-0.25, 1.00); // 
        Calc(-0.00, 1.00); // 
    }
    
    void Calc(double raise, double rotate){

        // just use normal algebra quandrants
        double length = Math.sqrt(rotate * rotate + raise * raise);
        double angle = Math.atan2(raise, rotate);// - Math.PI/2; // 0 is straight up
        if (length > 1) {
            length = 1.0;
        }
        raise = Math.sin(angle) * length; // y axis
        rotate = Math.cos(angle) * length; // x axis

        // double direction = Math.PI / 2; // up + 90deg
        // if (Math.signum(raise) == -1) {
        //     direction = -Math.PI / 2; // down - 90deg
        // }
        // double twistComponentLeft = direction; 
        // double twistComponentRight = direction; //- (Math.PI/4);
        // if (Math.signum(rotate) == -1) {

        //     twistComponentRight = angle * 2.0; //+ (Math.PI/4);
        // }
        // if (Math.signum(rotate) == 1) {

        //     twistComponentLeft = angle * 2.0; //+ (Math.PI/4);
        // }
        double leftGain = calcGain(angle);
        double rightGain = calcGain(angle - Math.PI/2);
        double left = length * leftGain;
        double right = length * rightGain;
        System.out.printf("%+.2f %+.2f > %+3.0f  --   %+.2f %+.2f%n", raise, rotate, Units.radiansToDegrees(angle), left, right);
        
    }
    
    @Test
    public void TestGain() {
        calcGain(- Math.PI/8);
        calcGain(0);
        calcGain(1 * Math.PI / 8);
        calcGain(2 * Math.PI / 8);
        calcGain(3 * Math.PI / 8);
        calcGain(4 * Math.PI / 8);
        calcGain(5 * Math.PI / 8);
        calcGain(6 * Math.PI / 8);
        calcGain(7 * Math.PI / 8);
        calcGain(8 * Math.PI / 8);
        calcGain(Math.PI + 1 * Math.PI / 8);
        calcGain(Math.PI + 2 * Math.PI / 8);
        calcGain(Math.PI + 3 * Math.PI / 8);
        calcGain(Math.PI + 4 * Math.PI / 8);
        calcGain(Math.PI + 5 * Math.PI / 8);
        calcGain(Math.PI + 6 * Math.PI / 8);
        calcGain(Math.PI + 7 * Math.PI / 8);
        calcGain(Math.PI + 8 * Math.PI / 8);
        calcGain(Math.PI + 9 * Math.PI / 8);
    }

    double calcGain(double angle) {
        if (angle >= 2 * Math.PI) angle -= 2 * Math.PI;
        if (angle < 0 ) angle += 2 * Math.PI;
        double sin = Math.sin(angle);
        double cos = Math.cos(angle);
        double gain = 1.0; // quadrants I and II
        if (Math.signum(sin) == -1) { // Q III and IV
            gain = -1;
        }
        if (Math.signum(sin) != 0 && Math.signum(cos) != 0) {
            if (Math.signum(sin) != Math.signum(cos)) { // Q II and IV
                gain = gain * Math.cos(2 * (angle - Math.PI/2 ));
            }
        }
        //System.out.printf("%+4.1f  --  %+.2f%n", Units.radiansToDegrees(angle), gain);
        return gain;
    }

    @Test
    public void DCMotorTest() {
        HAL.initialize(500, 0);
        ElevatorIOSim io = new ElevatorIOSim();
        ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

        io.setVoltage(12,0); // check max rpm (5676) -- just left

        int i = 0;
        double vl = 0;
        double vlprev = -1;
        double vArm = 0;
        while (Math.abs(vl - vlprev) > 0.005) {
            i++;
            vlprev = vl;
            io.updateInputs(inputs);
            vl = io.left.getAngularVelocityRPM();
            vArm = inputs.armVelocityRadPerSec; // with just left motor, counterclockwise rot
        }
        double freeSpeedRadPerSec = io.left.getGearbox().freeSpeedRadPerSec; // this will NOT include the reduction
        double freeSpeedRpm = Units.radiansPerSecondToRotationsPerMinute(freeSpeedRadPerSec);
        double armRpm = Units.radiansPerSecondToRotationsPerMinute(vArm);
        assertTrue(Math.abs(vl - (freeSpeedRpm/ElevatorSubsystem.motorReduction)) < 100); // expecting around 1100, seeing 1154
        assertEquals(-1, Math.signum(armRpm)); // clockwise is negative
        assertTrue(Math.abs((Math.abs(armRpm) - ((freeSpeedRpm/ElevatorSubsystem.motorReduction)/ElevatorSubsystem.armReduction))) < 1); // -48
        assertEquals((inputs.leftPositionRad * ElevatorSubsystem.pulleyRadius) / 2 , inputs.elevatorPosition); // rose 1/2 the belt feed
    }

    @Test
    public void SubsystemStartTest() {
        HAL.initialize(500, 0);
        ElevatorIOSim io = new ElevatorIOSim();
        ElevatorSubsystem subsystem = new ElevatorSubsystem(io);

        double eh = 0; // height of ElevatorSim
        var lpm = subsystem.getLeftPositionMeters();
        var rpm = subsystem.getRightPositionMeters();
        assertEquals(lpm, rpm);
        //assertEquals(lpm, ElevatorSubsystem.centerWidth);
        assertEquals(0.0, subsystem.GetHeight(), 0.001);
        subsystem.lower(); // io sim detects belt constraint
        subsystem.stop();
        assertEquals(0.0, subsystem.GetHeight(), 0.001);

        subsystem.rotate(12, 12);printPosition(subsystem);
        subsystem.rotate(12, 12);printPosition(subsystem);
        subsystem.rotate(12, 12);printPosition(subsystem);
        subsystem.rotate(12, 12);printPosition(subsystem);
        subsystem.rotate(12, 12);printPosition(subsystem);
        subsystem.rotate(12, 12);printPosition(subsystem);

        while (subsystem.GetHeight() < ElevatorSubsystem.maxElevatorPosition - 0.2) {
            subsystem.raise();
        }
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
        subsystem.raise(); System.out.println(Inches.convertFrom(subsystem.GetHeight(), Meters));
    }
    
    @Test
    public void SubsystemRotateTest() {
        HAL.initialize(500, 0);
        ElevatorIOSim io = new ElevatorIOSim();
        ElevatorSubsystem subsystem = new ElevatorSubsystem(io);
        printPosition(subsystem);
        subsystem.rotate(12, 12);printPosition(subsystem);
        subsystem.rotate(4, 12);printPosition(subsystem);
        subsystem.rotate(3, 12);printPosition(subsystem);
        subsystem.rotate(2, 12);printPosition(subsystem);
        subsystem.rotate(1, 12);printPosition(subsystem);
        subsystem.rotate(0, 12);printPosition(subsystem);
        subsystem.rotate(-1, 12);printPosition(subsystem);
        subsystem.rotate(-2, 12);printPosition(subsystem);
        subsystem.rotate(-3, 12);printPosition(subsystem);
        subsystem.rotate(-4, 12);printPosition(subsystem);
        subsystem.rotate(-5, 12);printPosition(subsystem);
        subsystem.rotate(-6, 12);printPosition(subsystem);
        subsystem.rotate(-7, 12);printPosition(subsystem);
        subsystem.rotate(-8, 12);printPosition(subsystem);
        subsystem.rotate(-9, 12);printPosition(subsystem);
        subsystem.rotate(-10, 12);printPosition(subsystem);
        subsystem.rotate(-11, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
        subsystem.rotate(-12, 12);printPosition(subsystem);
    }

    void printPosition(ElevatorSubsystem subsystem) {
        System.out.printf("%.2f %.2f %.2f %.2f%n",
            Inches.convertFrom(subsystem.getLeftPositionMeters(), Meters),
            Inches.convertFrom(subsystem.getRightPositionMeters(), Meters),
            Inches.convertFrom(subsystem.GetHeight(), Meters),
            subsystem.getArmDegrees()
        );
    }


    @Test
    public void LiftTest() {
        HAL.initialize(500, 0);
        ElevatorIOSim io = new ElevatorIOSim();
        ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
        double eh = 0; // height of ElevatorSim
        
        io.setVoltage(12, 12); // pull elevator up
        periodic(io, inputs);
        //eh = io.elevator.getPositionMeters();
        periodic(io, inputs);
        //eh = io.elevator.getPositionMeters();
        periodic(io, inputs);
        //eh = io.elevator.getPositionMeters();
    }

    @Test
    public void RotateTest() {
        HAL.initialize(500, 0);
        ElevatorIOSim io = new ElevatorIOSim();
        ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
        double seh = 0; // height of ElevatorSim
        double eh = 0; // height of ElevatorSim
        double arm = 0; // angle
        
        io.setVoltage(-12, 12); // spin arm
        periodic(io, inputs);
        //seh = io.elevator.getPositionMeters();
        eh = inputs.elevatorPosition;
        arm = inputs.armPositionRad;
        periodic(io, inputs);
        //seh = io.elevator.getPositionMeters();
        eh = inputs.elevatorPosition;
        arm = inputs.armPositionRad;
        periodic(io, inputs);
        //seh = io.elevator.getPositionMeters();
        eh = inputs.elevatorPosition;
        arm = inputs.armPositionRad;
    }

    static void periodic(ElevatorIO io, ElevatorIOInputsAutoLogged inputs) {
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);
    }
}
