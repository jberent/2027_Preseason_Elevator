package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class ElevatorCommands {
    static final double DEADBAND = 0.1;
    static final double maxSpeed = ElevatorSubsystem.getMotorInfo().freeSpeedRadPerSec / ElevatorSubsystem.motorReduction;
    static final double maxSpeedVertical = maxSpeed; // each motor
    static final double maxSpeedPosition = maxSpeed * ElevatorSubsystem.pulleyRadius; // both pulleys working together with no rotation
    static final double maxSpeedRotate = maxSpeed / ElevatorSubsystem.armReduction; // all rotation, no pulleys going up and down together

    public static Command SetElevatorPosition(ElevatorSubsystem elevator, double position) {
        ProfiledPIDController m_controller =
            new ProfiledPIDController(
                kElevatorKp,
                kElevatorKi,
                kElevatorKd,
                new TrapezoidProfile.Constraints(2.45, 2.45));
        ElevatorFeedforward m_feedforward =
            new ElevatorFeedforward(
                kElevatorkS,
                kElevatorkG,
                kElevatorkV,
                kElevatorkA);

        return Commands.run(() -> {
            m_controller.setGoal(position);
            // With the setpoint value we run PID control like normal
            double pidOutput = m_controller.calculate(elevator.GetElevatorPosition());
            double feedforwardOutput = m_feedforward.calculate(m_controller.getSetpoint().velocity);
            elevator.runOpenLoop(pidOutput + feedforwardOutput, pidOutput + feedforwardOutput);
        }, elevator);
    }

    public static Command SetArmPosition(double position) {
        return Commands.run(()->{});
    }

    public static final double kElevatorKp = 5;
    public static final double kElevatorKi = 0;
    public static final double kElevatorKd = 0;

    public static final double kElevatorkS = 0.0; // volts (V)
    public static final double kElevatorkG = 0.762; // volts (V)
    public static final double kElevatorkV = 0.762; // volt per velocity (V/(m/s))
    public static final double kElevatorkA = 0.0; // volt per acceleration (V/(m/s²))

    public static final double kElevatorGearing = 10.0;
    public static final double kElevatorDrumRadius = Units.inchesToMeters(2.0);
    public static final double kCarriageMass = 4.0; // kg


    public static Command ElevCommand(ElevatorSubsystem elevator, DoubleSupplier elevatorSupplier, DoubleSupplier armSupplier) {
        return Commands.run(() -> {
                // Apply deadband
                double riseCommand = MathUtil.applyDeadband(elevatorSupplier.getAsDouble(), DEADBAND);
                double rotateCommand = MathUtil.applyDeadband(armSupplier.getAsDouble(), DEADBAND);

                // Calculate speeds for each pulley motor
                if (elevator.GetElevatorPosition() >= (ElevatorSubsystem.maxElevatorPosition - 0.01) && riseCommand > 0 ) {
                    riseCommand = 0;
                }
                if (elevator.GetElevatorPosition() <= (ElevatorSubsystem.minElevatorPosition + 0.01) && riseCommand < 0 ) {
                    riseCommand = 0;
                }
                WheelSpeeds speeds = getWheelSpeeds(riseCommand, rotateCommand, true);

                // Apply output
                elevator.runClosedLoop(speeds.left, speeds.right);
            }, elevator);
    }

    static class WheelSpeeds {
        /** Left wheel speed. */
        public double left;
    
        /** Right wheel speed. */
        public double right;
    
        /** Constructs a WheelSpeeds with zeroes for left and right speeds. */
        public WheelSpeeds() {}
    
        /**
         * Constructs a WheelSpeeds.
         *
         * @param left The left speed [-1.0..1.0].
         * @param right The right speed [-1.0..1.0].
         */
        public WheelSpeeds(double left, double right) {
            this.left = left;
            this.right = right;
        }
    }
    
    static WheelSpeeds getWheelSpeeds(double rise, double rotate, boolean squareInputs) {
        rise = MathUtil.clamp(rise, -1.0, 1.0);
        rotate = MathUtil.clamp(rotate, -1.0, 1.0);

        // Square the inputs (while preserving the sign) to increase fine control
        // while permitting full power.
        if (squareInputs) {
          rise = MathUtil.copyDirectionPow(rise, 2);
          rotate = MathUtil.copyDirectionPow(rotate, 2);
        }

        // double xSpeed = rise * maxSpeedVertical;
        // double zRotation = rotate * maxSpeedRotate;

        // double leftSpeed = xSpeed - zRotation;
        // double rightSpeed = xSpeed + zRotation;

        // // Find the maximum possible value of (throttle + turn) along the vector
        // // that the joystick is pointing, then desaturate the wheel speeds
        // double greaterInput = Math.max(Math.abs(xSpeed), Math.abs(zRotation));
        // double lesserInput = Math.min(Math.abs(xSpeed), Math.abs(zRotation));
        // if (greaterInput == 0.0) {
        //   return new WheelSpeeds(0.0, 0.0);
        // }
        // // double saturatedInput = (greaterInput + lesserInput) / maxSpeed;
        // // leftSpeed /= saturatedInput;
        // // rightSpeed /= saturatedInput;
        WheelSpeeds commandSpeeds = getWheelCommands(rise,rotate);
        return new WheelSpeeds(commandSpeeds.left * maxSpeed, commandSpeeds.right * maxSpeed);
    }

    static WheelSpeeds getWheelCommands(double rise, double rotate) {

        // just use normal algebra quandrants
        double length = Math.sqrt(rotate * rotate + rise * rise);
        double angle = Math.atan2(rise, rotate);// - Math.PI/2; // 0 is straight up
        if (length > 1) {
            length = 1.0;
        }
        rise = Math.sin(angle) * length; // y axis
        rotate = Math.cos(angle) * length; // x axis
        double leftGain = calcGain(angle);
        double rightGain = calcGain(angle - Math.PI/2);
        double left = length * leftGain;
        double right = length * rightGain;
        //System.out.printf("%+.2f %+.2f > %+3.0f  --   %+.2f %+.2f%n", rise, rotate, Units.radiansToDegrees(angle), left, right);
        
        return new WheelSpeeds(left, right);
    }

    public static double calcGain(double angle) {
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
        return gain;
    }


}
