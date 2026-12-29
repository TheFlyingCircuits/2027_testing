package first.robot.subsystems;

import java.util.Optional;

import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.kinematics.ChassisVelocities;

import first.robot.Constants.ControllerConstants;
import first.robot.Constants.DrivetrainConstants;
/**
 * A wrapper class for driver controls
 */
public class HumanDriver {

    private CommandXboxController controller;

    public HumanDriver(int xboxControllerPort) {
        controller = new CommandXboxController(xboxControllerPort);
    }

    public CommandXboxController getXboxController() {
        return controller;
    }

    public ChassisVelocities getRequestedFieldOrientedVelocity() {
        return this.getRequestedRobotVelocity(true);
    }

    public ChassisVelocities getRequestedRobotOrientedVelocity() {
        return this.getRequestedRobotVelocity(false);
    }

    // /** Generates a command to rumble the controller at a given strength.
    //  * @param strength - Strength to rumble the controller at, from 0 to 1.
    //  */
    // public Command rumbleController(double strength) {
    //     return Commands.runEnd(() -> {controller.getHID().setRumble(RumbleType.kBothRumble, strength);},
    //                            () -> {controller.getHID().setRumble(RumbleType.kBothRumble, 0);});
    // }

    private ChassisVelocities getRequestedRobotVelocity(boolean fieldRelative) {
        if (RobotState.isAutonomous()) {
            // make sure no spurrious inputs are sent during auto.
            // this could effect commands used in auto which
            // normally use the controller in teleop (e.g. translationController in speakerShot())
            return new ChassisVelocities();
        }

        double rawThrottleY = -controller.getLeftX(); // Positive robot y is to the left, which is negative controller x
        double rawThrottleX = -controller.getLeftY(); // positive robot x is forward, which is negative controller y (for aircraft reasons)
        double angle = Math.atan2(rawThrottleY, rawThrottleX);

        // Apply deadzone and enforce max throttle
        double totalThrottle = Math.sqrt(rawThrottleX*rawThrottleX + rawThrottleY*rawThrottleY);
        if (totalThrottle < ControllerConstants.controllerDeadzone) {
            totalThrottle = 0;
        }
        if (totalThrottle > 1) {
            totalThrottle = 1; // stickX and stickY both range from [-1, 1], and can
                               // sometimes have a net magnitude that is greater than 1
        }

        // Increase sensitivity at slower speeds
        // adjust this power value for diffferences in how the robot handles (recommended between 1.5 and 3)
        // ^ old comment from original JoystickDrive command
        totalThrottle = Math.pow(totalThrottle, 2);
        double desiredSpeed = totalThrottle * DrivetrainConstants.maxDesiredTeleopVelocityMetersPerSecond;

        // Get desired rotation speed from right stick
        double angularThrottle = -controller.getRightX();
        if (Math.abs(angularThrottle) < ControllerConstants.controllerDeadzone) {
            angularThrottle = 0;
        }
        if (Math.abs(angularThrottle) > 1.0) {
            angularThrottle = Math.signum(angularThrottle) * 1.0;
        }
        angularThrottle = Math.signum(angularThrottle) * Math.pow(Math.abs(angularThrottle), 2);
        double desiredAngularSpeed = angularThrottle * DrivetrainConstants.maxDesiredTeleopAngularVelocityRadiansPerSecond;

        ChassisVelocities requestedVelocity = new ChassisVelocities();
        requestedVelocity.vx = desiredSpeed * Math.cos(angle);
        requestedVelocity.vy = desiredSpeed * Math.sin(angle);
        requestedVelocity.omega = desiredAngularSpeed;

        if (fieldRelative) {
            // Field relative velocities are specified from the blue alliance perspective
            // so they need to be flipped if on red alliance
            Optional<Alliance> alliance = MatchState.getAlliance();
            if (alliance.isPresent() && alliance.get() == Alliance.RED) {
                requestedVelocity.vx *= -1; // forward on blue is +blueX, forward on red is -blueX
                requestedVelocity.vy *= -1; // left on blue is +blueY, left on red is -blueY
            }
        }

        return requestedVelocity;
    }
    
}
