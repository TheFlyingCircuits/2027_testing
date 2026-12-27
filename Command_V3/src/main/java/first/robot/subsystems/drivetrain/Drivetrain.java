package first.robot.subsystems.drivetrain;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.Trajectory;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;

import first.robot.Constants.DrivetrainConstants;
import first.robot.subsystems.drivetrain.drivetrain_util.Odometry;
import first.robot.subsystems.drivetrain.gyro.GyroIO;
import first.robot.subsystems.drivetrain.swerve.SwerveModule;
import first.robot.subsystems.drivetrain.swerve.SwerveModuleIO;


public class Drivetrain implements Mechanism {

    public SwerveModule[] swerveModules;

    public Odometry odometry;

    private final PIDController xController = new PIDController(8, 0.1, 0.0);
    private final PIDController yController = new PIDController(8, 0.1, 0.0);

    private final PIDController xControllerToPose = new PIDController(3.1, 0.0, 0.02);
    private final PIDController yControllerToPose = new PIDController(3.1, 0.0, 0.02);
    private final PIDController headingControllerAiming = new PIDController(3.6, 0.0, 0.02);

    double xyToleranceM = 0.03;
    double anlgeToleranceDeg = 1.0;

    private final PIDController headingController = new PIDController(8.0, 0.0, 0.0);


    public Drivetrain(
        GyroIO gyroIO, 
        SwerveModuleIO flSwerveModuleIO, 
        SwerveModuleIO frSwerveModuleIO, 
        SwerveModuleIO blSwerveModuleIO, 
        SwerveModuleIO brSwerveModuleIO
    ) {

        headingController.enableContinuousInput(-Math.PI, Math.PI);
        headingControllerAiming.enableContinuousInput(-Math.PI, Math.PI);

        xControllerToPose.setTolerance(0.2);
        yControllerToPose.setTolerance(0.02);
        headingControllerAiming.setTolerance(UnitConversions.degreesToRadians(0.9));

        swerveModules = new SwerveModule[] {
            new SwerveModule(flSwerveModuleIO, 0, "frontLeft"),
            new SwerveModule(frSwerveModuleIO, 1, "frontRight"),
            new SwerveModule(blSwerveModuleIO, 2, "backLeft"),
            new SwerveModule(brSwerveModuleIO, 3, "backRight")
        };

        this.odometry = new Odometry(this, gyroIO);
        Logger.recordOutput("choreo target pose", new Pose2d(0, 0, new Rotation2d()));

        Scheduler.getDefault().addPeriodic(() -> periodic());
    }



    public void periodic() {

        Logger.processInputs("gyroInputs", odometry.gyroInputs);


        odometry.updatePoseEstimator();
        

        Logger.recordOutput("drivetrain/fusedPose", odometry.fusedPoseEstimator.getEstimatedPosition());
        Logger.recordOutput("drivetrain/speedMetersPerSecond", getSpeedMetersPerSecond());

        Logger.recordOutput("drivetrain/swerveModuleStates", getModuleStates());
        Logger.recordOutput("drivetrain/swerveModulePositions", getModulePositions());
    }

    public void setModuleStates(SwerveModuleVelocity[] desiredStates) {
        desiredStates = SwerveDriveKinematics.desaturateWheelVelocities(desiredStates, DrivetrainConstants.maxDesiredTeleopVelocityMetersPerSecond);
        for (SwerveModule mod : swerveModules) {
            mod.setDesiredState(desiredStates[mod.moduleIndex]);
        }
    }

    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] swervePositions = new SwerveModulePosition[4];

        for (SwerveModule mod : swerveModules) {
            swervePositions[mod.moduleIndex] = mod.getPosition();
        }

        return swervePositions;
    }

    public SwerveModuleVelocity[] getModuleStates() {
        SwerveModuleVelocity[] swerveStates = new SwerveModuleVelocity[4];

        for (SwerveModule mod : swerveModules) {
            swerveStates[mod.moduleIndex] = mod.getState();
        }

        return swerveStates;
    }


    //**************** DRIVING ****************//

    /**
     * Drives the robot based on a desired ChassisSpeeds.
     * <p>
     * Takes in a robot relative ChassisSpeeds. Field relative control can be accomplished by using the ChassisSpeeds.fromFieldRelative() method.
     * @param desiredChassisSpeeds - Robot relative ChassisSpeeds object in meters per second and radians per second.
     * @param closedLoop - Whether or not to used closed loop PID control to control the speed of the drive wheels.
    */
    public void robotOrientedDrive(ChassisVelocities desiredChassisSpeeds) {

        SwerveModuleVelocity[] swerveModuleStates = DrivetrainConstants.swerveKinematics.toSwerveModuleVelocities(desiredChassisSpeeds);

        setModuleStates(swerveModuleStates);
    }

    /**
     * Drives the robot at a desired chassis speeds. The coordinate system
     * is the same as the one as the one for setPoseMeters().
     * 
     * @param desiredChassisSpeeds - Field relative chassis speeds, in m/s and rad/s. 
     * @param closedLoop - Whether or not to drive the drive wheels with using feedback control.
     */
    public void fieldOrientedDrive(ChassisVelocities desiredChassisSpeeds) {
        Rotation2d currentOrientation = odometry.getPoseMeters().getRotation();

        ChassisVelocities robotOrientedSpeeds = desiredChassisSpeeds.toRobotRelative(currentOrientation);
        this.robotOrientedDrive(robotOrientedSpeeds);
    }

    public ChassisVelocities getFieldOrientedVelocity() {
        ChassisVelocities robotOrientedSpeeds = DrivetrainConstants.swerveKinematics.toChassisVelocities(getModuleStates());
        return robotOrientedSpeeds.toRobotRelative(odometry.getPoseMeters().getRotation());
    }

    public ChassisVelocities getRobotRelativeVelocityMPS() {
        return DrivetrainConstants.swerveKinematics.toChassisVelocities(getModuleStates());
    }

    public double getSpeedMetersPerSecond() {
        ChassisVelocities v = getFieldOrientedVelocity();
        double s = Math.hypot(v.vx, v.vy);
        return s;
    }

    // functions relating to shooting

    /**
     * This function makes the swerve go in the X pattern and is used when we don't want the robot to be pushed around
     */
    public void swerveXPattern() {
        SwerveModuleVelocity state = new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(135));
        SwerveModuleVelocity state2 = new SwerveModuleVelocity(0.0, Rotation2d.fromDegrees(45));
        SwerveModuleVelocity[] states = {state2,state,state,state2};
        setModuleStates(states);
    }

    public void pidToPose(Pose2d desired, double maxSpeedMetersPerSecond) {
        Logger.recordOutput("drivetrain/pidSetpointMeters", desired);
        // translationController.setP(pValue);

        Pose2d current = odometry.getPoseMeters();

        Translation2d error = desired.getTranslation().minus(current.getTranslation());

        Logger.recordOutput("drivetrain/pidErrorMeters", error);
        
        // double pidOutputMetersPerSecond = -translationController.calculate(error.getNorm(), 0);

        // pidOutputMetersPerSecond = MathUtil.clamp(pidOutputMetersPerSecond, -maxSpeedMetersPerSecond, maxSpeedMetersPerSecond);
        double xErrorM = current.getX() - desired.getX();
        double yErrorM =  current.getY() - desired.getY();
        double xMetersPerSecond = xControllerToPose.calculate(xErrorM);
        double yMetersPerSecond = yControllerToPose.calculate(yErrorM);
        Logger.recordOutput("drivetrain/xError", xErrorM);
        Logger.recordOutput("drivetrain/yError", yErrorM);
        if (xyToleranceM >= Math.abs(xErrorM)) {
            Logger.recordOutput("drivetrain/pidSetpointXReached", true);

            xMetersPerSecond = 0;
        } else {
            Logger.recordOutput("drivetrain/pidSetpointXReached", false);
        }

        if (xyToleranceM >= Math.abs(yErrorM)) {
            yMetersPerSecond = 0;
        }
        
        fieldOrientedDriveWhileAiming(
            new ChassisVelocities(
                xMetersPerSecond,
                yMetersPerSecond,
                0
            ),
            desired.getRotation()
        );
    }

    public void fieldOrientedDriveWhileAiming(ChassisVelocities desiredTranslationalSpeeds, Rotation2d desiredAngle) {
        // Use PID controller to generate a desired angular velocity based on the desired angle
        Rotation2d measuredAngle = odometry.getPoseMeters().getRotation();
        double errorRad = measuredAngle.minus(desiredAngle).getRadians();
        double desiredRadPerSec = headingControllerAiming.calculate(errorRad);
        if (xyToleranceM >= Math.abs(errorRad)) {
            desiredRadPerSec = 0;
        }

        ChassisVelocities desiredSpeeds = new ChassisVelocities(
            desiredTranslationalSpeeds.vx,
            desiredTranslationalSpeeds.vy,
            desiredRadPerSec
        );

        this.fieldOrientedDrive(desiredSpeeds);
    }

    /**
     * This function aims the robot chassis at a specified translation with PID while the robots x and y doesn't move.
     * 
     * @param target A traslation2d of the thing that we want the robot chassis to aim at.
     * @param shouldAimBackwards If true the robot will aim with the back leading instead of the front.
     * @return returns the error in radians, this can be used for checking if within tolerance.
     */
    public double aimAtTranslation(Translation2d target, boolean shouldAimBackwards) {
        // gets robot pose and then subtracts the robot pose vector from target to make the translation
        // vector robot relative instead of field relative
        Pose2d robotPose = odometry.getPoseMeters();
        Translation2d robotToTargetVector = target.minus(robotPose.getTranslation());

        // gets the angle component of the vector going from the robot to the hub through the inverse tangent
        // of the x and y components of the hypotinuse 
        double desiredAngleToTargetRad = Math.atan2(robotToTargetVector.getY(), robotToTargetVector.getX());

        // if should aim with back of robot then rotate target angle by 180 deg
        if(shouldAimBackwards) {
            desiredAngleToTargetRad = Rotation2d.fromRadians(desiredAngleToTargetRad).rotateBy(Rotation2d.k180deg).getRadians();
        }

        // gets error by subtracting both angles with the Rotation2d class
        double errorRad = robotPose.getRotation().minus(Rotation2d.fromRadians(desiredAngleToTargetRad)).getRadians();

        // sets xy velcocity to 0 and uses the heading PID controller to calculate output voltage from our error
        fieldOrientedDrive(new ChassisVelocities(0, 0, 
            headingControllerAiming.calculate(errorRad)));

        // after the aiming is done we return our error in radians
        return errorRad;
    }
    
    // // path following
    // public void followTrajectory(Trajectory<SwerveSample> trajectory, Timer timer, boolean isRedAlliance) {
    //     SwerveSample finalSample= trajectory.getFinalSample(isRedAlliance).get();
    //     SwerveSample sample = finalSample.t <= timer.get() ? finalSample : trajectory.sampleAt(timer.get(), isRedAlliance).get();

    //     // Get the current pose of the robot
    //     Pose2d pose = odometry.getPoseMeters();
    //      Logger.recordOutput("choreo target pose", new Pose2d(sample.x, sample.y, new Rotation2d(sample.heading)));

    //     // Generate the next velocities for the robot
    //     ChassisSpeeds velocities = new ChassisSpeeds(
    //         sample.vx + xController.calculate(pose.getX(), sample.x),
    //         sample.vy + yController.calculate(pose.getY(), sample.y),
    //         sample.omega + headingController.calculate(pose.getRotation().getRadians(), sample.heading)
    //     );

    //     // Apply the generated velocities
    //     fieldOrientedDrive(velocities);
    // }

    // // checkpoint following 
    // public void followCheckpointsTrajectory(Trajectory<SwerveSample> trajectory, Timer timer, boolean isRedAlliance, double checkpointToleranceMeters, double originalFGPAStamp) {
    //     Logger.recordOutput("FollowCheck path time", timer.get());
    //     Logger.recordOutput("FollowCheck real time delta", Timer.getFPGATimestamp() - originalFGPAStamp);
    //     SwerveSample finalSample= trajectory.getFinalSample(isRedAlliance).get();
    //     SwerveSample sample = finalSample.t <= timer.get() ? finalSample : trajectory.sampleAt(timer.get(), isRedAlliance).get();

    //     // Get the current pose of the robot
    //     Pose2d currentPose = odometry.getPoseMeters();
    //     Pose2d choreoTargetPose = new Pose2d(sample.x, sample.y, new Rotation2d(sample.heading));
    //     Logger.recordOutput("choreo target pose", new Pose2d(sample.x, sample.y, new Rotation2d(sample.heading)));

    //     // initializes the target velocities chassis speeds that we input into field oriented drive
    //     ChassisSpeeds velocities;

    //     if(!timer.isRunning()) checkpointToleranceMeters *= 0.3;

    //     // checks if robot error is too much and if so just use pid to get back to last checkpoint/sample pose
    //     // and also use 50% of feedforward velocity
    //     if(checkpointToleranceMeters < Math.abs(choreoTargetPose.minus(currentPose).getTranslation().getNorm())) {

    //         // stop running the timer that is used for setpoints if timer is running
    //         if(timer.isRunning()) {
    //             timer.stop();
    //         }

    //         // use 50% of feed forward to less fight the pid if the pose is really off
    //         velocities = new ChassisSpeeds(
    //             sample.vx*0.0 + xController.calculate(currentPose.getX(), sample.x),
    //             sample.vy*0.0 + yController.calculate(currentPose.getY(), sample.y),
    //             sample.omega*0.0 + headingController.calculate(currentPose.getRotation().getRadians(), sample.heading)
    //         );
    //     } else {

    //         // if tiemer is not running start it up again
    //         if(!timer.isRunning()) {
    //             timer.start();
    //         }

    //         // Generate the next velocities for the robot
    //         velocities = new ChassisSpeeds(
    //             sample.vx + xController.calculate(currentPose.getX(), sample.x),
    //             sample.vy + yController.calculate(currentPose.getY(), sample.y),
    //             sample.omega + headingController.calculate(currentPose.getRotation().getRadians(), sample.heading)
    //         );
    //     }
    
    //     // Apply the generated velocities
    //     fieldOrientedDrive(velocities);
    // }

    // public boolean isAtEndOfTrajectory(double toleranceMeters, double velocityToleranceMPS, double timeSec, SwerveSample finalSample) {
    //     Pose2d pose = odometry.getPoseMeters();

    //     // if the current time is less than 50% of the time it should take to do the path assume path is not done
    //     if((timeSec / finalSample.t) < 0.5) return false;

    //     // see if the linear distance between current robot pose and final path pose is within tolerance
    //     if(pose.getTranslation().getDistance(new Translation2d(finalSample.x, finalSample.y)) <= toleranceMeters) {
    //         // gets the velocity delta from chassis speeds class 
    //         ChassisSpeeds velocityDelta = getFieldOrientedVelocity().minus(finalSample.getChassisSpeeds());
    //         double vxError = Math.abs(velocityDelta.vxMetersPerSecond);
    //         double vyError = Math.abs(velocityDelta.vyMetersPerSecond);

    //         // checks if vx and vy are in tolerance
    //         if((vxError <= velocityToleranceMPS) && (vyError <= velocityToleranceMPS)) {
    //             return true;
    //         }

    //     }
    //     // if it got to this point then the path isn't done
    //     return false;
    // }
}
