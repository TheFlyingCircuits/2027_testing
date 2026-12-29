package first.robot.subsystems.drivetrain.swerve;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.MathUtil;


public class SwerveModule {
    public int moduleIndex;

    private SwerveModuleIO io;
    private SwerveModuleIOInputsAutoLogged inputs;

    private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};
    
    private String name;

     public SwerveModule(SwerveModuleIO io, int moduleIndex, String name) {
        this.io = io;
        this.moduleIndex = moduleIndex;
        this.name = name;

        inputs = new SwerveModuleIOInputsAutoLogged();
    }

    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("swerveModuleInputs/"+name, inputs);

         // Calculate positions for odometry
        // int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
        // odometryPositions = new SwerveModulePosition[sampleCount];

        // for (int i = 0; i < sampleCount; i++) {
        //     double positionMeters = inputs.odometryDrivePositionsRad[i] * SwerveModuleConstants.wheelRadiusMeters;
        //     Rotation2d angle = inputs.odometryTurnPositions[i];
        //     odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
        // }
    }

    public void playMusic(String song) {
        io.playMusic(song);
    }

    public void stopMusic() {
        io.stopMusic();
    }

    private SwerveModuleVelocity  constrainState(SwerveModuleVelocity  toConstrain) {
        double originalDegrees = toConstrain.angle.getDegrees();
        double constrainedDegrees = MathUtil.inputModulus(originalDegrees, -180, 180);
        return new SwerveModuleVelocity (toConstrain.velocity, Rotation2d.fromDegrees(constrainedDegrees));
    }

    public void setDesiredState(SwerveModuleVelocity  desiredState) {
        // Make sure the desired state's angle is in the range [-180, 180], so it can be appropriately
        // compared to the current angle from the CANCoder. We verified that you need constrainState()
        // to be called both before and after SwerveModuleState.optimize().
        desiredState = constrainState(desiredState);
        desiredState = desiredState.optimize(
            Rotation2d.fromDegrees(inputs.angleAbsolutePositionDegrees)
        );
        // System.out.println(desiredState.angle.getDegrees());

                
        setDesiredStateNoOptimize(desiredState);
    }

    public void setDesiredStateNoOptimize(SwerveModuleVelocity desiredState) {
        desiredState = constrainState(desiredState); // constrain one more time after optimization just to be safe, because I'm unsure if optimization can ever pull the angle out of [-180, 180]
        io.setDriveVelocity(desiredState.velocity);
        io.setTurnAngle(desiredState.angle.getDegrees());
    }


    public SwerveModuleVelocity getState() {

        return new SwerveModuleVelocity(
            inputs.driveVelocityMetersPerSecond,
            Rotation2d.fromDegrees(
                // Use the absolute encoder.
                inputs.angleAbsolutePositionDegrees)
            );
    }



    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
            inputs.drivePositionMeters,
            // Use the absolute encoder.
            Rotation2d.fromDegrees(inputs.angleAbsolutePositionDegrees)
        );
        
    }


    // public SwerveModulePosition[] getOdometryPositions() {
    //     return odometryPositions;
    // }

    // public double[] getOdometryTimestamps() {
    //     return inputs.odometryTimestamps;
    // }

}
