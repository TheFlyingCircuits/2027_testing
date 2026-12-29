// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.kinematics.ChassisVelocities;

import first.robot.subsystems.HumanDriver;
import first.robot.subsystems.drivetrain.Drivetrain;
import first.robot.subsystems.drivetrain.gyro.GyroIOSim;
import first.robot.subsystems.drivetrain.swerve.SwerveModuleIOSim;

@Logged
public class Robot extends LoggedOpModeRobot  {

  public final boolean atCompetition = false;

  public final Drivetrain drivetrain;

  protected final HumanDriver duncan = new HumanDriver(0);
  final CommandXboxController duncanController;

  public Robot() {
    initAdvantageKit();
    Logger.recordOutput("Test Log", true);

    drivetrain = new Drivetrain(
      new GyroIOSim(){},
      new SwerveModuleIOSim(){},
      new SwerveModuleIOSim(){},
      new SwerveModuleIOSim(){},
      new SwerveModuleIOSim(){}
    );

    duncanController = duncan.getXboxController();
  }

  private void initAdvantageKit() {
    Logger.recordMetadata("projectName", "Commands_V3");
    Logger.addDataReceiver(new NT4Publisher());
    if (atCompetition) {
      Logger.addDataReceiver(new WPILOGWriter()); // <- log to USB stick
    }

    Logger.start();
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
    Epilogue.update(this);
  }
}
