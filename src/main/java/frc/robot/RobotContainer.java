// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.DriveToNote;
import frc.robot.commands.FeedCenterCmd;
import frc.robot.commands.FulcrumCmd;
import frc.robot.commands.IntakeCmd;
import frc.robot.commands.IntakeCmd2;
import frc.robot.subsystems.Climb;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Fulcrum;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Launcher;
import frc.robot.subsystems.Leds;
import frc.robot.subsystems.NoteLimeLight;
import frc.utils.Position;
import frc.utils.RobotStatus;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import java.util.List;

/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();
  private final Intake intake = new Intake();

  private final Fulcrum fulcrum = new Fulcrum();
  private final Launcher launcher = new Launcher();
  public static final Feeder feeder = new Feeder();
public static final Leds leds = new Leds();
  private final Climb climb = new Climb();
  private final NoteLimeLight noteLimeLight = new NoteLimeLight();
  
  // The driver's controller
  CommandXboxController m_driverController = new CommandXboxController(OIConstants.kDriverControllerPort);
  CommandXboxController operatorController = new CommandXboxController(OIConstants.kOperatorControllerPort);

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    // Configure the button bindings
    configureButtonBindings();

    // Configure default commands
    m_robotDrive.setDefaultCommand(
        // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
        new RunCommand(
            () -> m_robotDrive.drive(
                -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband)* DriveConstants.kMaxSpeedMetersPerSecond,
                -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband)* DriveConstants.kMaxSpeedMetersPerSecond,
                -MathUtil.applyDeadband((m_driverController.getRightTriggerAxis()
                    - m_driverController.getLeftTriggerAxis()), OIConstants.kDriveDeadband)* DriveConstants.kMaxAngularSpeed,
                true),
            m_robotDrive));

//  fulcrum.setDefaultCommand(
//         new RunCommand(
//             () -> fulcrum.manualFulcrum(
//                 -MathUtil.applyDeadband(operatorController.getLeftY(), OIConstants.kDriveDeadband)),
//             fulcrum));


//  fulcrum.setDefaultCommand(new RunCommand(() -> fulcrum.manualFulcrum(-MathUtil.applyDeadband(operatorController.getLeftY(), OIConstants.kDriveDeadband)),fulcrum));
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be
   * created by
   * instantiating a {@link edu.wpi.first.wpilibj.GenericHID} or one of its
   * subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then calling
   * passing it to a
   * {@link JoystickButton}.
   */
  private void configureButtonBindings() {
    m_driverController.a().whileTrue(
        new RunCommand(
            () -> m_robotDrive.drive(
                -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband)* DriveConstants.kMaxSpeedMetersPerSecond,
                -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband)* DriveConstants.kMaxSpeedMetersPerSecond,
                -MathUtil.applyDeadband((m_driverController.getRightTriggerAxis()
                    - m_driverController.getLeftTriggerAxis()), OIConstants.kDriveDeadband)* DriveConstants.kMaxAngularSpeed,
                true),
            m_robotDrive));
    // m_driverController.a().onTrue(new InstantCommand(() -> leds.setRobotStatus(RobotStatus.ROBOT_CENTRIC), leds));
    // m_driverController.a().onFalse(new InstantCommand(() -> leds.setRobotStatus(leds.getPrevRobotStatus()), leds));

    m_driverController.start().onTrue(new InstantCommand(() -> m_robotDrive.zeroHeading()));
    //m_driverController.back().onTrue(new InstantCommand(() -> m_robotDrive.restOdomWithCamData()));
    m_driverController.leftBumper().whileTrue(
        new RunCommand(
            () -> climb.manualAll(-MathUtil.applyDeadband(m_driverController.getRightY(), OIConstants.kDriveDeadband),
                -MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband)),
            climb));
    // m_driverController.leftBumper().onTrue(new InstantCommand(() -> leds.setRobotStatus(RobotStatus.CLIMB), leds));
    // m_driverController.leftBumper()
        // .onFalse(new InstantCommand(() -> leds.setRobotStatus(leds.getPrevRobotStatus()), leds));

    m_driverController.x().whileTrue(
        new DriveToNote(m_robotDrive, noteLimeLight).raceWith(new IntakeCmd(intake, feeder))
    );
    
    m_driverController.povUp().onTrue(new InstantCommand(() -> fulcrum.trimUp(), fulcrum));
    m_driverController.povDown().onTrue(new InstantCommand(() -> fulcrum.trimDown(), fulcrum));
    m_driverController.povLeft().onTrue(new InstantCommand(() -> fulcrum.resetTrim(), fulcrum));
    // m_driverController.y().whileTrue(new RunCommand(()-> m_robotDrive.AutoAimTriangle(
    //     -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband)* DriveConstants.kMaxSpeedMetersPerSecond, 
    //     -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband)* DriveConstants.kMaxSpeedMetersPerSecond), 
    //     m_robotDrive));
    
    operatorController.a()
        .whileTrue(new FulcrumCmd(Position.INTAKE, fulcrum, false).alongWith(new IntakeCmd2(intake, feeder, fulcrum)).alongWith(new RunCommand(() -> launcher.stopLauncher() , launcher) )).onFalse(new RunCommand(() -> feeder.stopAll(), feeder).alongWith(new RunCommand(() -> intake.intakeStop(), intake)));
    // operatorController.b().onTrue(new ShootCmd(launcher, feeder));
    operatorController.b().onTrue(new RunCommand(() -> launcher.lancherMaxSpeed(), launcher));
    operatorController.x().onTrue(new RunCommand(() -> launcher.stopAll(), launcher))
        .onTrue(new RunCommand(() -> feeder.stopAll(), feeder))
        .onTrue(new RunCommand(() -> intake.intakeStop(), intake));
    operatorController.y().whileTrue(new RunCommand(() -> intake.outtake(), intake)).whileFalse(new RunCommand(()->intake.intakeStop(), intake));
    operatorController.rightBumper().whileTrue(new RunCommand(() -> feeder.feed(), feeder)) .whileFalse (new RunCommand(()-> feeder.stopAll(), feeder));
    operatorController.leftBumper().whileTrue(new RunCommand(() -> feeder.reversefeed(), feeder)) .whileFalse (new RunCommand(()-> feeder.stopAll(), feeder));

    // operatorController.start().whileTrue(new FeedCenterCmd(feeder)).whileFalse (new RunCommand(()-> feeder.stopAll(), feeder));


    operatorController.back().whileTrue(new RunCommand(() -> fulcrum.autoAim(), fulcrum))
        .whileTrue(new RunCommand(() -> launcher.launcherAutoSpeed(), launcher))
        // .onTrue(new InstantCommand(() -> leds.setRobotStatus(RobotStatus.TARGET_LOCK), leds))
        // .onFalse(new InstantCommand(() -> leds.setRobotStatus(leds.getPrevRobotStatus()), leds))
        .onFalse(new RunCommand(() -> launcher.resumeLauncher(), launcher));


    
    fulcrum.setDefaultCommand(new RunCommand(() -> fulcrum.manualFulcrum(-MathUtil.applyDeadband(operatorController.getLeftY(), OIConstants.kDriveDeadband)),fulcrum));



    operatorController.rightTrigger().onTrue(new RunCommand(() -> launcher.lancherBloop(m_robotDrive.getVelocity()), launcher)).onFalse (new RunCommand(()-> launcher.stopAll(), launcher));
    // operatorController.x().onTrue(new InstantCommand(() -> leds.setRobotStatus(RobotStatus.ROBOT_CENTRIC), leds));
    



    // new JoystickButton(operatorController, GamePadButtons.Start)
    // .whileTrue(new InstantCommand(driveTrain::resetAll, driveTrain));
  }
  

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // Create config for trajectory
    TrajectoryConfig config = new TrajectoryConfig(
        AutoConstants.kMaxSpeedMetersPerSecond,
        AutoConstants.kMaxAccelerationMetersPerSecondSquared)
        // Add kinematics to ensure max speed is actually obeyed
        .setKinematics(DriveConstants.kDriveKinematics);

    // An example trajectory to follow. All units in meters.
    Trajectory exampleTrajectory = TrajectoryGenerator.generateTrajectory(
        // Start at the origin facing the +X direction
        new Pose2d(0, 0, new Rotation2d(0)),
        // Pass through these two interior waypoints, making an 's' curve path
        List.of(new Translation2d(1, 1), new Translation2d(2, -1)),
        // End 3 meters straight ahead of where we started, facing forward
        new Pose2d(3, 0, new Rotation2d(0)),
        config);

    var thetaController = new ProfiledPIDController(
        AutoConstants.kPThetaController, 0, 0, AutoConstants.kThetaControllerConstraints);
    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    SwerveControllerCommand swerveControllerCommand = new SwerveControllerCommand(
        exampleTrajectory,
        m_robotDrive::getPose, // Functional interface to feed supplier
        DriveConstants.kDriveKinematics,

        // Position controllers
        new PIDController(AutoConstants.kPXController, 0, 0),
        new PIDController(AutoConstants.kPYController, 0, 0),
        thetaController,
        m_robotDrive::setModuleStates,
        m_robotDrive);

    // Reset odometry to the starting pose of the trajectory.
    m_robotDrive.resetOdometry(exampleTrajectory.getInitialPose());

    // Run path following command, then stop at the end.
    return swerveControllerCommand.andThen(() -> m_robotDrive.drive(0, 0, 0, false));
  }
}
