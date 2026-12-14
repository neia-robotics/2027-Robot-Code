// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package org.neiacademy.robotics.frc2027;

import com.pathplanner.lib.auto.AutoBuilder;
import org.neiacademy.robotics.frc2027.commands.DriveCommands;
import org.neiacademy.robotics.frc2027.generated.TunerConstants;
import org.neiacademy.robotics.frc2027.subsystems.drive.Drive;
import org.neiacademy.robotics.frc2027.subsystems.drive.GyroIO;
import org.neiacademy.robotics.frc2027.subsystems.drive.GyroIOPigeon2;
import org.neiacademy.robotics.frc2027.subsystems.drive.ModuleIO;
import org.neiacademy.robotics.frc2027.subsystems.drive.ModuleIOSim;
import org.neiacademy.robotics.frc2027.subsystems.drive.ModuleIOTalonFX;
import org.neiacademy.robotics.frc2027.util.OpModeChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.util.Alert;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;

  // Alerts
  private final Alert driverDisconnected =
      new Alert(
          "DriverDisconnected", "Driver controller disconnected (port 0).", Alert.Level.MEDIUM);
  private final Alert operatorDisconnected =
      new Alert(
          "OperatorDisconnected", "Operator controller disconnected (port 1).", Alert.Level.MEDIUM);
  private final Alert noAutoAlert =
      new Alert("NoAutoSelected", "Select an auto routine!!!", Alert.Level.HIGH);

  private final Command noAuto = Commands.none();

  // Controllers
  private final CommandGamepad driverCon = new CommandGamepad(0);
  private final CommandGamepad operatorCon = new CommandGamepad(1);

  // Autonomous chooser (published as Driver Station OpModes)
  private final OpModeChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    // Set up auto routines
    autoChooser = new OpModeChooser<>(RobotMode.AUTONOMOUS, AutoBuilder.buildAutoChooser());
    autoChooser.addDefault("No Auto!", noAuto);

    // Set up SysId routines
    autoChooser.add(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.add(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.add(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE));

    // Configure the button bindings
    configureButtonBindings();
  }

  private void configureButtonBindings() {
    // Disable Gamepad's built-in per-axis deadbands (0.1 by default) so DriveCommands
    // can apply a radial deadband to the left stick without double-deadbanding.
    driverCon.getGamepad().setLeftXDeadband(0.0);
    driverCon.getGamepad().setLeftYDeadband(0.0);
    driverCon.getGamepad().setRightXDeadband(0.0);
    driverCon.getGamepad().setRightYDeadband(0.0);

    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -driverCon.getLeftY(),
            () -> -driverCon.getLeftX(),
            () -> -driverCon.getRightX()));

    // Switch to X pattern while the left face button is held
    driverCon.faceLeft().whileTrue(Commands.run(drive::stopWithX, drive));

    // Lock to 0° while the down face button is held
    driverCon
        .faceDown()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -driverCon.getLeftY(),
                () -> -driverCon.getLeftX(),
                () -> Rotation2d.ZERO));

    // Reset gyro to 0° when D-pad down is pressed
    driverCon
        .dpadDown()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO)),
                    drive)
                .ignoringDisable(true));

    // Operator bindings go here
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

  public void updateAlerts() {
    // Controller disconnected alerts
    driverDisconnected.set(!driverCon.getGamepad().isConnected());
    operatorDisconnected.set(!operatorCon.getGamepad().isConnected());

    // Auto alert
    noAutoAlert.set(
        RobotState.isAutonomous() && RobotState.isDisabled() && autoChooser.get() == noAuto);
  }
}
