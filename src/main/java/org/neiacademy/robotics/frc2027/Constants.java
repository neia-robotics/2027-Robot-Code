package org.neiacademy.robotics.frc2027;

import lombok.Setter;
import org.littletonrobotics.junction.AutoLogOutput;
import org.neiacademy.robotics.frc2027.util.LoggedTunableNumber;
import org.wpilib.framework.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on Systemcore. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  @AutoLogOutput @Setter public static boolean tuningMode = true;

  public static final boolean disableHAL = false;

  public static final double loopTime = 0.02;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static class Drive {
    // Placeholder gains from the AdvantageKit TalonFX swerve template; tune for the 2027 robot.
    public static final LoggedTunableNumber STEER_kP =
        new LoggedTunableNumber("PID/Drive/Steer/kP", 100);
    public static final LoggedTunableNumber STEER_kI =
        new LoggedTunableNumber("PID/Drive/Steer/kI", 0);
    public static final LoggedTunableNumber STEER_kD =
        new LoggedTunableNumber("PID/Drive/Steer/kD", 0.5);
    public static final LoggedTunableNumber STEER_kS =
        new LoggedTunableNumber("PID/Drive/Steer/kS", 0.1);
    public static final LoggedTunableNumber STEER_kV =
        new LoggedTunableNumber("PID/Drive/Steer/kV", 1.91);
    public static final LoggedTunableNumber STEER_kA =
        new LoggedTunableNumber("PID/Drive/Steer/kA", 0);

    public static final LoggedTunableNumber DRIVE_kP =
        new LoggedTunableNumber("PID/Drive/Propulsion/kP", 0.2);
    public static final LoggedTunableNumber DRIVE_kI =
        new LoggedTunableNumber("PID/Drive/Propulsion/kI", 0);
    public static final LoggedTunableNumber DRIVE_kD =
        new LoggedTunableNumber("PID/Drive/Propulsion/kD", 0);
    public static final LoggedTunableNumber DRIVE_kS =
        new LoggedTunableNumber("PID/Drive/Propulsion/kS", 0);
    public static final LoggedTunableNumber DRIVE_kV =
        new LoggedTunableNumber("PID/Drive/Propulsion/kV", 0.124);
    public static final LoggedTunableNumber DRIVE_kA =
        new LoggedTunableNumber("PID/Drive/Propulsion/kA", 0);
  }
}
