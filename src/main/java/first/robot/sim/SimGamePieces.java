package first.robot.sim;

import first.robot.auto.ChargedUpField;
import first.robot.subsystems.Choreographer.Position;
import first.robot.subsystems.arm.ArmConstants;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.vision.VisionConstants;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.system.Timer;

/**
 * Simulation-only 2023 game pieces: the eight staged pieces and the robot's preload. The claw picks
 * up a staged piece when it is low, close to the piece, and intaking, and releases the held piece
 * after ejecting briefly. Used only by {@code ClawIOSim} to load the rollers, so the real
 * current-based detection can be exercised. This is a geometric approximation, not physics.
 */
public final class SimGamePieces {
  public enum PieceType {
    CUBE,
    CONE
  }

  public static final PieceType DEFAULT_PRELOAD = PieceType.CUBE;
  public static final List<PieceType> DEFAULT_STAGED =
      List.of(PieceType.CUBE, PieceType.CONE, PieceType.CUBE, PieceType.CONE);

  // AdvantageScope's cube model is centered and its cone model originates at the base.
  private static final double CUBE_HALF_HEIGHT_METERS = 0.12065;
  // Horizontal distance from the claw center to the front rollers at the CAD intake pose.
  private static final double CONE_FORWARD_AT_INTAKE_METERS = 0.15;

  private record StagedPiece(Translation2d position, PieceType type) {
    Pose3d pose() {
      return new Pose3d(
          position.getX(),
          position.getY(),
          type == PieceType.CUBE ? CUBE_HALF_HEIGHT_METERS : 0.0,
          new Rotation3d());
    }
  }

  private static final double PICKUP_RADIUS = 0.15; // Claw center to piece, horizontally
  private static final double PICKUP_MAX_CLAW_HEIGHT = 0.35;
  private static final double RELEASE_SECONDS = 0.15;

  private static final Translation3d ELEVATOR_AXIS =
      new Translation3d(
          Math.cos(ElevatorConstants.TILT_RAD), 0.0, Math.sin(ElevatorConstants.TILT_RAD));

  // An upright cone sits on the floor at intake. Attach that pose to the moving claw.
  private static final Transform3d HELD_CONE_OFFSET = heldConeOffset();

  private final Supplier<Pose2d> robotPose;
  private final DoubleSupplier elevatorMeters;
  private final DoubleSupplier armRad;
  private final List<StagedPiece> staged = new ArrayList<>();
  private PieceType held;
  private double ejectingSince = Double.NaN;
  private int released;

  /**
   * @param robotPose the simulated ground-truth pose, not the estimated one
   */
  public SimGamePieces(
      Supplier<Pose2d> robotPose, DoubleSupplier elevatorMeters, DoubleSupplier armRad) {
    this.robotPose = robotPose;
    this.elevatorMeters = elevatorMeters;
    this.armRad = armRad;
    reset();
  }

  /** Restores all eight staged pieces and a preload in the claw. */
  public void reset() {
    reset(DEFAULT_PRELOAD, DEFAULT_STAGED);
  }

  /** Restores the preload and the selected piece types, mirrored onto both sides of the field. */
  public void reset(PieceType preload, List<PieceType> stagedTypes) {
    if (stagedTypes.size() != ChargedUpField.STAGED_PIECE_COUNT) {
      throw new IllegalArgumentException("Choose one type per staged piece position");
    }
    staged.clear();
    double fieldLength = VisionConstants.aprilTagLayout.getFieldLength();
    for (int piece = 1; piece <= ChargedUpField.STAGED_PIECE_COUNT; piece++) {
      double x = ChargedUpField.STAGED_PIECE_X;
      double y = ChargedUpField.stagedPieceY(piece);
      PieceType type = stagedTypes.get(piece - 1);
      staged.add(new StagedPiece(new Translation2d(x, y), type));
      staged.add(new StagedPiece(new Translation2d(fieldLength - x, y), type));
    }
    held = preload;
    ejectingSince = Double.NaN;
    released = 0;
  }

  /** Removes the staged piece nearest a field position, for testing a missed pickup. */
  public void removeStagedNear(double x, double y) {
    var target = new Translation2d(x, y);
    staged.stream()
        .min(Comparator.comparingDouble(piece -> piece.position().getDistance(target)))
        .ifPresent(staged::remove);
  }

  /** Removes the staged pieces, for testing a missed pickup. */
  public void clearStaged() {
    staged.clear();
  }

  /** Pieces released from the claw since the last reset. */
  public int releasedCount() {
    return released;
  }

  /**
   * Advances the model one loop.
   *
   * @param rollerVolts the voltage applied to the claw rollers; positive intakes
   * @return whether a piece is in the claw
   */
  public boolean update(double rollerVolts) {
    var claw = clawPose();
    if (held == null && rollerVolts > 1.0 && claw.getZ() < PICKUP_MAX_CLAW_HEIGHT) {
      var clawXY = claw.getTranslation().toTranslation2d();
      for (int i = 0; i < staged.size(); i++) {
        if (staged.get(i).position().getDistance(clawXY) < PICKUP_RADIUS) {
          held = staged.remove(i).type();
          break;
        }
      }
    }
    if (held != null && rollerVolts < -1.0) {
      double now = Timer.getTimestamp();
      if (Double.isNaN(ejectingSince)) {
        ejectingSince = now;
      } else if (now - ejectingSince >= RELEASE_SECONDS) {
        held = null;
        released++;
        ejectingSince = Double.NaN;
      }
    } else {
      ejectingSince = Double.NaN;
    }

    Logger.recordOutput("SimField/Cubes", piecePoses(PieceType.CUBE, claw));
    Logger.recordOutput("SimField/Cones", piecePoses(PieceType.CONE, claw));
    Logger.recordOutput("SimField/ReleasedPieces", released);
    return held != null;
  }

  private Pose3d[] piecePoses(PieceType type, Pose3d claw) {
    var poses = new ArrayList<Pose3d>();
    for (var piece : staged) {
      if (piece.type() == type) {
        poses.add(piece.pose());
      }
    }
    if (held == type) {
      poses.add(type == PieceType.CONE ? claw.transformBy(HELD_CONE_OFFSET) : claw);
    }
    return poses.toArray(Pose3d[]::new);
  }

  /** Claw center and rotation in field coordinates, from the measured joints and robot pose. */
  private Pose3d clawPose() {
    var claw = robotRelativeClawPose(elevatorMeters.getAsDouble(), armRad.getAsDouble());
    return new Pose3d(robotPose.get())
        .transformBy(new Transform3d(claw.getTranslation(), claw.getRotation()));
  }

  private static Pose3d robotRelativeClawPose(double elevator, double arm) {
    var center =
        ArmConstants.PIVOT_AT_ZERO_TRAVEL
            .plus(ELEVATOR_AXIS.times(elevator))
            .plus(
                new Translation3d(
                    ArmConstants.PIVOT_TO_CLAW_METERS * Math.cos(arm),
                    0.0,
                    ArmConstants.PIVOT_TO_CLAW_METERS * Math.sin(arm)));
    return new Pose3d(center, new Rotation3d(0.0, -arm, 0.0));
  }

  private static Transform3d heldConeOffset() {
    var intake = Position.INTAKE;
    var claw =
        robotRelativeClawPose(
            intake.defaultElevatorMeters, Math.toRadians(intake.defaultArmDegrees));
    var cone = new Pose3d(claw.getX() + CONE_FORWARD_AT_INTAKE_METERS, 0.0, 0.0, new Rotation3d());
    return new Transform3d(claw, cone);
  }
}
