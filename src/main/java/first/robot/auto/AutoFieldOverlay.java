package first.robot.auto;

import bline.field.FlippingUtil;
import first.robot.auto.AutoContext.Leg;
import first.robot.subsystems.Choreographer;
import first.robot.subsystems.Choreographer.Position;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** AdvantageScope field objects for the route of one autonomous routine. */
final class AutoFieldOverlay {
  private final Choreographer robot;
  private final List<Leg> started = new ArrayList<>();
  private List<Leg> upcoming = List.of();
  private Map<Position, List<Pose2d>> startGoal = Map.of();

  AutoFieldOverlay(Choreographer robot) {
    this.robot = robot;
  }

  void previewRemaining(boolean redAlliance, Leg... legs) {
    upcoming = List.of(legs);
    publish(redAlliance);
  }

  void startAt(boolean redAlliance, Pose2d fieldPose, Position position) {
    startGoal = Map.of(position, List.of(fieldPose));
    publish(redAlliance);
  }

  void follow(boolean redAlliance, Leg leg) {
    started.add(leg);
    upcoming =
        !upcoming.isEmpty() && upcoming.getFirst() == leg
            ? upcoming.subList(1, upcoming.size())
            : List.of();
    publish(redAlliance);
  }

  private void publish(boolean redAlliance) {
    var points = new ArrayList<Translation2d>();
    var goals = new EnumMap<Position, List<Pose2d>>(Position.class);
    startGoal.forEach((position, poses) -> goals.put(position, new ArrayList<>(poses)));
    String warning = "";
    for (var leg : Stream.concat(started.stream(), upcoming.stream()).toList()) {
      var legPoints = leg.path().getTranslations();
      if (!legPoints.isEmpty() && !points.isEmpty()) {
        var start =
            redAlliance
                ? FlippingUtil.flipFieldPosition(legPoints.getFirst())
                : legPoints.getFirst();
        if (points.getLast().getDistance(start) < 1e-9) {
          legPoints = legPoints.subList(1, legPoints.size());
        }
      }
      for (var point : legPoints) {
        points.add(redAlliance ? FlippingUtil.flipFieldPosition(point) : point);
      }
      try {
        WaypointGoal.fieldPoses(leg.path(), redAlliance, leg.goals().toArray(WaypointGoal[]::new))
            .forEach(
                (position, poses) ->
                    goals.computeIfAbsent(position, ignored -> new ArrayList<>()).addAll(poses));
      } catch (IllegalArgumentException error) {
        warning = error.getMessage();
      }
    }
    recordPath(points.toArray(Translation2d[]::new));
    recordMechanismGoals(robot, goals);
    Logger.recordOutput("Auto/MechanismGoals/Warning", warning);
  }

  private static void recordPath(Translation2d[] points) {
    Logger.recordOutput("Auto/Path", points);
    Logger.recordOutput("Auto/Waypoints", waypointArrows(points));
  }

  static void clear(Choreographer robot) {
    recordPath(new Translation2d[0]);
    recordMechanismGoals(robot, Map.of());
    Logger.recordOutput("Auto/MechanismGoals/Warning", "");
  }

  private static void recordMechanismGoals(Choreographer robot, Map<Position, List<Pose2d>> goals) {
    // AdvantageScope applies one set of robot-relative components to every pose in a ghost source.
    for (var position : Position.values()) {
      String key = "Auto/MechanismGoals/" + position.name();
      Logger.recordOutput(
          key + "/RobotPoses", goals.getOrDefault(position, List.of()).toArray(Pose2d[]::new));
      Logger.recordOutput(key + "/ComponentPoses", robot.goalComponentPoses(position));
    }
  }

  private static Pose2d[] waypointArrows(Translation2d[] points) {
    var arrows = new Pose2d[points.length];
    var direction = Rotation2d.ZERO;
    // Use the outgoing leg at each point, and the last travel direction at the endpoint.
    for (int i = 0; i < points.length; i++) {
      if (i + 1 < points.length) {
        direction = points[i + 1].minus(points[i]).getAngle().orElse(direction);
      }
      arrows[i] = new Pose2d(points[i], direction);
    }
    return arrows;
  }
}
