package first.robot.auto;

import bline.field.FlippingUtil;
import bline.path.Path;
import bline.path.Path.Waypoint;
import first.robot.subsystems.Choreographer.Position;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;

/**
 * A mechanism position to preview at an authored BLine waypoint. Indices are zero-based and count
 * only waypoints, which have both a translation and a robot heading.
 */
public record WaypointGoal(int waypointIndex, Position position) {
  private static final int LAST = -1;

  public WaypointGoal {
    if (waypointIndex < LAST) {
      throw new IllegalArgumentException("Invalid waypoint index " + waypointIndex);
    }
    Objects.requireNonNull(position);
  }

  /** Preview the goal at the final authored waypoint. */
  public static WaypointGoal end(Position position) {
    return new WaypointGoal(LAST, position);
  }

  static Map<Position, List<Pose2d>> fieldPoses(
      Path path, boolean redAlliance, WaypointGoal... goals) {
    if (goals.length == 0) {
      return Map.of();
    }
    var waypoints =
        path.getPathElements().stream()
            .filter(Waypoint.class::isInstance)
            .map(Waypoint.class::cast)
            .toList();
    var poses = new EnumMap<Position, List<Pose2d>>(Position.class);
    for (var goal : goals) {
      int index = goal.waypointIndex() == LAST ? waypoints.size() - 1 : goal.waypointIndex();
      if (index < 0 || index >= waypoints.size()) {
        throw new IllegalArgumentException("Waypoint goal is outside path: " + goal);
      }
      Waypoint waypoint = waypoints.get(index);
      Pose2d pose =
          new Pose2d(
              waypoint.translationTarget().translation(), waypoint.rotationTarget().rotation());
      poses
          .computeIfAbsent(goal.position(), position -> new ArrayList<>())
          .add(redAlliance ? FlippingUtil.flipFieldPose(pose) : pose);
    }
    return poses;
  }
}
