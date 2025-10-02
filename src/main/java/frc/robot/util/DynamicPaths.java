// src/main/java/frc/robot/util/DynamicPaths.java
package frc.robot.util;

import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;

public final class DynamicPaths {

  // Tune for your robot
  public static final PathConstraints kDefaultConstraints =
      new PathConstraints(
          /* maxVel m/s   */ 3.0,
          /* maxAccel     */ 2.5,
          /* maxAngVel    */ 2 * Math.PI,
          /* maxAngAccel  */ 4 * Math.PI);

  /** Build a path from current -> target. Pose rotations must be the **direction of travel**. */
  public static PathPlannerPath pathCurrentToTarget(
      Pose2d currentTravelDirPose, // rotation = direction of travel at start
      Pose2d targetTravelDirPose, // rotation = direction of travel at end
      double endVelMps, // desired end speed
      Rotation2d endHolonomicRot, // holonomic facing at the end
      PathConstraints constraints) {
    // Waypoints from poses (pose rotation = travel heading, not holonomic)
    List<com.pathplanner.lib.path.Waypoint> waypoints =
        PathPlannerPath.waypointsFromPoses(currentTravelDirPose, targetTravelDirPose);

    // For on-the-fly paths, IdealStartingState can be null; the follower uses measured start
    IdealStartingState idealStart = null;

    GoalEndState goalEnd = new GoalEndState(endVelMps, endHolonomicRot);

    PathPlannerPath path = new PathPlannerPath(waypoints, constraints, idealStart, goalEnd);
    path.preventFlipping = false; // set true if your coords are already alliance-correct
    return path;
  }
  /** Build a path from current -> target. Pose rotations must be the **direction of travel**. */
  public static PathPlannerPath pathCurrentToTarget(
      Pose2d currentTravelDirPose, // rotation = direction of travel at start
      Pose2d targetTravelDirPose, // rotation = direction of travel at end
      double startVel, // desired end speed
      double endVelMps, // desired end speed
      Rotation2d endHolonomicRot, // holonomic facing at the end
      PathConstraints constraints) {
    // Waypoints from poses (pose rotation = travel heading, not holonomic)
    List<com.pathplanner.lib.path.Waypoint> waypoints =
        PathPlannerPath.waypointsFromPoses(currentTravelDirPose, targetTravelDirPose);

    // For on-the-fly paths, IdealStartingState can be null; the follower uses measured start
    IdealStartingState idealStart =
        new IdealStartingState(startVel, currentTravelDirPose.getRotation());

    GoalEndState goalEnd = new GoalEndState(endVelMps, endHolonomicRot);

    PathPlannerPath path = new PathPlannerPath(waypoints, constraints, idealStart, goalEnd);
    path.preventFlipping = false; // set true if your coords are already alliance-correct
    return path;
  }
}
