// src/main/java/frc/robot/auto/GoViaFluidTank.java
package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ProxyCommand;
import frc.robot.subsystems.drive.Drive; // your tank/differential drive subsystem
import frc.robot.util.DynamicPaths; // the helper we created (2025.2.6 style)

public class FluidJoinedPath extends ProxyCommand {
  /**
   * @param drive your tank drive subsystem (must expose getPose())
   * @param midTravelDir pose at the mid point; ROTATION = **direction of travel** there
   * @param endTravelDir pose at the end point; ROTATION = **direction of travel** there
   * @param junctionSpeedMps carried through the join (A end == B start), e.g. 1.5
   * @param constraints path constraints (e.g., new PathConstraints(3.0, 2.5, 2*Math.PI, 4*Math.PI))
   */
  public FluidJoinedPath(
      Drive drive,
      Pose2d midTravelDir,
      Pose2d endTravelDir,
      double junctionSpeedMps,
      PathConstraints constraints) {
    super(
        () -> {
          // Current pose → convert to a pose whose rotation = travel heading toward the mid point
          Pose2d curr = drive.getPose();
          Pose2d currAsTravel =
              new Pose2d(
                  curr.getTranslation(),
                  headingToward(curr.getTranslation(), midTravelDir.getTranslation()));

          // Build two runtime paths and make them velocity-compatible at the junction
          PathPlannerPath pathA =
              DynamicPaths.pathCurrentToTarget(
                  currAsTravel,
                  midTravelDir,
                  /* endVel */ junctionSpeedMps,
                  /* end heading (diff drive) */ midTravelDir.getRotation(),
                  constraints);

          PathPlannerPath pathB =
              DynamicPaths.pathCurrentToTarget(
                  midTravelDir,
                  endTravelDir,
                  /* startVel */ junctionSpeedMps,
                  /* endVel */ 0.0, // stop at the final goal; raise if you’ll chain more
                  /* end heading */ endTravelDir.getRotation(),
                  constraints);

          // Follow as a single continuous motion profile (no stop at the junction)
          return Commands.sequence(AutoBuilder.followPath(pathA), AutoBuilder.followPath(pathB));
        });
  }

  /** Heading from point a to b (used to set travel direction in poses). */
  private static Rotation2d headingToward(Translation2d a, Translation2d b) {
    Translation2d d = b.minus(a);
    return new Rotation2d(Math.atan2(d.getY(), d.getX()));
  }
}
