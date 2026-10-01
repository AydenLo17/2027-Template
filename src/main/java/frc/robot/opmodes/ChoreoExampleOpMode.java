// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.opmodes;

import frc.robot.Robot;
import frc.robot.commands.FollowTrajectory;
import frc.robot.generated.ChoreoTraj;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Drives the Choreo trajectory {@code deploy/choreo/Example.traj}, written as a coroutine: each
 * {@code await} finishes before the next line runs.
 *
 * <p>TODO: draw "Example" in Choreo with the real robot's config. Until it exists this OpMode
 * reports the missing file on the driver station and does nothing.
 */
@Autonomous(name = "Choreo Example")
public class ChoreoExampleOpMode extends PeriodicOpMode {
  private final Command routine;

  public ChoreoExampleOpMode(Robot robot) {
    routine =
        FollowTrajectory.load(ChoreoTraj.Example.name())
            .map(
                path ->
                    Command.noRequirements(
                            coroutine -> {
                              coroutine.await(
                                  FollowTrajectory.resetToStart(robot.drivetrain, path));
                              coroutine.await(FollowTrajectory.follow(robot.drivetrain, path));
                            })
                        .named("Choreo Example"))
            .orElse(null);
  }

  @Override
  public void start() {
    if (routine != null) {
      Scheduler.getDefault().schedule(routine);
    }
  }

  @Override
  public void end() {
    if (routine != null) {
      Scheduler.getDefault().cancel(routine);
    }
  }
}
