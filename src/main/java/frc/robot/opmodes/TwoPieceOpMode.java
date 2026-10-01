// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.opmodes;

import static org.wpilib.units.Units.Seconds;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.robot.Robot;
import frc.robot.commands.FollowTrajectory;
import frc.robot.generated.ChoreoTraj;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Two-piece auto as a coroutine: score the preload, drive to a second piece with the intake down,
 * drive back, score it. {@code await} waits for a step to finish; {@code fork} starts a hold and
 * moves on. Forking a hold on the arm and flywheel replaces the one already holding them.
 *
 * <p>Paths: {@code ScoreToPickup} (with an {@code intake} event marker) and {@code PickupToScore},
 * drawn in Choreo. Their field spots are placeholders until the real game.
 */
@Autonomous(name = "Two Piece")
public class TwoPieceOpMode extends PeriodicOpMode {
  private final Command routine;

  public TwoPieceOpMode(Robot robot) {
    var toPickup = FollowTrajectory.load(ChoreoTraj.ScoreToPickup.name());
    var toScore = FollowTrajectory.load(ChoreoTraj.PickupToScore.name());
    routine =
        toPickup.isPresent() && toScore.isPresent()
            ? routine(robot, toPickup.get(), toScore.get())
            : null;
  }

  private static Command routine(
      Robot robot, Trajectory<SwerveSample> toPickup, Trajectory<SwerveSample> toScore) {
    return Command.noRequirements(
            coroutine -> {
              coroutine.await(FollowTrajectory.resetToStart(robot.drivetrain, toPickup));

              // 1. Score the preloaded piece.
              scorePiece(coroutine, robot);

              // 2. Drive to the next piece: stowed at first, intake down from the marker on.
              Command driveToPickup = FollowTrajectory.follow(robot.drivetrain, toPickup);
              coroutine.fork(driveToPickup, robot.stow());
              coroutine.wait(Seconds.of(FollowTrajectory.eventTime(toPickup, "intake")));
              coroutine.fork(robot.intake());
              coroutine.await(driveToPickup);
              coroutine.wait(Seconds.of(0.5)); // TODO: wait on a game-piece sensor instead

              // 3. Drive back and score it.
              coroutine.fork(robot.stow());
              coroutine.await(FollowTrajectory.follow(robot.drivetrain, toScore));
              scorePiece(coroutine, robot);
            })
        .named("Two Piece");
  }

  /** Arm up and flywheel on, wait until both are ready (2 s seatbelt), then allow for the shot. */
  private static void scorePiece(Coroutine coroutine, Robot robot) {
    coroutine.fork(robot.score());
    // Let the hold send its setpoint first: until it does, atPosition() checks the previous pose.
    coroutine.yield();
    coroutine.waitUntil(() -> robot.arm.atPosition() && robot.flywheel.atSpeed(), Seconds.of(2.0));
    coroutine.wait(Seconds.of(0.5)); // TODO: run the feeder here once the robot has one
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
