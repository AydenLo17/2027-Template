// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.opmodes.auto;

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
 * Two-piece auto: score the preload, drive to a second piece with the intake down, drive back,
 * score it. The whole routine is one coroutine - read it top to bottom like a script.
 *
 * <p>How to read the coroutine calls:
 *
 * <ul>
 *   <li>{@code await(cmd)} - run {@code cmd} and stop here until it finishes.
 *   <li>{@code fork(cmd)} - start {@code cmd} and keep going right away. Use it for holds (arm,
 *       flywheel) and for anything that should run while the next lines do.
 *   <li>{@code wait(time)} - pause this script; forked commands keep running.
 *   <li>{@code waitUntil(condition, timeout)} - pause until the condition is true, or give up after
 *       the timeout so a stuck mechanism can't eat the whole auto.
 *   <li>{@code yield()} - pause for exactly one robot loop.
 * </ul>
 *
 * <p>Traps: never {@code await} a hold - holds never finish, so the script stops there forever.
 * Forking a new hold on the same mechanisms replaces the old one; everything forked is canceled
 * when the routine ends.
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
              // Tell odometry we start where the first path starts. Finishes instantly.
              coroutine.await(FollowTrajectory.resetToStart(robot.drivetrain, toPickup));

              // 1. Score the preloaded piece.
              scorePiece(coroutine, robot);

              // 2. Drive to the next piece: stowed at first, intake down from the marker on.
              Command driveToPickup = FollowTrajectory.follow(robot.drivetrain, toPickup);
              // Start driving AND stow the arm; both keep running while the next lines do.
              coroutine.fork(driveToPickup, robot.stow());
              // Sleep until the "intake" marker's time on the path (we're still driving).
              coroutine.wait(Seconds.of(FollowTrajectory.eventTime(toPickup, "intake")));
              // Drop the intake. Same arm + flywheel as stow(), so this replaces the stow hold.
              coroutine.fork(robot.intake());
              // Now wait for the drive we forked above to reach the end of the path.
              coroutine.await(driveToPickup);
              coroutine.wait(Seconds.of(0.5)); // TODO: wait on a game-piece sensor instead

              // 3. Drive back and score it.
              coroutine.fork(robot.stow()); // replaces the intake hold
              // Drive and stop here until we're back at the scoring spot.
              coroutine.await(FollowTrajectory.follow(robot.drivetrain, toScore));
              scorePiece(coroutine, robot);
            })
        .named("Two Piece");
  }

  /**
   * Arm up and flywheel on, wait until both are ready (2 s seatbelt), then allow for the shot. A
   * plain method, not a command: it runs inside the caller's coroutine, so its waits pause the
   * whole routine.
   */
  private static void scorePiece(Coroutine coroutine, Robot robot) {
    // A hold: fork it (never await - it never finishes). It holds until the next fork replaces it.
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
