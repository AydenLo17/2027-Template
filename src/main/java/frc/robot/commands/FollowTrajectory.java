// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.Robot;
import frc.robot.subsystems.DriveMechanism;
import frc.robot.utils.AllianceFlip;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

/**
 * Follows a Choreo trajectory: the trajectory's velocity and per-wheel forces are the feedforward,
 * and X/Y/heading PID pulls the robot back onto the sampled pose.
 *
 * <p>Uses ChoreoLib only to load and sample trajectories. Its {@code AutoFactory} is built on
 * Commands v2, so the command itself is written here in Commands v3.
 *
 * <p>Trajectories live in {@code src/main/deploy/choreo/<name>.traj}. Draw them blue-origin in
 * Choreo; they are flipped for red here, through {@link AllianceFlip}.
 */
public final class FollowTrajectory {
  private FollowTrajectory() {}

  /**
   * Loads {@code deploy/choreo/<name>.traj}. Empty (and an error on the driver station) if the file
   * is missing, unreadable, or not a swerve trajectory.
   */
  public static Optional<Trajectory<SwerveSample>> load(String name) {
    Optional<Trajectory<SwerveSample>> trajectory = Choreo.loadTrajectory(name);
    if (trajectory.isEmpty() || trajectory.get().getInitialSample(false).isEmpty()) {
      DriverStationErrors.reportError("No usable Choreo trajectory \"" + name + "\"", false);
      return Optional.empty();
    }
    return trajectory;
  }

  /**
   * Drives the trajectory, then idles the drivetrain. Finishes when the trajectory's time runs out,
   * so it is safe to {@code await} or put in a sequence.
   */
  public static Command follow(DriveMechanism drivetrain, Trajectory<SwerveSample> trajectory) {
    SwerveRequest.ApplyFieldVelocity request =
        new SwerveRequest.ApplyFieldVelocity()
            .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance)
            .withDriveRequestType(DriveRequestType.Velocity);

    return drivetrain
        .run(
            coroutine -> {
              // Trims drift back onto the path; the feedforward does the real work. TODO: tune.
              var xController = new PIDController(3.0, 0.0, 0.0, Robot.PERIOD_SECONDS);
              var yController = new PIDController(3.0, 0.0, 0.0, Robot.PERIOD_SECONDS);
              var headingController = new PIDController(4.0, 0.0, 0.0, Robot.PERIOD_SECONDS);
              headingController.enableContinuousInput(-Math.PI, Math.PI);

              // Decided once at the start: the alliance is not known when an OpMode is built.
              boolean flip = AllianceFlip.shouldFlip();
              double startTime = Timer.getTimestamp();

              while (true) {
                double t = Timer.getTimestamp() - startTime;
                SwerveSample sample = trajectory.sampleAt(t, false).orElseThrow();
                if (flip) {
                  sample = flip(sample);
                }

                Pose2d pose = drivetrain.getPose();
                double vx = sample.vx + xController.calculate(pose.getX(), sample.x);
                double vy = sample.vy + yController.calculate(pose.getY(), sample.y);
                double omega =
                    sample.omega
                        + headingController.calculate(
                            pose.getRotation().getRadians(), sample.heading);
                drivetrain.setControl(
                    request
                        .withVelocity(new ChassisVelocities(vx, vy, omega))
                        .withWheelForceFeedforwardsX(sample.moduleForcesX())
                        .withWheelForceFeedforwardsY(sample.moduleForcesY()));

                // Setpoint next to Drivetrain/EstimatedPose: tune the PID by replaying a run.
                Logger.recordOutput("Trajectory/Name", trajectory.name());
                Logger.recordOutput("Trajectory/SetpointPose", sample.getPose());
                Logger.recordOutput(
                    "Trajectory/ErrorMeters",
                    pose.getTranslation().getDistance(sample.getPose().getTranslation()));

                if (t >= trajectory.getTotalTime()) {
                  break;
                }
                coroutine.yield();
              }
              drivetrain.setControl(new SwerveRequest.Idle());
            })
        .whenCanceled(() -> drivetrain.setControl(new SwerveRequest.Idle()))
        .named("Follow " + trajectory.name());
  }

  /**
   * Seconds into the path of its first Choreo event marker called {@code name}. A missing marker is
   * reported on the driver station and reads as 0, so the routine still runs.
   */
  public static double eventTime(Trajectory<SwerveSample> trajectory, String name) {
    var events = trajectory.getEvents(name);
    if (events.isEmpty()) {
      DriverStationErrors.reportError(
          "Choreo path \"" + trajectory.name() + "\" has no \"" + name + "\" event marker", false);
      return 0.0;
    }
    return events.stream().mapToDouble(e -> e.timestamp).min().getAsDouble();
  }

  /**
   * Snaps the pose estimate to the trajectory's first pose, flipped for our alliance. Use it at the
   * start of an auto, before the first {@link #follow}. Vision is the better reset when tags are
   * visible.
   */
  public static Command resetToStart(
      DriveMechanism drivetrain, Trajectory<SwerveSample> trajectory) {
    return drivetrain
        .run(
            coroutine -> {
              Pose2d start = trajectory.getInitialPose(false).orElseThrow();
              drivetrain.resetPose(AllianceFlip.apply(start));
            })
        .named("Reset to " + trajectory.name());
  }

  /** The same sample on the red side: rotated about the field center, like {@link AllianceFlip}. */
  private static SwerveSample flip(SwerveSample s) {
    Translation2d position = AllianceFlip.flip(new Translation2d(s.x, s.y));
    double[] fx = s.moduleForcesX().clone();
    double[] fy = s.moduleForcesY().clone();
    for (int i = 0; i < fx.length; i++) {
      fx[i] = -fx[i];
      fy[i] = -fy[i];
    }
    return new SwerveSample(
        s.t,
        position.getX(),
        position.getY(),
        AllianceFlip.flipHeading(s.heading),
        -s.vx,
        -s.vy,
        s.omega,
        -s.ax,
        -s.ay,
        s.alpha,
        fx,
        fy);
  }
}
