// Copyright (c) 2026 FRC Team 4533 (Phoenix)
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.WritableTrigger;
import frc.lib.monitor.MonitorRegistry;
import frc.robot.subsystems.climber.Climber;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.arm.Arm;
import frc.robot.subsystems.intake.spinner.Spinner;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.Shooter.ShooterState;
import frc.robot.subsystems.shooter.ShooterConstants;
import java.util.concurrent.CompletableFuture;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * The Superstructure subsystem acts as an orchestrator for the robot's secondary systems.
 *
 * <p>It coordinates the interactions between the Arm, Spinner, Shooter, and Climb subsystems,
 * ensuring that mechanical interlocks are respected (e.g., not deploying the intake while climbing)
 * and running a fixed shooter state when firing.
 */
public class Superstructure extends SubsystemBase {
  private final Climber climb;
  private final Arm arm;
  private final Spinner spinner;
  private final Shooter shooter;
  private final Indexer indexer;

  // Dashboard helpers
  private boolean lastClearFaults = false;
  private final String CLEAR_FAULTS_KEY = "ClearFaults";
  private final BooleanSubscriber clearFaultsSubscriber =
      NetworkTableInstance.getDefault()
          .getTable("SmartDashboard")
          .getBooleanTopic(CLEAR_FAULTS_KEY)
          .subscribe(false);
  private final BooleanPublisher clearFaultsPublisher =
      NetworkTableInstance.getDefault()
          .getTable("SmartDashboard")
          .getBooleanTopic(CLEAR_FAULTS_KEY)
          .publish();

  // System State Variables
  private final WritableTrigger climbMode = new WritableTrigger(false);
  private boolean wantsToFire = false;
  private boolean wasFiring = false;

  /**
   * Constructs the Superstructure.
   *
   * @param drive The drive subsystem.
   * @param climb The climb subsystem.
   * @param arm The arm subsystem.
   * @param spinner The spinner subsystem.
   * @param shooter The shooter subsystem.
   * @param indexer The indexer subsystem.
   */
  public Superstructure(
      Drive drive, Climber climb, Arm arm, Spinner spinner, Shooter shooter, Indexer indexer) {
    this.climb = climb;
    this.arm = arm;
    this.spinner = spinner;
    this.shooter = shooter;
    this.indexer = indexer;
  }

  /**
   * Commands a fixed 2000 RPM, retracted-hood shooter state and runs the firing path whenever firing
   * is requested.
   */
  @Override
  public void periodic() {
    shooter.setShooterState(
        new ShooterState(RPM.of(2000), ShooterConstants.DEFAULT_STATE.hoodAngle()));

    boolean firing = wantsToFire;
    if (firing) {
      shooter.setRunning();
      indexer.setRunning();
      arm.setOscillate(true);
      spinner.setIntake();
    } else {
      shooter.setStop();
      indexer.setStop();
      arm.setOscillate(false);
      if (wasFiring) {
        spinner.setStop();
      }
    }
    wasFiring = firing;

    // Check for sticky fault clear command from dashboard
    boolean currentClearFaults = clearFaultsSubscriber.get();
    if (currentClearFaults && !lastClearFaults) {
      CompletableFuture.runAsync(this::clearFaults)
          .thenRun(() -> clearFaultsPublisher.set(false))
          .exceptionally(
              ex -> {
                DriverStation.reportError("Clear Faults Crashed: " + ex.getMessage(), true);
                clearFaultsPublisher.set(false);
                return null;
              });
    }
    lastClearFaults = currentClearFaults;

    // Logging state to AdvantageKit
    Logger.recordOutput("Superstructure/ClimbMode", climbMode.get());
    Logger.recordOutput("Superstructure/ShooterReady", shooter.isShooterReady().getAsBoolean());
    Logger.recordOutput("Superstructure/WantsToFire", wantsToFire);
  }

  /**
   * @return A command to deploy the intake arm.
   */
  public Command deployArm() {
    return arm.deploy();
  }

  /**
   * @return A command to retract the intake arm.
   */
  public Command retractArm() {
    return arm.retract();
  }

  /**
   * @return A command to run the intake spinner.
   */
  public Command intake() {
    return spinner.intake();
  }

  /**
   * @return A command to reverse the intake spinner (extake).
   */
  public Command extake() {
    return spinner.extake();
  }

  /**
   * @return A command to feed balls by running the indexer, oscillating the arm, and spinning the
   *     intake.
   */
  public Command feedBalls() {
    return Commands.parallel(indexer.run(), arm.oscillate(), spinner.intake());
  }

  /**
   * @return A command to raise the climb mechanism.
   */
  public Command raiseClimb() {
    return climb.raise();
  }

  /**
   * @return A command to lower the climb mechanism.
   */
  public Command lowerClimb() {
    return climb.lower();
  }

  /**
   * Toggles the climb mode state. If climb mode is enabled, the intake arm is automatically
   * commanded to retract to prevent damage.
   */
  public void toggleClimbMode() {
    if (climbMode.toggle()) arm.setRetract();
  }

  /**
   * @return A trigger that is true only if the arm is safe to deploy (not climbing, and climb is
   *     stowed).
   */
  public Trigger canDeployArm() {
    return climbMode.negate().and(climb.isDown()).and(arm.isDeployed().negate());
  }

  /**
   * @return A trigger that is true if the intake is physically in a position to run.
   */
  public Trigger canRunIntake() {
    return arm.isDeployed();
  }

  /**
   * @return A trigger that is true if climb mode is active and the arm is safely retracted.
   */
  public Trigger canClimb() {
    return climbMode.and(arm.isRetracted());
  }

  /**
   * @return A trigger that is true when the shooter flywheel/hood are at their setpoints.
   */
  public Trigger isReadyToShoot() {
    return shooter.isShooterReady();
  }

  /**
   * @return A trigger that is always false, as the superstructure no longer aims.
   */
  public Trigger hasTarget() {
    return new Trigger(() -> false);
  }

  /**
   * @return The zero rotation, as the superstructure no longer aims.
   */
  public Rotation2d getTargetRotation() {
    return Rotation2d.kZero;
  }

  /**
   * @return The WritableTrigger representing the climb mode state.
   */
  public WritableTrigger getClimbMode() {
    return climbMode;
  }

  /** Requests the superstructure to fire when ready. */
  public void requestFire() {
    this.wantsToFire = true;
  }

  /** Requests the superstructure to stop firing. */
  public void stopFire() {
    this.wantsToFire = false;
  }

  /**
   * Returns whether or not all subsystems in the superstructure are healthy
   *
   * @return True if all subsystems are healthy, false otherwise.
   */
  @AutoLogOutput(key = "Superstructure/IsHealthy")
  public boolean isHealthy() {
    return MonitorRegistry.isHealthy();
  }

  /** Clears all faults and warnings from all subsystems. */
  public void clearFaults() {
    MonitorRegistry.clearFaults();
  }
}
