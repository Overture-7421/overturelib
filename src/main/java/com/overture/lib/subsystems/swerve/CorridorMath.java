// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package com.overture.lib.subsystems.swerve;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Objects;

/**
 * Pure stateless geometry and velocity-blending math for {@link CorridorAssistCommand}.
 *
 * <p>Projects the robot position onto a {@link FieldCorridor} centerline segment, computes a smooth
 * capture blend weight in {@code [0, 1]}, selects the closest valid snap heading, and blends
 * lateral centering plus optional speed capping onto the driver's field-relative velocity.
 */
public final class CorridorMath {
  private static final double kMinLengthMeters = 1e-6;

  /**
   * Projection of a robot position onto a {@link FieldCorridor}.
   *
   * @param inZone {@code true} when inside the corridor or its capture margin
   * @param blendWeight smooth assist blend weight in {@code [0.0, 1.0]} ({@code 1.0} inside the
   *     corridor)
   * @param lateralErrorMeters signed perpendicular distance from centerline (+left of start->end),
   *     in meters
   * @param tangentX unit X component along start->end
   * @param tangentY unit Y component along start->end
   * @param normalX unit X component along left normal ({@code -tangentY})
   * @param normalY unit Y component along left normal ({@code tangentX})
   */
  public record Projection(
      boolean inZone,
      double blendWeight,
      double lateralErrorMeters,
      double tangentX,
      double tangentY,
      double normalX,
      double normalY) {}

  /**
   * Assisted field-relative planar velocity output.
   *
   * @param vxMps field-relative X velocity, in m/s
   * @param vyMps field-relative Y velocity, in m/s
   */
  public record AssistedVelocity(double vxMps, double vyMps) {}

  /** Utility class; not instantiable. */
  private CorridorMath() {}

  /**
   * Projects {@code robotPositionMeters} onto {@code corridor} and evaluates zone capture and blend
   * weight. Use this each tick to test whether corridor assist should engage.
   *
   * @param robotPositionMeters current field-relative robot center, in meters
   * @param corridor target field corridor geometry
   * @return geometric projection, signed lateral error, and capture blend weight
   */
  public static Projection project(Translation2d robotPositionMeters, FieldCorridor corridor) {
    Objects.requireNonNull(robotPositionMeters, "robotPositionMeters");
    Objects.requireNonNull(corridor, "corridor");

    double segDx = corridor.endMeters().getX() - corridor.startMeters().getX();
    double segDy = corridor.endMeters().getY() - corridor.startMeters().getY();
    double length = Math.hypot(segDx, segDy);
    if (length <= kMinLengthMeters) {
      return new Projection(false, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0);
    }
    double tx = segDx / length;
    double ty = segDy / length;
    double nx = -ty;
    double ny = tx;

    double relX = robotPositionMeters.getX() - corridor.startMeters().getX();
    double relY = robotPositionMeters.getY() - corridor.startMeters().getY();
    double along = relX * tx + relY * ty;
    double lateral = relX * nx + relY * ny;

    double outsideAlong = along < 0.0 ? -along : (along > length ? along - length : 0.0);
    double outsideLat = Math.max(0.0, Math.abs(lateral) - corridor.halfWidthMeters());
    double capture = corridor.captureDistanceMeters();
    boolean insideCore = outsideAlong <= 0.0 && outsideLat <= 0.0;
    boolean inZone =
        insideCore
            || (capture > kMinLengthMeters && outsideAlong <= capture && outsideLat <= capture);

    double blend = 0.0;
    if (insideCore) {
      blend = 1.0;
    } else if (inZone) {
      double alongWeight = 1.0 - MathUtil.clamp(outsideAlong / capture, 0.0, 1.0);
      double latWeight = 1.0 - MathUtil.clamp(outsideLat / capture, 0.0, 1.0);
      blend = Math.min(alongWeight, latWeight);
    }
    return new Projection(inZone, blend, lateral, tx, ty, nx, ny);
  }

  /**
   * Selects the target snap heading for {@code corridor}, picking whichever of {@code snapHeading}
   * or {@code snapHeading + pi} is closest to {@code currentHeading} when {@code bidirectional} is
   * enabled.
   *
   * @param currentHeading current field-relative robot heading
   * @param corridor active field corridor
   * @return target field-relative snap heading
   */
  public static Rotation2d selectSnapHeading(Rotation2d currentHeading, FieldCorridor corridor) {
    Objects.requireNonNull(currentHeading, "currentHeading");
    Objects.requireNonNull(corridor, "corridor");
    Rotation2d forward = corridor.snapHeading();
    if (!corridor.bidirectional()) {
      return forward;
    }
    Rotation2d reverse = forward.plus(Rotation2d.kPi);
    double errFwd = Math.abs(MathUtil.angleModulus(forward.minus(currentHeading).getRadians()));
    double errRev = Math.abs(MathUtil.angleModulus(reverse.minus(currentHeading).getRadians()));
    return errFwd <= errRev ? forward : reverse;
  }

  /**
   * Blends corridor lateral centering and optional speed capping onto a field-relative driver
   * velocity command while preserving the driver's longitudinal travel speed along the passage.
   *
   * @param fieldVxMps driver's desired field-relative X velocity, in m/s
   * @param fieldVyMps driver's desired field-relative Y velocity, in m/s
   * @param projection robot projection onto the active corridor
   * @param lateralKp centering proportional gain, in {@code (m/s)/m}
   * @param maxLateralCorrectionMps upper cap on centering velocity magnitude, in m/s
   * @param maxCorridorSpeedMps speed cap inside the corridor ({@link Double#POSITIVE_INFINITY} for
   *     none), in m/s
   * @return assisted field-relative planar velocity
   */
  public static AssistedVelocity applyAssistVelocity(
      double fieldVxMps,
      double fieldVyMps,
      Projection projection,
      double lateralKp,
      double maxLateralCorrectionMps,
      double maxCorridorSpeedMps) {
    Objects.requireNonNull(projection, "projection");
    double w = MathUtil.clamp(projection.blendWeight(), 0.0, 1.0);
    if (!projection.inZone() || w <= 0.0) {
      return new AssistedVelocity(fieldVxMps, fieldVyMps);
    }

    double vAlong = fieldVxMps * projection.tangentX() + fieldVyMps * projection.tangentY();
    double vLat = fieldVxMps * projection.normalX() + fieldVyMps * projection.normalY();
    double latTarget =
        MathUtil.clamp(
            -Math.max(0.0, lateralKp) * projection.lateralErrorMeters(),
            -Math.max(0.0, maxLateralCorrectionMps),
            Math.max(0.0, maxLateralCorrectionMps));
    double blendedLat = vLat + w * (latTarget - vLat);

    double outVx = vAlong * projection.tangentX() + blendedLat * projection.normalX();
    double outVy = vAlong * projection.tangentY() + blendedLat * projection.normalY();

    if (Double.isFinite(maxCorridorSpeedMps) && maxCorridorSpeedMps > 0.0) {
      double speed = Math.hypot(outVx, outVy);
      double effectiveCap = speed + w * (Math.min(speed, maxCorridorSpeedMps) - speed);
      if (speed > effectiveCap && speed > kMinLengthMeters) {
        double scale = effectiveCap / speed;
        outVx *= scale;
        outVy *= scale;
      }
    }
    return new AssistedVelocity(outVx, outVy);
  }
}
