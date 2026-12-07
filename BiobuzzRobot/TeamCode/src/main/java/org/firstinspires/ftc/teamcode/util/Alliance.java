package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.FieldConstants;

/**
 * RED or BLUE, and how to turn a RED field position into the matching BLUE one.
 *
 * We write every field position ONCE, for RED (in config/FieldConstants). The blue version is
 * computed by the field's symmetry (FieldConstants.SYMMETRY). This halves the work and makes it
 * impossible for the red and blue autos to "drift apart" when someone edits only one of them.
 *
 *     Pose p = alliance.pose(56, 8, 90);   // red: (56, 8, 90 deg)   blue: mirrored automatically
 */
public enum Alliance {
    RED, BLUE;

    public boolean isRed() { return this == RED; }

    public Alliance other() { return this == RED ? BLUE : RED; }

    /** A RED-side pose (inches, DEGREES) converted for this alliance (radians, Pedro Pose). */
    public Pose pose(double redX, double redY, double redHeadingDeg) {
        return new Pose(x(redX, redY), y(redX, redY), heading(Math.toRadians(redHeadingDeg)));
    }

    /** A RED-side point (no heading) converted for this alliance. */
    public Pose point(double redX, double redY) {
        return new Pose(x(redX, redY), y(redX, redY));
    }

    /** Convert a full pose that is written in RED coordinates (heading in radians). */
    public Pose convert(Pose red) {
        return new Pose(x(red.x(), red.y()), y(red.x(), red.y()), heading(red.heading()));
    }

    /** A RED-side heading (radians) converted for this alliance (radians). */
    public double heading(double redHeadingRad) {
        if (this == RED) return redHeadingRad;
        switch (FieldConstants.SYMMETRY) {
            case MIRROR_LEFT_RIGHT: return Math.PI - redHeadingRad;   // x -> 144 - x
            case MIRROR_FRONT_BACK: return -redHeadingRad;            // y -> 144 - y
            case ROTATE_180:
            default:                return redHeadingRad + Math.PI;   // both flip
        }
    }

    private double x(double redX, double redY) {
        if (this == RED) return redX;
        return FieldConstants.SYMMETRY == FieldConstants.Symmetry.MIRROR_FRONT_BACK ? redX : FieldConstants.FIELD_SIZE - redX;
    }

    private double y(double redX, double redY) {
        if (this == RED) return redY;
        return FieldConstants.SYMMETRY == FieldConstants.Symmetry.MIRROR_LEFT_RIGHT ? redY : FieldConstants.FIELD_SIZE - redY;
    }
}
