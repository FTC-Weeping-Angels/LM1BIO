package org.firstinspires.ftc.teamcode.Control;

import com.arcrobotics.ftclib.util.InterpLUT;

/**
 * Shared distance-keyed shooter table. Distances are turret-to-goal inches.
 * "RPM" values are actually encoder ticks per second used by the shooter velocity controller.
 */
public final class LookUpTable {
    private static final InterpLUT RPM = new InterpLUT();
    private static final InterpLUT HOOD = new InterpLUT();
    private static final InterpLUT TIME = new InterpLUT();

    static {
        RPM.add(-1000, 1910);
        HOOD.add(-1000, 0.9);
        TIME.add(-1000, 0.46);

        RPM.add(27, 1920);
        HOOD.add(27, 0.83);
        TIME.add(27, 0.5);

        RPM.add(31, 2060);
        HOOD.add(31, 0.83);
        TIME.add(31, 0.68);

        RPM.add(44, 2090);
        HOOD.add(44, 0.79);
        TIME.add(44, 0.78);

        RPM.add(50, 2155);
        HOOD.add(50, 0.75);
        TIME.add(50, 0.84);

        RPM.add(55, 2200);
        HOOD.add(55, 0.72);
        TIME.add(55, 0.87);

        RPM.add(65, 2300);
        TIME.add(65, 0.93);

        RPM.add(75, 2405);
        HOOD.add(75, 0.750);
        TIME.add(75, 0.93);

        RPM.add(88, 2520);
        HOOD.add(88, 0.750);
        TIME.add(88, 0.93);

        RPM.add(1000, 2520);
        HOOD.add(1000, 0.6);
        TIME.add(1000, 0.97);

        RPM.createLUT();
        HOOD.createLUT();
        TIME.createLUT();
    }

    private LookUpTable() {
    }

    /** Target shooter velocity in encoder ticks per second. */
    public static double getRPM(double distanceIn) {
        return RPM.get(distanceIn);
    }

    /** Hood servo position (0..1). */
    public static double getHood(double distanceIn) {
        return HOOD.get(distanceIn);
    }

    /** Estimated projectile flight time in seconds. */
    public static double getTime(double distanceIn) {
        return TIME.get(distanceIn);
    }
}
