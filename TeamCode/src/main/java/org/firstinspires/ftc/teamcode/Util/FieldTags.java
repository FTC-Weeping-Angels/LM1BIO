package org.firstinspires.ftc.teamcode.Util;

/**
 * BIOBUZZ (2026-27) AprilTag groups, limited by where the robot is and which alliance it plays.
 *
 * <p>The four CELLS under the HIVE Structure each carry a four-tag cluster (game manual 9.9):
 * <ul>
 *   <li>RED hive, side opposite the audience: 30-33</li>
 *   <li>RED hive, audience side: 34-37</li>
 *   <li>BLUE hive, audience side: 38-41</li>
 *   <li>BLUE hive, side opposite the audience: 42-45</li>
 * </ul>
 * The clusters face down toward the TILES, so only the CELLS on the robot's side of the HIVE are
 * readable. In Pedro coordinates (origin bottom-left, +Y up) the audience side is the low-Y half,
 * which is {@link RayCasting}'s {@link #RED_GARDEN} zone; the high-Y half ({@link #BLUE_GARDEN})
 * is opposite the audience. Narrowing by zone first and alliance second leaves exactly the four
 * tags of one cluster:
 *
 * <pre>
 *            | RED alliance | BLUE alliance
 * redGarden  |    34-37     |     38-41
 * blueGarden |    30-33     |     42-45
 * </pre>
 *
 * <p>By default both alliances use the table above unchanged. A field-flip workaround exists for
 * the un-mirrored blue path: our single auto path is not rotated 180 degrees, so
 * {@code setBlueFlip(true)} makes {@link #forZone} swap the garden halves for
 * {@link Alliance#BLUE} (redGarden -> 42-45, blueGarden -> 38-41). RED is never swapped.
 *
 * <p>These bound what the Limelight is allowed to count, e.g.
 * {@code localizer.getTagCount(snapshot, FieldTags.forZone(r.rayCast.getFirstZoneId(), alliance))}.
 */
public final class FieldTags {

    /**
     * Zone ID for the low-Y half of the field (audience side), as built by
     * {@code Robot.createFieldHalves()}. Deliberately named after the GARDEN on that side, not an
     * alliance: both alliances play across both halves.
     */
    public static final String RED_GARDEN = "redGarden";

    /** Zone ID for the high-Y half of the field (opposite the audience). */
    public static final String BLUE_GARDEN = "blueGarden";

    /** Every BIOBUZZ AprilTag, 30-45. */
    private static final int[] ALL = range(30, 45);

    /** Tags of the red HIVE (both of its CELLS). */
    private static final int[] RED_HIVE = range(30, 37);

    /** Tags of the blue HIVE (both of its CELLS). */
    private static final int[] BLUE_HIVE = range(38, 45);

    /** Clusters under the CELLS on the audience side: red 34-37 and blue 38-41. */
    private static final int[] AUDIENCE_SIDE = range(34, 41);

    /** Clusters under the CELLS opposite the audience: red 30-33 and blue 42-45. */
    private static final int[] FAR_SIDE = {30, 31, 32, 33, 42, 43, 44, 45};

    // Field-flip workaround for the un-mirrored blue path; false = normal geometry.
    private static boolean flipBlue = false;

    private FieldTags() {
    }

    /** Every BIOBUZZ AprilTag (30-45), for when no limit should be applied. */
    public static int[] all() {
        return ALL.clone();
    }

    /**
     * Tags of the alliance's own HIVE, ignoring the robot's position. 30-37 for red, 38-45 for
     * blue, all tags when {@code alliance} is null.
     *
     * @param alliance the alliance this robot is on, or null to skip alliance limiting
     * @return a fresh array of allowed tag IDs
     */
    public static int[] forAlliance(Alliance alliance) {
        if (alliance == Alliance.RED) {
            return RED_HIVE.clone();
        }
        if (alliance == Alliance.BLUE) {
            return BLUE_HIVE.clone();
        }
        return ALL.clone();
    }

    /**
     * Tags readable from {@code zoneId} by a robot on {@code alliance}: the zone picks the side of
     * the HIVE (audience vs opposite), the alliance picks the red or blue CELL, which always
     * leaves one four-tag cluster.
     *
     * <p>Zone IDs come from {@link RayCasting#getFirstZoneId()}. A null or unrecognized zone (the
     * robot is off the field halves, e.g. exactly outside them) does not restrict by side, so only
     * the alliance limit applies; a null alliance does not restrict at all.
     *
     * <p>For {@link Alliance#BLUE} the garden halves are swapped before the lookup only when
     * {@link #setBlueFlip(boolean)} has been set to true (see the class docs); by default BLUE
     * uses the same table as RED.
     *
     * @param zoneId   current zone from the ray caster, or null
     * @param alliance the alliance this robot is on, or null
     * @return a fresh array of allowed tag IDs
     */
    public static int[] forZone(String zoneId, Alliance alliance) {
        if (alliance == Alliance.BLUE && flipBlue) {
            if (RED_GARDEN.equals(zoneId)) {
                zoneId = BLUE_GARDEN;
            } else if (BLUE_GARDEN.equals(zoneId)) {
                zoneId = RED_GARDEN;
            }
        }
        int[] side;
        if (BLUE_GARDEN.equals(zoneId)) {
            side = FAR_SIDE;
        } else if (RED_GARDEN.equals(zoneId)) {
            side = AUDIENCE_SIDE;
        } else {
            return forAlliance(alliance);
        }
        return intersect(side, forAlliance(alliance));
    }

    /** Swaps the garden halves for BLUE when true, matching the un-mirrored blue path. */
    public static void setBlueFlip(boolean flip) {
        flipBlue = flip;
    }

    /**
     * Every ID present in both arrays, in {@code a}'s order.
     */
    private static int[] intersect(int[] a, int[] b) {
        int[] out = new int[a.length];
        int n = 0;
        for (int id : a) {
            for (int other : b) {
                if (id == other) {
                    out[n++] = id;
                    break;
                }
            }
        }
        int[] trimmed = new int[n];
        System.arraycopy(out, 0, trimmed, 0, n);
        return trimmed;
    }

    /** Inclusive range of tag IDs: {@code range(30, 33)} = {30, 31, 32, 33}. */
    private static int[] range(int first, int last) {
        int[] ids = new int[last - first + 1];
        for (int i = 0; i < ids.length; i++) {
            ids[i] = first + i;
        }
        return ids;
    }
}
