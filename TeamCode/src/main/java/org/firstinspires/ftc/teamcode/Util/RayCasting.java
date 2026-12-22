package org.firstinspires.ftc.teamcode.Util;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Tests a moving point against a fixed set of polygons in Pedro field inches.
 * Call {@link #update(double, double)} with each new pose, then read
 * {@link #isInside()}, {@link #getZoneIds()}, or {@link #getFirstZoneId()}.
 *
 * <p>The containment test uses the even-odd rule. A spatial grid and the previous
 * update's matches keep the per-update work small.
 */
public class RayCasting {

    /** Immutable vertex. Polygon caches its bounding box from these values. */
    public static class Point {
        public final double x;
        public final double y;

        public Point(double x, double y) {
            this.x = x;
            this.y = y;
        }
    }

    /**
     * Immutable polygon with an ID and ordered vertices. The first point must not be
     * repeated at the end; the loop closes automatically.
     */
    public static class Polygon {

        /** Returned by getZoneIds() and getFirstZoneId() when the point matches. */
        public final String id;

        public final List<Point> points;

        final double minX, minY, maxX, maxY;

        /**
         * @throws IllegalArgumentException if fewer than 3 points are given
         */
        public Polygon(String id, List<Point> points) {
            if (points == null || points.size() < 3) {
                throw new IllegalArgumentException("A polygon needs at least 3 points.");
            }
            this.id = id;
            // Copy so a caller cannot move a vertex after the bounding box is cached.
            this.points = Collections.unmodifiableList(new ArrayList<>(points));

            double minX = Double.MAX_VALUE, minY = Double.MAX_VALUE;
            double maxX = -Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
            for (Point p : points) {
                minX = Math.min(minX, p.x);
                minY = Math.min(minY, p.y);
                maxX = Math.max(maxX, p.x);
                maxY = Math.max(maxY, p.y);
            }
            this.minX = minX;
            this.minY = minY;
            this.maxX = maxX;
            this.maxY = maxY;
        }

        /** Builds a polygon from raw [x, y] coordinate pairs. */
        public static Polygon fromCoords(String id, double[][] coords) {
            List<Point> pts = new ArrayList<>();
            for (double[] c : coords) {
                pts.add(new Point(c[0], c[1]));
            }
            return new Polygon(id, pts);
        }

        /**
         * Starts a fluent builder. This is easier to edit than a raw coordinate array.
         *
         * @param id identifier for this polygon
         */
        public static PolygonBuilder builder(String id) {
            return new PolygonBuilder(id);
        }

        /** Cheap rejection before the full ray-cast test. */
        boolean isWithinBoundingBox(double x, double y) {
            return x >= minX && x <= maxX && y >= minY && y <= maxY;
        }
    }

    /** Builds a {@link Polygon} one vertex at a time. */
    public static class PolygonBuilder {
        private final String id;
        private final List<Point> points = new ArrayList<>();

        private PolygonBuilder(String id) {
            this.id = id;
        }

        /** Adds the next vertex in order and returns this builder. */
        public PolygonBuilder addPoint(double x, double y) {
            points.add(new Point(x, y));
            return this;
        }

        /**
         * @throws IllegalArgumentException if fewer than 3 points were added
         */
        public Polygon build() {
            return new Polygon(id, points);
        }
    }

    /** Internal outcome of one {@link #update(double, double)} call. */
    private static class Result {
        private final boolean inside;
        private final List<String> polygonIds;

        Result(boolean inside, List<String> polygonIds) {
            this.inside = inside;
            this.polygonIds = polygonIds;
        }

        /** @return true if the point was inside at least one polygon */
        boolean isInside() {
            return inside;
        }

        /** @return matching polygon IDs, empty if none */
        List<String> getPolygonIds() {
            return polygonIds;
        }

        /** @return the first matching polygon ID, or null if none matched */
        String getFirstPolygonId() {
            return polygonIds.isEmpty() ? null : polygonIds.get(0);
        }

        @Override
        public String toString() {
            return "Result{inside=" + inside + ", polygonIds=" + polygonIds + "}";
        }
    }

    /** The fixed set of polygons being tracked, set once at construction. */
    private final List<Polygon> polygons;

    /** Grid cells hold every polygon whose bounding box overlaps that cell. */
    private final List<Polygon>[][] grid;

    /** Grid cell width and height, in coordinate-system units. */
    private final double cellSize;

    /** Grid columns and rows; the grid is square. */
    private final int gridCols, gridRows;

    /** Previous matches, checked first because the point usually moves little. */
    private List<Polygon> lastHits = new ArrayList<>();

    /** Cached outcome of the most recent {@link #update(double, double)} call. */
    private Result lastResult = new Result(false, new ArrayList<>());

    /**
     * @param polygons  polygons to track for the lifetime of this object
     * @param worldSize side length of the square coordinate system
     */
    @SuppressWarnings("unchecked")
    public RayCasting(List<Polygon> polygons, double worldSize) {
        this.polygons = new ArrayList<>(polygons);

        // Roughly sqrt(N) cells per axis keeps each cell small.
        int cellsPerAxis = Math.max(1, (int) Math.ceil(Math.sqrt(Math.max(1, polygons.size()))));
        this.cellSize = worldSize / cellsPerAxis;
        this.gridCols = cellsPerAxis;
        this.gridRows = cellsPerAxis;

        grid = new List[gridCols][gridRows];
        for (int i = 0; i < gridCols; i++) {
            for (int j = 0; j < gridRows; j++) {
                grid[i][j] = new ArrayList<>();
            }
        }

        // Register each polygon in every cell its bounding box touches.
        for (Polygon poly : this.polygons) {
            int minCol = clampCol((int) (poly.minX / cellSize));
            int maxCol = clampCol((int) (poly.maxX / cellSize));
            int minRow = clampRow((int) (poly.minY / cellSize));
            int maxRow = clampRow((int) (poly.maxY / cellSize));

            for (int c = minCol; c <= maxCol; c++) {
                for (int r = minRow; r <= maxRow; r++) {
                    grid[c][r].add(poly);
                }
            }
        }
    }

    /** Clamps a column index into the valid grid range. */
    private int clampCol(int c) {
        return Math.max(0, Math.min(gridCols - 1, c));
    }

    /** Clamps a row index into the valid grid range. */
    private int clampRow(int r) {
        return Math.max(0, Math.min(gridRows - 1, r));
    }

    /** Read-only view of the tracked polygons. */
    public List<Polygon> getPolygons() {
        return Collections.unmodifiableList(new ArrayList<>(polygons));
    }

    /**
     * Tests a new position and caches the result for the getters below.
     */
    public void update(double x, double y) {
        List<String> hitIds = new ArrayList<>();
        List<Polygon> newHits = new ArrayList<>();

        // Re-check previous matches first; the point usually moves little.
        for (Polygon poly : lastHits) {
            if (poly.isWithinBoundingBox(x, y) && rayCast(x, y, poly)) {
                hitIds.add(poly.id);
                newHits.add(poly);
            }
        }

        // Fall back to the point's grid cell, skipping polygons already confirmed.
        int col = clampCol((int) (x / cellSize));
        int row = clampRow((int) (y / cellSize));

        for (Polygon poly : grid[col][row]) {
            if (newHits.contains(poly)) continue;
            if (poly.isWithinBoundingBox(x, y) && rayCast(x, y, poly)) {
                hitIds.add(poly.id);
                newHits.add(poly);
            }
        }

        lastHits = newHits;
        lastResult = new Result(!hitIds.isEmpty(), hitIds);
    }

    /** @return true if the most recent update found the point inside any polygon */
    public boolean isInside() {
        return lastResult.isInside();
    }

    /** @return IDs matched by the most recent update, empty if none */
    public List<String> getZoneIds() {
        return lastResult.getPolygonIds();
    }

    /** @return first zone ID matched by the most recent update, or null */
    public String getFirstZoneId() {
        return lastResult.getFirstPolygonId();
    }

    /** Even-odd ray-cast test: an odd number of crossed edges means inside. */
    private static boolean rayCast(double x, double y, Polygon polygon) {
        List<Point> verts = polygon.points;
        int n = verts.size();
        boolean inside = false;

        for (int i = 0, j = n - 1; i < n; j = i++) {
            Point vi = verts.get(i);
            Point vj = verts.get(j);

            boolean intersects = ((vi.y > y) != (vj.y > y)) &&
                    (x < (vj.x - vi.x) * (y - vi.y) / (vj.y - vi.y) + vi.x);

            if (intersects) {
                inside = !inside;
            }
        }
        return inside;
    }
}
