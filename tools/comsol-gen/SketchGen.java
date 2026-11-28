import com.comsol.model.*;
import com.comsol.model.util.*;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.function.Consumer;
import java.util.function.IntPredicate;

/**
 * A seeded generator of random COMSOL sketch models, for the coverage of the original DCM (task T.6).
 *
 * <p>The seed is the constant {@link #SEED}. The security preferences of COMSOL do not let a model read the
 * environment, thus a run script makes a copy of this file for each seed, with a different value on the line of SEED,
 * and compiles each copy. The same seed gives the same model, because java.util.Random has a fixed algorithm. The
 * model has these parts, in sequence:
 *
 * <ol>
 *   <li>Two to six primitives: line segments (some of them in a chain), open and closed polygons, circular arcs,
 *       circles, interpolation curves, and points. Each primitive gets a build.
 *   <li>Four to sixteen constraints and dimensions on random entities, each with a build: Position, Horizontal,
 *       Vertical, Coincident, Parallel, Perpendicular, TangentConstraint, Concentric, EqualDistance, EqualRadius,
 *       Distance, Radius, and Angle. Some dimensions start as a measurement and then become a constraint. Some
 *       dimension values are expressions of the model parameter L.
 *   <li>A value sweep: two or three new values of some dimensions, each with a build.
 *   <li>A parameter sweep, if a dimension uses L: two or three new values of L, each with a build.
 *   <li>Erases: the removal of some constraints, dimensions, or primitives, each with a build.
 * </ol>
 *
 * <p>The positions of the primitives are random, thus a constraint can be far from its drawn geometry, and the
 * constraints can be under-defined, over-defined, or not consistent. The model uses only the feature types, the
 * properties, and the selection names of the recorded COMSOL models of task X.2. A call that COMSOL rejects writes a
 * line with "ERR", the model removes the feature, and the model continues. Each output line has the prefix "X2".
 *
 * <p>The class has no nested classes, because "comsol compile" writes only the class file of the top-level class. A
 * primitive is an index into the lists of primitives, and an entity is an array {primitive index, selection number}.
 *
 * <p>Compile the class with "comsol compile SketchGen.java". Run it with "comsol batch -inputfile SketchGen.class
 * -nosave". With the journal shim of DCM in LD_PRELOAD, the run writes one journal for each DCM system.
 */
public class SketchGen {

  /** The seed. A run script replaces this line in its copy of the file. */
  static final long SEED = 1L;

  /** The random number generator of the seed. */
  static Random rnd;
  /** The model. */
  static Model model;
  /** The geometry sequence. */
  static GeomSequence g;
  /** The feature tag of each primitive. */
  static final List<String> tags = new ArrayList<>();
  /** The kind of each primitive: segment, polygon, arc, circle, curve, or point. */
  static final List<String> kinds = new ArrayList<>();
  /** The vertex positions of each primitive. The index k is the vertex with the selection number k + 1. */
  static final List<List<double[]>> vertices = new ArrayList<>();
  /**
   * The edges of each primitive: the two end positions of a straight edge, or null for a curved edge. The index k is
   * the edge with the selection number k + 1.
   */
  static final List<List<double[][]>> edges = new ArrayList<>();
  /** The center of each arc and circle, or null. */
  static final List<double[]> centers = new ArrayList<>();
  /** The radius of each arc and circle, or 0. */
  static final List<Double> radii = new ArrayList<>();
  /** The tags of the constraints and dimensions that exist. */
  static final List<String> features = new ArrayList<>();
  /** The dimensions that exist, as {tag, value property}. */
  static final List<String[]> dims = new ArrayList<>();
  /** True if the model has the parameter L. */
  static boolean hasParam;
  /** True if a dimension uses the parameter L. */
  static boolean usesParam;
  /** The number of the next build. */
  static int step;
  /** The number of the next feature tag. */
  static int count;

  /** Write one line to the standard output with the prefix "X2". */
  static void p(String s) {
    System.out.println("X2 " + s);
    System.out.flush();
  }

  /** Return a random value in [lo, hi). */
  static double r(double lo, double hi) {
    return lo + (hi - lo) * rnd.nextDouble();
  }

  /** Return a value with two decimals, as a user types it. */
  static double q(double v) {
    return Math.round(v * 100.0) / 100.0;
  }

  /** Return a value as text for a parameter. */
  static String text(double v) {
    return String.format(Locale.ROOT, "%.17g", v);
  }

  /** Return a random point in the drawing area. */
  static double[] point() {
    return new double[] {q(r(-1.0, 3.0)), q(r(-1.0, 3.0))};
  }

  /** Return the distance of two points. */
  static double dist(double[] a, double[] b) {
    return Math.hypot(a[0] - b[0], a[1] - b[1]);
  }

  /** Return a new feature tag with a prefix. */
  static String tag(String prefix) {
    return prefix + (++count);
  }

  /** Return true for an arc or a circle. */
  static boolean round(int i) {
    return kinds.get(i).equals("arc") || kinds.get(i).equals("circle");
  }

  /** Return true if the primitive has a straight edge. */
  static boolean straight(int i) {
    for (double[][] e : edges.get(i)) {
      if (e != null) {
        return true;
      }
    }
    return false;
  }

  /** Add a primitive with no entities, and return its index. */
  static int newPrim(String tag, String kind) {
    tags.add(tag);
    kinds.add(kind);
    vertices.add(new ArrayList<>());
    edges.add(new ArrayList<>());
    centers.add(null);
    radii.add(0.0);
    return tags.size() - 1;
  }

  /** Remove the primitive with the index i. */
  static void dropPrim(int i) {
    tags.remove(i);
    kinds.remove(i);
    vertices.remove(i);
    edges.remove(i);
    centers.remove(i);
    radii.remove(i);
  }

  /** Build all features, and write the status of the constraints and dimensions. */
  static void build(String what) {
    String s = "S" + (step++);
    try {
      g.run();
      p(s + " " + what + " STATUS " + g.constrDimStatus());
    } catch (Throwable e) {
      p(s + " " + what + " ERRBUILD " + e.getMessage());
    }
  }

  /** Select the entities of dimension dim of one object in a selection property. */
  static void sel(String tag, String prop, int dim, String obj, int... entities) {
    g.feature(tag).selection(prop).init(dim);
    g.feature(tag).selection(prop).set(obj, entities);
  }

  /** Select one entity {primitive, number} of dimension dim in a selection property. */
  static void sel(String tag, String prop, int dim, int[] ref) {
    sel(tag, prop, dim, tags.get(ref[0]), ref[1]);
  }

  /** Select two edges of one or two objects in one selection property. */
  static void sel2(String tag, String prop, int[] a, int[] b) {
    if (a[0] == b[0]) {
      sel(tag, prop, 1, tags.get(a[0]), a[1], b[1]);
    } else {
      sel(tag, prop, 1, a);
      g.feature(tag).selection(prop).add(tags.get(b[0]), b[1]);
    }
  }

  /** Return the index of a random primitive that satisfies a condition, or -1 if none does. */
  static int pick(IntPredicate ok) {
    List<Integer> list = new ArrayList<>();
    for (int i = 0; i < tags.size(); i++) {
      if (ok.test(i)) {
        list.add(i);
      }
    }
    return list.isEmpty() ? -1 : list.get(rnd.nextInt(list.size()));
  }

  /** Return a random vertex as {primitive, number}, or null. */
  static int[] vertex() {
    int i = pick(j -> !vertices.get(j).isEmpty());
    return i < 0 ? null : new int[] {i, 1 + rnd.nextInt(vertices.get(i).size())};
  }

  /** Return the position of a vertex. */
  static double[] pos(int[] v) {
    return vertices.get(v[0]).get(v[1] - 1);
  }

  /** Return the end positions of an edge, or null for a curved edge. */
  static double[][] line(int[] e) {
    return edges.get(e[0]).get(e[1] - 1);
  }

  /** Return a random straight edge as {primitive, number}, or null. */
  static int[] straightEdge() {
    int i = pick(SketchGen::straight);
    if (i < 0) {
      return null;
    }
    List<Integer> ok = new ArrayList<>();
    for (int k = 0; k < edges.get(i).size(); k++) {
      if (edges.get(i).get(k) != null) {
        ok.add(k + 1);
      }
    }
    return new int[] {i, ok.get(rnd.nextInt(ok.size()))};
  }

  /** Return the edge of a random arc or circle, or null. */
  static int[] roundEdge() {
    int i = pick(SketchGen::round);
    return i < 0 ? null : new int[] {i, 1};
  }

  /** Return a random edge of any primitive, or null. */
  static int[] anyEdge() {
    int i = pick(j -> !edges.get(j).isEmpty());
    return i < 0 ? null : new int[] {i, 1 + rnd.nextInt(edges.get(i).size())};
  }

  /** Return the edge of a random arc, circle, or interpolation curve, or null. */
  static int[] curvedEdge() {
    int i = pick(j -> round(j) || kinds.get(j).equals("curve"));
    return i < 0 ? null : new int[] {i, 1};
  }

  /** Return a position on an edge, for a help point. */
  static double[] onEdge(int[] e) {
    double[][] l = line(e);
    if (l != null) {
      return new double[] {(l[0][0] + l[1][0]) / 2.0, (l[0][1] + l[1][1]) / 2.0};
    }
    double[] c = centers.get(e[0]);
    if (c != null) {
      double a = r(0.0, 2.0 * Math.PI);
      double rad = radii.get(e[0]);
      return new double[] {c[0] + rad * Math.cos(a), c[1] + rad * Math.sin(a)};
    }
    return vertices.get(e[0]).get(0);
  }

  /** Return true if two references name the same entity. */
  static boolean same(int[] a, int[] b) {
    return a[0] == b[0] && a[1] == b[1];
  }

  /**
   * Create a feature, set it with the body, and build. If a call fails, write the error, remove the feature, and do
   * not build. Return true if the feature exists.
   */
  static boolean add(String type, String tag, Consumer<String> body) {
    try {
      g.create(tag, type);
      body.accept(tag);
    } catch (Throwable e) {
      p("ERRCREATE " + type + " " + tag + " " + e.getMessage());
      try {
        g.feature().remove(tag);
      } catch (Throwable e2) {
        p("ERRREMOVE " + tag + " " + e2.getMessage());
      }
      return false;
    }
    build(type + " " + tag);
    return true;
  }

  /** Add a primitive feature. If it fails, remove the primitive from the lists. */
  static void addPrim(int i, String type, Consumer<String> body) {
    if (!add(type, tags.get(i), body)) {
      dropPrim(i);
    }
  }

  /** Make one random primitive and build. */
  static void primitive() {
    int kind = rnd.nextInt(10);
    if (kind < 3) {
      segment();
    } else if (kind < 5) {
      polygon();
    } else if (kind < 6) {
      arc();
    } else if (kind < 8) {
      circle();
    } else if (kind < 9) {
      curve();
    } else {
      int i = newPrim(tag("pt"), "point");
      double[] at = point();
      vertices.get(i).add(at);
      addPrim(i, "Point", t -> g.feature(t).set("p", at));
    }
  }

  /** Make a line segment. Half of the segments start near the end of the last segment. */
  static void segment() {
    int last = -1;
    for (int i = 0; i < tags.size(); i++) {
      if (kinds.get(i).equals("segment")) {
        last = i;
      }
    }
    double[] start = point();
    if (last >= 0 && rnd.nextBoolean()) {
      double[] end = vertices.get(last).get(1);
      start = new double[] {q(end[0] + r(-0.05, 0.05)), q(end[1] + r(-0.05, 0.05))};
    }
    double[] a = start;
    double angle = rnd.nextInt(8) * Math.PI / 4.0 + r(-0.1, 0.1);
    double length = r(0.5, 2.0);
    double[] b = {q(a[0] + length * Math.cos(angle)), q(a[1] + length * Math.sin(angle))};
    int i = newPrim(tag("ls"), "segment");
    vertices.get(i).add(a);
    vertices.get(i).add(b);
    edges.get(i).add(new double[][] {a, b});
    addPrim(i, "LineSegment", t -> {
      g.feature(t).set("specify1", "coord");
      g.feature(t).set("coord1", a);
      g.feature(t).set("specify2", "coord");
      g.feature(t).set("coord2", b);
    });
  }

  /**
   * Make an open or a closed polygon. Edge k goes from the row k - 1 to the row k, and the last edge of a closed
   * polygon goes from the last row to the row 0.
   */
  static void polygon() {
    int n = 3 + rnd.nextInt(4);
    boolean closed = rnd.nextInt(10) < 7;
    double[] c = point();
    double size = r(0.5, 1.5);
    double[][] rows = new double[n][];
    for (int k = 0; k < n; k++) {
      double a = 2.0 * Math.PI * (k + r(-0.2, 0.2)) / n;
      rows[k] = new double[] {q(c[0] + size * Math.cos(a)), q(c[1] + size * Math.sin(a))};
    }
    int i = newPrim(tag("pol"), "polygon");
    for (double[] row : rows) {
      vertices.get(i).add(row);
    }
    for (int k = 1; k < n; k++) {
      edges.get(i).add(new double[][] {rows[k - 1], rows[k]});
    }
    if (closed) {
      edges.get(i).add(new double[][] {rows[n - 1], rows[0]});
    }
    addPrim(i, "Polygon", t -> {
      g.feature(t).set("type", closed ? "closed" : "open");
      g.feature(t).set("source", "table");
      g.feature(t).set("table", rows);
    });
  }

  /** Make a circular arc. Its vertices are the two ends. */
  static void arc() {
    double[] c = point();
    double rad = q(r(0.3, 1.2));
    double a1 = q(r(0.0, 180.0));
    double a2 = q(a1 + r(40.0, 270.0));
    int i = newPrim(tag("ca"), "arc");
    centers.set(i, c);
    radii.set(i, rad);
    for (double a : new double[] {a1, a2}) {
      double t = Math.toRadians(a);
      vertices.get(i).add(new double[] {c[0] + rad * Math.cos(t), c[1] + rad * Math.sin(t)});
    }
    edges.get(i).add(null);
    addPrim(i, "CircularArc", t -> {
      g.feature(t).set("center", c);
      g.feature(t).set("r", rad);
      g.feature(t).set("angle1", a1);
      g.feature(t).set("angle2", a2);
    });
  }

  /** Make a circle as a curve. The model uses only its edge 1. */
  static void circle() {
    double[] c = point();
    double rad = q(r(0.2, 1.2));
    int i = newPrim(tag("c"), "circle");
    centers.set(i, c);
    radii.set(i, rad);
    edges.get(i).add(null);
    addPrim(i, "Circle", t -> {
      g.feature(t).set("type", "curve");
      g.feature(t).set("pos", c);
      g.feature(t).set("r", rad);
    });
  }

  /** Make an open interpolation curve through three to five points. Its vertices are the two ends. */
  static void curve() {
    int n = 3 + rnd.nextInt(3);
    double[] at = point();
    double[][] rows = new double[n][];
    for (int k = 0; k < n; k++) {
      rows[k] = new double[] {q(at[0] + 0.6 * k + r(0.0, 0.3)), q(at[1] + r(-0.6, 0.6))};
    }
    int i = newPrim(tag("ic"), "curve");
    vertices.get(i).add(rows[0]);
    vertices.get(i).add(rows[n - 1]);
    edges.get(i).add(null);
    addPrim(i, "InterpolationCurve", t -> {
      g.feature(t).set("type", "open");
      g.feature(t).set("source", "table");
      g.feature(t).set("table", rows);
    });
  }

  /** Record a new constraint or dimension, with the property of its value or null. */
  static void record(boolean ok, String tag, String value) {
    if (!ok) {
      return;
    }
    features.add(tag);
    if (value != null) {
      dims.add(new String[] {tag, value});
    }
  }

  /** Add one random constraint or dimension, if the primitives have the necessary entities. */
  static void constraint() {
    int kind = rnd.nextInt(16);
    switch (kind) {
      case 0:
        position();
        break;
      case 1:
      case 2:
        direction(kind == 1 ? "Horizontal" : "Vertical");
        break;
      case 3:
      case 4:
        coincident();
        break;
      case 5:
        twoLines("Parallel");
        break;
      case 6:
        twoLines("Perpendicular");
        break;
      case 7:
        tangent();
        break;
      case 8:
        concentric();
        break;
      case 9:
        equalDistance();
        break;
      case 10:
        equalRadius();
        break;
      case 11:
      case 12:
        distance();
        break;
      case 13:
        radius();
        break;
      default:
        angle();
        break;
    }
  }

  /** Add a Position of a vertex at its drawn position. */
  static void position() {
    int[] v = vertex();
    if (v == null) {
      return;
    }
    double[] at = {q(pos(v)[0]), q(pos(v)[1])};
    String t = tag("pos");
    record(add("Position", t, x -> {
      sel(x, "vertex", 0, v);
      g.feature(x).set("pos", at);
    }), t, null);
  }

  /** Add a Horizontal or a Vertical of a straight edge. */
  static void direction(String type) {
    int[] e = straightEdge();
    if (e == null) {
      return;
    }
    String t = tag(type.equals("Horizontal") ? "hor" : "ver");
    record(add(type, t, x -> sel(x, "edge", 1, e)), t, null);
  }

  /** Add a Coincident of a vertex and a vertex or an edge of a different primitive. */
  static void coincident() {
    int[] a = vertex();
    if (a == null) {
      return;
    }
    boolean toEdge = rnd.nextInt(10) < 4;
    int[] b = toEdge ? anyEdge() : vertex();
    if (b == null || b[0] == a[0]) {
      return;
    }
    String t = tag("coi");
    record(add("Coincident", t, x -> {
      sel(x, "entity1", 0, a);
      sel(x, "entity2", toEdge ? 1 : 0, b);
    }), t, null);
  }

  /** Add a Parallel or a Perpendicular of two different straight edges. */
  static void twoLines(String type) {
    int[] a = straightEdge();
    int[] b = straightEdge();
    if (a == null || b == null || same(a, b)) {
      return;
    }
    String t = tag(type.equals("Parallel") ? "par" : "per");
    record(add(type, t, x -> {
      if (type.equals("Parallel")) {
        sel2(x, "edge", a, b);
      } else {
        sel(x, "entity1", 1, a);
        sel(x, "entity2", 1, b);
      }
    }), t, null);
  }

  /** Add a TangentConstraint of an edge and a curved edge of a different primitive, with help points. */
  static void tangent() {
    int[] a = anyEdge();
    int[] b = curvedEdge();
    if (a == null || b == null || a[0] == b[0]) {
      return;
    }
    double[] h1 = onEdge(a);
    double[] h2 = onEdge(b);
    String t = tag("tan");
    record(add("TangentConstraint", t, x -> {
      sel(x, "edge1", 1, a);
      sel(x, "edge2", 1, b);
      g.feature(x).set("helppoint1", h1);
      g.feature(x).set("helppoint2", h2);
    }), t, null);
  }

  /** Add a Concentric of two arcs or circles. */
  static void concentric() {
    int[] a = roundEdge();
    int[] b = roundEdge();
    if (a == null || b == null || a[0] == b[0]) {
      return;
    }
    String t = tag("con");
    record(add("Concentric", t, x -> sel2(x, "edge", a, b)), t, null);
  }

  /** Add an EqualDistance of two vertex pairs. */
  static void equalDistance() {
    int[][] v = {vertex(), vertex(), vertex(), vertex()};
    for (int[] x : v) {
      if (x == null) {
        return;
      }
    }
    String t = tag("eqd");
    record(add("EqualDistance", t, x -> {
      for (int k = 0; k < 4; k++) {
        sel(x, "entity" + (k + 1), 0, v[k]);
      }
    }), t, null);
  }

  /** Add an EqualRadius of two arcs or circles. */
  static void equalRadius() {
    int[] a = roundEdge();
    int[] b = roundEdge();
    if (a == null || b == null || a[0] == b[0]) {
      return;
    }
    String t = tag("eqr");
    record(add("EqualRadius", t, x -> {
      sel(x, "edge1", 1, a);
      sel(x, "edge2", 1, b);
    }), t, null);
  }

  /** Return the value of a new dimension as an expression of L for some models, or else null. */
  static String expressionOf(double v) {
    if (hasParam && rnd.nextInt(4) == 0) {
      usesParam = true;
      return text(q(v / 1.5)) + "*L";
    }
    return null;
  }

  /** Read the measured value of a dimension, switch on the constraint, and set a near value. Then build. */
  static void constrain(String t, String type, String flag, String value, double change) {
    try {
      double measured = g.feature(t).getDouble(value);
      p("MEASURED " + t + " " + text(measured));
      g.feature(t).set(flag, "on");
      double v = value.equals("angle") ? q(measured + change) : Math.max(0.05, q(measured * change));
      g.feature(t).set(value, v);
    } catch (Throwable e) {
      p("ERRSET " + t + " " + e.getMessage());
    }
    build(type + " " + t + " on");
  }

  /**
   * Add a Distance of a vertex and a vertex or an edge. A quarter of the distances start as a measurement: the model
   * builds, reads the measured value, and then sets the dimension with a near value.
   */
  static void distance() {
    int[] a = vertex();
    if (a == null) {
      return;
    }
    boolean toEdge = rnd.nextInt(10) < 3;
    int[] b = toEdge ? anyEdge() : vertex();
    if (b == null || (!toEdge && same(a, b))) {
      return;
    }
    double drawn = toEdge ? r(0.2, 1.0) : Math.max(0.05, dist(pos(a), pos(b)));
    double value = Math.max(0.05, q(drawn * r(0.8, 1.2)));
    boolean measure = rnd.nextInt(4) == 0;
    String expression = measure ? null : expressionOf(value);
    String t = tag("dis");
    boolean ok = add("Distance", t, x -> {
      sel(x, "entity1", 0, a);
      sel(x, "entity2", toEdge ? 1 : 0, b);
      if (measure) {
        g.feature(x).set("distanceconstr", "off");
      } else if (expression != null) {
        g.feature(x).set("distance", expression);
      } else {
        g.feature(x).set("distance", value);
      }
    });
    if (ok && measure) {
      constrain(t, "Distance", "distanceconstr", "distance", r(0.9, 1.1));
    }
    record(ok, t, "distance");
  }

  /** Add a Radius of an arc or a circle. */
  static void radius() {
    int[] e = roundEdge();
    if (e == null) {
      return;
    }
    double value = Math.max(0.05, q(radii.get(e[0]) * r(0.8, 1.25)));
    String expression = expressionOf(value);
    String t = tag("rad");
    record(add("Radius", t, x -> {
      sel(x, "edge", 1, e);
      if (expression != null) {
        g.feature(x).set("radius", expression);
      } else {
        g.feature(x).set("radius", value);
      }
    }), t, "radius");
  }

  /**
   * Add an Angle of two straight edges. Half of the angles start as a measurement: the model builds, reads the
   * measured angle, and then sets the dimension with a near value.
   */
  static void angle() {
    int[] a = straightEdge();
    int[] b = straightEdge();
    if (a == null || b == null || same(a, b)) {
      return;
    }
    boolean measure = rnd.nextBoolean();
    double value = q(r(15.0, 165.0));
    String t = tag("ang");
    boolean ok = add("Angle", t, x -> {
      sel(x, "edge1", 1, a);
      sel(x, "edge2", 1, b);
      if (measure) {
        g.feature(x).set("angleconstr", "off");
      } else {
        g.feature(x).set("angle", value);
      }
    });
    if (ok && measure) {
      constrain(t, "Angle", "angleconstr", "angle", r(-10.0, 10.0));
    }
    record(ok, t, "angle");
  }

  /** Set two or three new values of up to two dimensions, each with a build. */
  static void valueSweep() {
    for (int i = 0; i < 2 && !dims.isEmpty(); i++) {
      String[] d = dims.get(rnd.nextInt(dims.size()));
      double base;
      try {
        base = g.feature(d[0]).getDouble(d[1]);
      } catch (Throwable e) {
        p("ERRGET " + d[0] + " " + e.getMessage());
        continue;
      }
      int n = 2 + rnd.nextInt(2);
      for (int k = 0; k < n; k++) {
        double v = Math.max(0.05, q(base * r(0.7, 1.3)));
        try {
          g.feature(d[0]).set(d[1], v);
        } catch (Throwable e) {
          p("ERRSET " + d[0] + " " + e.getMessage());
          continue;
        }
        build("SWEEP " + d[0] + " " + text(v));
      }
    }
  }

  /** Set two or three new values of the parameter L, each with a build. */
  static void paramSweep() {
    if (!usesParam) {
      return;
    }
    int n = 2 + rnd.nextInt(2);
    for (int k = 0; k < n; k++) {
      double v = q(r(0.6, 2.4));
      model.param().set("L", text(v));
      build("PARAM L " + text(v));
    }
  }

  /** Remove one to three constraints or dimensions, and some primitives, each with a build. */
  static void erase() {
    int n = 1 + rnd.nextInt(3);
    for (int k = 0; k < n && !features.isEmpty(); k++) {
      String t = features.remove(rnd.nextInt(features.size()));
      dims.removeIf(d -> d[0].equals(t));
      try {
        g.feature().remove(t);
      } catch (Throwable e) {
        p("ERRREMOVE " + t + " " + e.getMessage());
        continue;
      }
      build("ERASE " + t);
    }
    if (!tags.isEmpty() && rnd.nextInt(10) < 3) {
      int i = rnd.nextInt(tags.size());
      String t = tags.get(i);
      dropPrim(i);
      try {
        g.feature().remove(t);
      } catch (Throwable e) {
        p("ERRREMOVE " + t + " " + e.getMessage());
        return;
      }
      build("ERASE " + t);
    }
  }

  /** Make the model of the seed. */
  public static Model run() {
    rnd = new Random(SEED);
    model = ModelUtil.create("Model");
    model.component().create("comp1", true);
    g = model.component("comp1").geom().create("geom1", 2);
    g.useConstrDim(true);
    hasParam = rnd.nextBoolean();
    if (hasParam) {
      model.param().set("L", text(q(r(0.6, 2.4))));
    }
    int primitives = 2 + rnd.nextInt(5);
    int constraints = 4 + rnd.nextInt(13);
    p("SEED " + SEED + " PRIMITIVES " + primitives + " CONSTRAINTS " + constraints + " PARAM " + hasParam);
    for (int k = 0; k < primitives; k++) {
      primitive();
    }
    for (int k = 0; k < constraints; k++) {
      constraint();
    }
    valueSweep();
    paramSweep();
    erase();
    p("END " + step + " builds, " + features.size() + " features at the end");
    return model;
  }

  /** Make the model of the seed. */
  public static void main(String[] args) {
    run();
  }
}
