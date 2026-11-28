package org.firstinspires.ftc.teamcode.bench;

/**
 * The benchmark routes from docs/PATHING-BENCHMARK-PLAN.md, section 5.2. The A tests and HOLD
 * start at (72, 24) facing up the field (90°): mid-width, one tile from the near wall.
 * The D tests (section 5.5) drive one long 140 in diagonal across the field, from
 * (18, 18) to (117, 117), to look for speed dips on a long move.
 */
public final class BenchRoutes {

    public enum Test { A1, A2, A3, A4, A5, A6, D1, D2, D3, HOLD }

    public static final double START_X = 72, START_Y = 24, START_H = 90;
    /** Start and end of the D tests (robot centre): a 140 in diagonal, starting 18 in from both near walls. */
    public static final double D_START = 18, D_END = 117;

    private BenchRoutes() { }

    public static Route get(Test t) {
        switch (t) {
            case D1: // long diagonal, facing up the field: forward and sideways at once
                return Route.from(t.name(), D_START, D_START, 90).toConstant(D_END, D_END, 90).build();
            case D2: // the same line, facing along it: forward only
                return Route.from(t.name(), D_START, D_START, 45).toConstant(D_END, D_END, 45).build();
            case D3: // the same line, turning from 90° to 0° on the way
                return Route.from(t.name(), D_START, D_START, 90).to(D_END, D_END, 0).build();
            default:
                break;
        }
        Route.Builder b = Route.from(t.name(), START_X, START_Y, START_H);
        switch (t) {
            case A1: // straight forward 48 in
                return b.toConstant(72, 72, 90).build();
            case A2: // strafe right 48 in
                return b.toConstant(120, 24, 90).build();
            case A3: // diagonal while turning to 0°
                return b.to(108, 60, 0).build();
            case A4: // turn in place 180°
                return b.to(72, 24, 270).build();
            case A5: // pass, pass, stop
                return b.through(72, 72, 90).through(108, 96, 90).toConstant(72, 96, 90).build();
            case A6: // quarter circle of radius 36 around (108, 24), facing along the curve
                return b.curve(72, 60, 108, 60, 0).build();
            case HOLD: // stay at the start (loop time and push tests)
            default:
                return b.toConstant(START_X, START_Y, START_H).build();
        }
    }
}
