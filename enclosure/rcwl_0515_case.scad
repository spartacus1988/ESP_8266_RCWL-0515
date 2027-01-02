// =============================================================================
//  RCWL-0515 motion light - 3-part enclosure with TS35 DIN-rail mount
//  Target printer: Anycubic Kobra X (FDM, PLA / PETG)
//
//  Parts:
//    1. front_cover        - radar window, RCWL-0515 snap pocket, 4 x M2.5
//    2. main_body          - tube housing Wemos D1 mini + relay shield stack,
//                            USB-C / relay terminal side window, DIN shield slot
//    3. rear_cover         - flat lid with integrated TS35/7.5 snap clip
//
//  Units: millimetres. Axes: +X = right (USB-C / terminal side), +Y = rear,
//  +Z = up. Front outer face is y = 0, rear cover face is y = BODY_Y1 + COVER_T.
//
//  All assumptions that should be checked against the real boards are grouped
//  in the "MEASURE / TUNE" block below.
// =============================================================================

/* [Render] */
// assembly = closed case; print_* = part already oriented on the print bed
part = "assembly"; // [assembly, front_cover, main_body, rear_cover, print_front, print_body, print_rear]

/* [Quality] */
$fn = 64;

// ------------------------------ SHELL ----------------------------------------
W = 50.0;          // outer width  (X)
H = 60.0;          // outer height (Z)
T = 2.4;           // shell wall
R_OUT = 5.0;       // outer corner radius in X-Z
R_IN = R_OUT - T;  // 2.6
COVER_T = 3.2;     // front / rear plate thickness

BODY_Y0 = COVER_T;       // 3.2  (front face of printed body)
BODY_LEN = 56.8;
BODY_Y1 = BODY_Y0 + BODY_LEN;   // 60.0

REAR_Y0 = BODY_Y1;       // 60.0 (inner face of rear cover)
REAR_Y1 = REAR_Y0 + COVER_T;    // 63.2 (outer face of rear cover, clip root)

// ------------------------------ INTERNAL -------------------------------------
Z_DECK = 17.6;     // top of the board deck (stack sits here)
INNER_W = W - 2 * T;    // 45.2
INNER_H = H - 2 * T;    // 55.2
INNER_FLOOR = T;        // 2.4
INNER_ROOF = H - T;     // 57.6

// ------------------------------ SCREWS ---------------------------------------
// Four M2.5 self-tapping screws per cover, 12 mm long.
SCREW_D = 2.9;       // clearance hole in cover
CBORE_D = 5.2;       // screw head counterbore
CBORE_DEPTH = 2.0;
PILOT_D = 2.15;      // printed pilot for M2.5 self-tapping screw
X_BOSS = 20.5;
R_BOSS = 2.4;
Z_BOSS_BOT = 5.0;
Z_BOSS_TOP = H - 5.0;   // 55.0

// ------------------------------ WEMOS + RELAY SHIELD -------------------------
// MEASURE / TUNE: D1 mini 34.2 x 25.6; relay shield ~ same footprint.
STACK_X = 34.2;      // long side (X)
STACK_Y = 25.6;      // short side (Y)
STACK_CY = 40.0;     // stack centre Y; USB-C and relay terminal face +X here
STACK_FRONT = STACK_CY - STACK_Y / 2;   // 27.2
STACK_REAR = STACK_CY + STACK_Y / 2;    // 52.8
STACK_HALF_X = STACK_X / 2;             // 17.1

WEMOS_PCB_T = 1.6;
HEADER_GAP = 9.5;    // MEASURE: gap between top of Wemos PCB and bottom of shield PCB
SHIELD_PCB_T = 1.6;
RELAY_H = 15.5;      // JQC-3FF body height above shield
TERM_H = 10.5;       // green 3-pin terminal block height above shield

Z_WEMOS_BOTTOM = Z_DECK;                            // 17.6
Z_WEMOS_TOP = Z_WEMOS_BOTTOM + WEMOS_PCB_T;         // 19.2
Z_SHIELD_BOTTOM = Z_WEMOS_TOP + HEADER_GAP;         // 28.7
Z_SHIELD_TOP = Z_SHIELD_BOTTOM + SHIELD_PCB_T;      // 30.3
Z_RELAY_TOP = Z_SHIELD_TOP + RELAY_H;               // 45.8
Z_TERM_TOP = Z_SHIELD_TOP + TERM_H;                 // 40.8

// Side wall openings on +X wall (same short edge of the stack, as in photos)
USB_OPEN_W = 14.0;    // along Y
USB_OPEN_H = 9.2;     // along Z
USB_OPEN_Z = Z_WEMOS_TOP + 1.7;     // 20.9 -> 16.3 .. 25.5

TERM_OPEN_W = 23.0;   // along Y: 3-pole terminal + wire / screwdriver room
TERM_OPEN_H = 13.6;   // along Z
TERM_OPEN_Z = Z_SHIELD_TOP + TERM_H / 2;   // 35.55 -> 28.75 .. 42.35

// Top ventilation slots over the relay, kept left of the mains terminal zone
VENT_XS = [-12.0, -6.0, 0.0, 6.0];
VENT_W = 2.2;
VENT_LEN = 18.0;
VENT_CY = 39.0;

// ------------------------------ STACK CAPTURE RAILS --------------------------
// Longitudinal lips over the short edges of the Wemos PCB. They hold the stack
// down; the +X rail is split so the USB-C plug can enter.
RAIL_Z_LIP = Z_WEMOS_TOP + 0.30;    // underside of lip (0.3 above Wemos PCB)
RAIL_Z_TOP = RAIL_Z_LIP + 0.65;
RAIL_OVERLAP = 0.60;                // how far the lip covers the PCB edge
RAIL_POST_GAP = 0.35;               // clearance between PCB edge and post
RAIL_POST_T = 2.0;
RAIL_FRONT_Y0 = STACK_FRONT - 1.2;  // 26.0
RAIL_REAR_Y1 = STACK_REAR - 0.3;    // 52.5
RAIL_R_FRONT_Y1 = STACK_CY - 7.0;   // 33.0
RAIL_R_REAR_Y0 = STACK_CY + 7.0;    // 47.0
STOP_T = 1.2;                       // rear end stop behind the stack
STOP_HALF_X = 16.5;
STOP_Z_TOP = Z_WEMOS_TOP + 1.0;

// ------------------------------ DIN SHIELD SLOT ------------------------------
// A cut piece of TS35/7.5 rail (35 mm profile width x 7.5 mm deep) slides in
// from the rear, below the Wemos board deck, and stops at TUN_Y0.
// Recommended cut length 25..30 mm; maximum ~39 mm.
TUN_HALF_W = (35.0 + 1.2) / 2;   // 18.1 -> 0.6 clearance per side
TUN_Z0 = 6.6;
TUN_Z1 = 14.8;                   // 8.2 high -> 0.7 clearance over 7.5 rail
TUN_Y0 = 20.0;                   // front stop of tunnel
TUN_Y1 = BODY_Y1;                // open at rear, closed by rear cover

// ------------------------------ SENSOR / FRONT COVER -------------------------
// RCWL-0515 nominal 17 x 24 mm, mounted upright, component side facing front.
// SENSOR_X is shifted 1.5 mm left so the 3-pin Dupont connectors have room.
SENSOR_W = 17.2;      // MEASURE / TUNE
SENSOR_H = 24.2;      // MEASURE / TUNE
SENSOR_CLEAR = 0.9;
PIN_W = SENSOR_W + 2 * SENSOR_CLEAR;    // 19.0
PIN_H = SENSOR_H + 2 * SENSOR_CLEAR;    // 26.0
POCKET_WALL = 1.4;
POUT_W = PIN_W + 2 * POCKET_WALL;       // 21.8
POUT_H = PIN_H + 2 * POCKET_WALL;       // 28.8
SENSOR_X = -1.5;
SENSOR_Z = 41.5;

RADOME_FLOOR = 1.2;       // pocket floor = plastic thickness before recess
POCKET_Y0 = RADOME_FLOOR; // 1.2 (back face of radome)
POCKET_Y1 = 7.4;          // rear mouth of pocket (protrudes into body)
STANDOFF_H = 1.0;         // 4 corner pads keep SMD parts 1 mm off radome
STANDOFF_SIZE = 2.0;
NIB_Y0 = 4.3;             // behind the seated sensor PCB (2.2 + 1.8 = 4.0)
NIB_Y1 = 5.3;
NIB_DEPTH = 0.95;         // gentle snap fit
NIB_LEN = 8.0;

WIN_W = 15.2;             // visible radar window in front face
WIN_H = 22.2;
WIN_RECESS = 0.3;         // 0.3 mm deep cosmetic recess -> 0.9 mm radome
WIN_RADIUS = 2.0;

// ------------------------------ DIN RAIL CLIP (REAR) -------------------------
// Standard TS35/7.5 top-hat rail, oriented horizontally along X.
DIN_W = 35.0;
DIN_D = 7.5;
DIN_T = 1.0;
DIN_CLR = 0.9;            // clearance between rail flange tip and clip arm
DIN_OVERLAP = 1.4;        // how far catch lips overlap behind the flange
DIN_ARM_T = 2.4;
CLIP_W = 16.0;
CLIP_AF = 8.0;            // rail flange front plane above rear cover face
CLIP_AB = CLIP_AF - DIN_T;  // flange back plane = 7.0
CLIP_ARM_IN = DIN_W / 2 + DIN_CLR;          // 18.4
CLIP_ARM_OUT = CLIP_ARM_IN + DIN_ARM_T;     // 20.8
CLIP_LIP_IN = DIN_W / 2 - DIN_OVERLAP;      // 16.1
CLIP_LIP_T = 1.2;
CLIP_HOOK_LEN = 9.0;
LATCH_FINGER_XS = [-4.2, 4.2];
LATCH_FINGER_W = 3.2;
LATCH_FINGER_T = 1.5;
LATCH_LEN = 9.4;
LATCH_RAMP_Y = 8.9;
LATCH_TAB_Y0 = 8.4;
LATCH_TAB_Y1 = 10.2;
LATCH_TAB_T = 1.0;

// =============================================================================
//  HELPERS
// =============================================================================

module rrect2d(w, h, r) {
    if (r > 0.01) {
        rr = min(r, min(w, h) / 2);
        hull() {
            for (sx = [-1, 1], sy = [-1, 1])
                translate([sx * (w / 2 - rr), sy * (h / 2 - rr)])
                    circle(r = rr);
        }
    } else {
        square([w, h], center = true);
    }
}

// 2D profile drawn in (X, Z), extruded from y0 to y1.
module extrude_xz_y(y0, y1) {
    translate([0, y1, 0]) rotate([90, 0, 0])
        linear_extrude(height = y1 - y0) children();
}

// 2D profile drawn in local (u, v) = (-Z, Y), extruded along +X.
// Use: translate([x0,0,0]) rotate([0,90,0]) linear_extrude(h) shape
// where local u = 16.1..20.8 maps to global Z = -16.1..-20.8.

module cyl_y(x, z, r, y0, y1) {
    translate([x, y0, z]) rotate([-90, 0, 0])
        cylinder(h = y1 - y0, r = r);
}

// Rounded cut-out through a side wall along X.
// wy = size along Y, hz = size along Z, centred at (yc, zc).
module side_cut_x(x0, x1, yc, zc, wy, hz, r) {
    translate([x0, yc, zc]) rotate([0, 90, 0])
        linear_extrude(height = x1 - x0)
            rrect2d(hz, wy, r);
}

// =============================================================================
//  FRONT COVER
// =============================================================================
module front_cover() {
    union() {
        difference() {
            union() {
                // front plate (outer face at y = 0)
                extrude_xz_y(0, COVER_T)
                    translate([0, H / 2]) rrect2d(W, H, R_OUT);

                // sensor pocket walls (protrude into the body cavity)
                extrude_xz_y(POCKET_Y0, POCKET_Y1)
                    translate([SENSOR_X, SENSOR_Z])
                        rrect2d(POUT_W, POUT_H, 1.6);
            }

            // sensor pocket cavity (open to the rear)
            extrude_xz_y(RADOME_FLOOR, POCKET_Y1 + 1.0)
                translate([SENSOR_X, SENSOR_Z])
                    rrect2d(PIN_W, PIN_H, 1.0);

            // shallow cosmetic radar window recess (leaves 0.9 mm radome)
            extrude_xz_y(-0.5, WIN_RECESS)
                translate([SENSOR_X, SENSOR_Z])
                    rrect2d(WIN_W, WIN_H, WIN_RADIUS);

            // screw clearance holes and counterbores
            for (sx = [-1, 1], sz = [0, 1]) {
                bx = sx * X_BOSS;
                bz = (sz == 0) ? Z_BOSS_BOT : Z_BOSS_TOP;
                cyl_y(bx, bz, SCREW_D / 2, -1.0, COVER_T + 1.0);
                cyl_y(bx, bz, CBORE_D / 2, -1.0, CBORE_DEPTH);
            }

            // engraved label on the front (0.4 mm deep)
            translate([0, 0.45, 14.0]) rotate([90, 0, 0])
                linear_extrude(height = 0.45)
                    text("RCWL-0515", size = 4.0, halign = "center",
                         valign = "center", font = "Liberation Sans:style=Bold");
        }

        // four corner stand-off pads behind the sensor PCB (sit on radome floor)
        for (sx = [-1, 1], sz = [-1, 1])
            translate([
                SENSOR_X + sx * (SENSOR_W / 2 - STANDOFF_SIZE / 2) - STANDOFF_SIZE / 2,
                RADOME_FLOOR,
                SENSOR_Z + sz * (SENSOR_H / 2 - STANDOFF_SIZE / 2) - STANDOFF_SIZE / 2
            ])
                cube([STANDOFF_SIZE, STANDOFF_H, STANDOFF_SIZE]);

        // snap-fit nibs behind the sensor PCB (added after the cavity cut)
        for (sx = [-1, 1]) {
            translate([
                SENSOR_X + sx * (PIN_W / 2 - NIB_DEPTH / 2) - NIB_DEPTH / 2,
                NIB_Y0,
                SENSOR_Z - NIB_LEN / 2
            ]) cube([NIB_DEPTH, NIB_Y1 - NIB_Y0, NIB_LEN]);
        }
        for (sz = [-1, 1]) {
            translate([
                SENSOR_X - NIB_LEN / 2,
                NIB_Y0,
                SENSOR_Z + sz * (PIN_H / 2 - NIB_DEPTH / 2) - NIB_DEPTH / 2
            ]) cube([NIB_LEN, NIB_Y1 - NIB_Y0, NIB_DEPTH]);
        }
    }
}

// =============================================================================
//  MAIN BODY
// =============================================================================

// X-Z cross-section of body: rounded outer shell, solid plinth to deck level.
module body_profile2d() {
    // outer shell
    difference() {
        translate([0, H / 2]) rrect2d(W, H, R_OUT);
        translate([0, H / 2]) rrect2d(INNER_W, INNER_H, R_IN);
    }
    // solid plinth from inner floor up to Z_DECK
    intersection() {
        translate([0, H / 2]) rrect2d(INNER_W, INNER_H, R_IN);
        translate([-W, -H]) square([2 * W, Z_DECK + H]);
    }
}

// One capture rail cross-section on the +X side, in (X, Z).
module rail_profile_right() {
    // vertical post merged into the deck
    translate([STACK_HALF_X + RAIL_POST_GAP, Z_DECK - 0.4])
        square([RAIL_POST_T, RAIL_Z_TOP - (Z_DECK - 0.4)]);
    // inward lip over the Wemos PCB edge
    translate([STACK_HALF_X - RAIL_OVERLAP, RAIL_Z_LIP])
        square([RAIL_OVERLAP + RAIL_POST_GAP + RAIL_POST_T,
               RAIL_Z_TOP - RAIL_Z_LIP]);
}

module main_body() {
    difference() {
        union() {
            // tube shell + solid plinth
            extrude_xz_y(BODY_Y0, BODY_Y1) body_profile2d();

            // four screw bosses running the full body length
            for (sx = [-1, 1], sz = [0, 1])
                cyl_y(sx * X_BOSS,
                      (sz == 0) ? Z_BOSS_BOT : Z_BOSS_TOP,
                      R_BOSS, BODY_Y0, BODY_Y1);

            // PCB capture rails: full left rail, split right rail (USB gap)
            extrude_xz_y(RAIL_FRONT_Y0, RAIL_REAR_Y1)
                mirror([1, 0, 0]) rail_profile_right();
            extrude_xz_y(RAIL_FRONT_Y0, RAIL_R_FRONT_Y1) rail_profile_right();
            extrude_xz_y(RAIL_R_REAR_Y0, RAIL_REAR_Y1) rail_profile_right();

            // rear end stop for the stack
            translate([-STOP_HALF_X, STACK_REAR, Z_DECK - 0.2])
                cube([2 * STOP_HALF_X, STOP_T, STOP_Z_TOP - (Z_DECK - 0.2)]);
        }

        // screw pilot holes (through, so both covers can use the same boss)
        for (sx = [-1, 1], sz = [0, 1])
            cyl_y(sx * X_BOSS,
                  (sz == 0) ? Z_BOSS_BOT : Z_BOSS_TOP,
                  PILOT_D / 2, BODY_Y0 - 1.0, BODY_Y1 + 1.0);

        // DIN-rail shield tunnel: 36.2 x 8.2, open at the rear
        translate([-TUN_HALF_W, TUN_Y0, TUN_Z0])
            cube([2 * TUN_HALF_W, (TUN_Y1 - TUN_Y0) + 1.0, TUN_Z1 - TUN_Z0]);

        // right side windows: USB-C (lower) and relay terminal (upper)
        side_cut_x(W / 2 - T - 1.0, W / 2 + 1.0,
                   STACK_CY, USB_OPEN_Z,
                   USB_OPEN_W, USB_OPEN_H, 3.0);
        side_cut_x(W / 2 - T - 1.0, W / 2 + 1.0,
                   STACK_CY, TERM_OPEN_Z,
                   TERM_OPEN_W, TERM_OPEN_H, 2.0);

        // top ventilation slots
        for (vx = VENT_XS)
            translate([vx, VENT_CY, INNER_ROOF - 1.0])
                linear_extrude(height = T + 2.0)
                    rrect2d(VENT_W, VENT_LEN, VENT_W / 2);
    }
}

// =============================================================================
//  REAR COVER + DIN RAIL CLIP
// =============================================================================
module din_clip(r0) {
    // fixed top hook (z positive)
    translate([-CLIP_W / 2, r0, CLIP_ARM_IN])
        cube([CLIP_W, CLIP_HOOK_LEN, CLIP_ARM_OUT - CLIP_ARM_IN]);
    translate([-CLIP_W / 2, r0 + CLIP_AB - CLIP_LIP_T, CLIP_LIP_IN])
        cube([CLIP_W, CLIP_LIP_T, CLIP_ARM_OUT - CLIP_LIP_IN]);

    // two flexible latch fingers (z negative)
    for (fx = LATCH_FINGER_XS) {
        // leaf spring
        translate([fx - LATCH_FINGER_W / 2, r0, -CLIP_ARM_OUT])
            cube([LATCH_FINGER_W, LATCH_LEN, LATCH_FINGER_T]);

        // nose with 45-degree-ish lead-in ramp (catch behind lower flange)
        translate([fx - LATCH_FINGER_W / 2, 0, 0])
            rotate([0, 90, 0])
                linear_extrude(height = LATCH_FINGER_W)
                    polygon(points = [
                        [CLIP_ARM_OUT, r0 + CLIP_AB - CLIP_LIP_T],
                        [CLIP_LIP_IN,  r0 + CLIP_AB - CLIP_LIP_T],
                        [CLIP_LIP_IN,  r0 + CLIP_AB],
                        [CLIP_ARM_OUT, r0 + LATCH_RAMP_Y]
                    ]);

        // finger press tab, sticks out beyond the rail (outer side)
        translate([fx - LATCH_FINGER_W / 2, r0 + LATCH_TAB_Y0,
                   -CLIP_ARM_OUT - LATCH_TAB_T])
            cube([LATCH_FINGER_W, LATCH_TAB_Y1 - LATCH_TAB_Y0,
                  LATCH_TAB_T + 0.5]);
    }
}

module rear_cover() {
    difference() {
        union() {
            // flat lid (inner face flat for support-free printing)
            extrude_xz_y(REAR_Y0, REAR_Y1)
                translate([0, H / 2]) rrect2d(W, H, R_OUT);

            // integrated DIN-rail clip on the outer face (centred on cover)
            translate([0, 0, H / 2]) din_clip(REAR_Y1);
        }

        // screw clearance holes and counterbores from the outer face
        for (sx = [-1, 1], sz = [0, 1]) {
            bx = sx * X_BOSS;
            bz = (sz == 0) ? Z_BOSS_BOT : Z_BOSS_TOP;
            cyl_y(bx, bz, SCREW_D / 2, REAR_Y0 - 1.0, REAR_Y1 + 1.0);
            cyl_y(bx, bz, CBORE_D / 2, REAR_Y1 - CBORE_DEPTH, REAR_Y1 + 1.0);
        }
    }
}

// =============================================================================
//  PRINT ORIENTATION
//  All three parts are designed to print WITHOUT supports:
//    front cover - outer face down, pocket/rim pointing up
//    main body   - front face down, tube axis vertical (Y -> build Z)
//    rear cover  - inner face down, DIN clip pointing up
// =============================================================================
module orient_for_print(y_bottom) {
    translate([0, H / 2, -y_bottom]) rotate([90, 0, 0]) children();
}

module front_cover_print() { orient_for_print(0) front_cover(); }
module main_body_print()   { orient_for_print(BODY_Y0) main_body(); }
module rear_cover_print()  { orient_for_print(REAR_Y0) rear_cover(); }

// =============================================================================
//  OUTPUT SELECTOR
// =============================================================================
if (part == "assembly") {
    color("#3f8fbf") front_cover();
    color("#d9dde0") main_body();
    color("#3f8fbf") rear_cover();
} else if (part == "front_cover") {
    front_cover();
} else if (part == "main_body") {
    main_body();
} else if (part == "rear_cover") {
    rear_cover();
} else if (part == "print_front") {
    front_cover_print();
} else if (part == "print_body") {
    main_body_print();
} else if (part == "print_rear") {
    rear_cover_print();
} else {
    assert(false, "Unknown part. Use assembly, front_cover, main_body, rear_cover, print_front, print_body, print_rear");
}
