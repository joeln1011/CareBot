/*
  REFERENCE-FAITHFUL PILL DISPENSER ENCLOSURE
  OpenSCAD parametric concept based ONLY on the uploaded exploded-view reference.

  View modes:
    view_mode = "assembled";  // default
    view_mode = "exploded";
    view_mode = "print";      // printable components laid out separately

  The reference depicts:
    - thin rounded/octagonal top lid
    - upper plate carrying three cylindrical dispensing pods
    - tall faceted/octagonal main enclosure
    - separate side display panel and round pushbutton
    - angled transfer chute/neck
    - lower open-front collection-cup base

  Dimensions are inferred from the image because no scale was supplied.
  Measure components and revise parameters before printing.
*/

$fn = 72;

// ---------------- VIEW CONTROL ----------------
view_mode = "assembled"; // "assembled", "exploded", "print"

// ---------------- GLOBAL DIMENSIONS (mm) ----------------
body_w = 112;
body_d = 105;
body_h = 132;
body_sides = 8;
body_wall = 3;

lid_w = 116;
lid_d = 109;
lid_t = 4;

pod_count = 3;                 // reference image visibly shows three pods
pod_d = 34;
pod_h = 34;
pod_wall = 2.2;
pod_spacing = 37;
pod_plate_w = 105;
pod_plate_d = 94;
pod_plate_t = 4;

chute_top_w = 35;
chute_top_d = 30;
chute_bottom_w = 52;
chute_bottom_d = 42;
chute_h = 48;
chute_wall = 3;

base_w = 116;
base_d = 108;
base_h = 58;
base_wall = 3;
cup_open_w = 82;
cup_open_h = 37;

display_w = 22;
display_h = 30;
display_t = 3;
button_d = 12;
button_len = 12;

// Exploded vertical spacing
explode_lid_gap = 25;
explode_pod_gap = 30;
explode_body_gap = 28;
explode_chute_gap = 28;
explode_base_gap = 24;

// Print-layout spacing
layout_gap = 18;

// ---------------- HELPERS ----------------
module faceted_prism(w,d,h,n=8) {
    // Regular polygon scaled to approximate a rounded/octagonal appliance shell.
    cylinder(d=min(w,d), h=h, $fn=n);
}

module oct_shell(w,d,h,wall,n=8) {
    difference() {
        scale([w/min(w,d), d/min(w,d), 1])
            cylinder(d=min(w,d), h=h, $fn=n);
        translate([0,0,wall])
            scale([(w-2*wall)/min(w,d), (d-2*wall)/min(w,d), 1])
                cylinder(d=min(w,d)-2*wall, h=h+0.4, $fn=n);
    }
}

module rounded_lid() {
    // thin octagonal lid matching the reference silhouette
    linear_extrude(height=lid_t)
        offset(r=5)
            offset(delta=-5)
                circle(d= min(lid_w,lid_d), $fn=8);
}

function pod_x(i) = (i==0 ? -pod_spacing/2 : (i==1 ? pod_spacing/2 : 0));
function pod_y(i) = (i==2 ? pod_spacing/2 : -pod_spacing/3);

// ---------------- TOP DISPENSING PODS ----------------
module one_pod() {
    difference() {
        cylinder(d=pod_d,h=pod_h);
        translate([0,0,pod_wall])
            cylinder(d=pod_d-2*pod_wall,h=pod_h);
        // small lower outlet slot toward center of pod carrier
        translate([-7,-pod_d/2-0.2,4])
            cube([14,8,10]);
    }
    // internal rotor axle boss, visible in cup
    translate([0,0,4])
        cylinder(d=7,h=pod_h-8);
}

module pod_carrier() {
    difference() {
        linear_extrude(height=pod_plate_t)
            offset(r=5)
                offset(delta=-5)
                    square([pod_plate_w,pod_plate_d],center=true);
        for(i=[0:pod_count-1])
            translate([pod_x(i),pod_y(i),-0.2])
                cylinder(d=pod_d+2,h=pod_plate_t+0.4);
        // corner fastening holes
        for(x=[-44,44],y=[-38,38])
            translate([x,y,-0.2]) cylinder(d=3.2,h=pod_plate_t+0.4);
    }
}

module pod_rotor() {
    difference() {
        cylinder(d=pod_d-5,h=2.5);
        translate([0,0,-0.2]) cylinder(d=5.2,h=3);
        // radial dispensing notch
        translate([-6,-(pod_d-5)/2-0.5,-0.2])
            cube([12,12,3]);
    }
}

module pod_group() {
    color("silver") pod_carrier();
    for(i=[0:pod_count-1]) {
        translate([pod_x(i),pod_y(i),pod_plate_t])
            color("teal") one_pod();
        translate([pod_x(i),pod_y(i),pod_plate_t+2])
            color("darkcyan") pod_rotor();
    }
}

// ---------------- MAIN ENCLOSURE ----------------
module main_body() {
    difference() {
        oct_shell(body_w,body_d,body_h,body_wall,body_sides);

        // open top for pod carrier
        translate([0,0,body_h-8])
            cylinder(d= min(body_w,body_d)-12,h=12,$fn=body_sides);

        // front display aperture; front is negative Y
        translate([0,-body_d/2-0.2,body_h*0.68])
            cube([display_w+2,body_wall+1,display_h+2],center=true);

        // round button aperture below display
        translate([0,-body_d/2-0.2,body_h*0.43])
            rotate([90,0,0])
                cylinder(d=button_d+0.8,h=body_wall+2,center=true);

        // lower opening for chute connection
        translate([0,0,-0.2])
            cube([chute_top_w+4,chute_top_d+4,12],center=true);
    }
}

module display_insert() {
    // Separate rectangular display bezel/insert
    difference() {
        cube([display_w+8,display_t,display_h+8],center=true);
        cube([display_w,display_t+1,display_h],center=true);
    }
}

module push_button() {
    // Separate cylindrical button cap and stem
    union() {
        cylinder(d=button_d,h=2);
        translate([0,0,2])
            cylinder(d=button_d-2,h=button_len);
    }
}

// ---------------- ANGLED TRANSFER CHUTE ----------------
module angled_chute() {
    // Tapered angled hollow chute between main body and lower cup base.
    // Hull creates a smooth, printable transition between upper and lower collars.
    difference() {
        hull() {
            translate([0,0,chute_h-5])
                cube([chute_top_w,chute_top_d,8],center=true);
            translate([0,-17,5])
                cube([chute_bottom_w,chute_bottom_d,8],center=true);
        }
        hull() {
            translate([0,0,chute_h-5])
                cube([chute_top_w-2*chute_wall,
                      chute_top_d-2*chute_wall,9],center=true);
            translate([0,-17,5])
                cube([chute_bottom_w-2*chute_wall,
                      chute_bottom_d-2*chute_wall,9],center=true);
        }
    }
}

// ---------------- LOWER COLLECTION BASE ----------------
module lower_base() {
    difference() {
        // lower cup-like housing
        oct_shell(base_w,base_d,base_h,base_wall,8);

        // large open front access / collection-cup mouth
        translate([0,-base_d/2-0.2,base_h*0.55])
            cube([cup_open_w,base_wall+2,cup_open_h],center=true);

        // top opening receives chute
        translate([0,0,base_h-4])
            cylinder(d=chute_bottom_w+5,h=10,$fn=8);
    }

    // internal sloped collection floor, angled toward open front
    hull() {
        translate([0,10,base_wall+3])
            cube([base_w-2*base_wall,4,3],center=true);
        translate([0,-base_d/2+10,base_wall+3])
            cube([base_w-2*base_wall,4,3],center=true);
    }
}

// ---------------- ASSEMBLY POSITIONING ----------------
module assembled_view() {
    color("lightgray") lower_base();

    // chute sits on the lower base
    translate([0,0,base_h-3])
        color("dimgray") angled_chute();

    // main enclosure above chute
    translate([0,0,base_h+chute_h-4])
        color("gainsboro") main_body();

    // pod cluster on top of main body
    translate([0,0,base_h+chute_h-4+body_h-5])
        pod_group();

    // top lid
    translate([0,0,base_h+chute_h-4+body_h+pod_h+pod_plate_t-3])
        color("teal") rounded_lid();

    // side display and pushbutton as separate visual inserts
    translate([0,-body_d/2-2,base_h+chute_h-4+body_h*0.68])
        color("silver") display_insert();
    translate([0,-body_d/2-5,base_h+chute_h-4+body_h*0.43])
        rotate([90,0,0]) color("black") push_button();
}

module exploded_view() {
    // Vertical exploded stack following the exact reference order:
    // lid -> pod cluster -> main body + side controls -> angled chute -> lower base.
    color("teal")
        translate([0,0,base_h+chute_h+body_h+pod_h+pod_plate_t+
                       explode_lid_gap+explode_pod_gap])
            rounded_lid();

    translate([0,0,base_h+chute_h+body_h+explode_pod_gap])
        pod_group();

    translate([0,0,base_h+chute_h+explode_body_gap])
        color("gainsboro") main_body();

    // exploded side components offset to the right of main body
    translate([body_w/2+15,-body_d/2,base_h+chute_h+explode_body_gap+body_h*0.68])
        color("silver") display_insert();
    translate([body_w/2+30,-body_d/2-3,base_h+chute_h+explode_body_gap+body_h*0.43])
        rotate([90,0,0]) color("black") push_button();

    translate([0,0,base_h+explode_chute_gap])
        color("dimgray") angled_chute();

    color("lightgray") lower_base();
}

module print_layout_view() {
    // Each printable item is separated and placed flat on the build plane.
    // Export each part by selecting it in this section or using the part toggles.
    translate([-145,80,0]) lower_base();
    translate([0,80,0]) main_body();
    translate([145,80,0]) angled_chute();

    translate([-105,-65,0]) pod_carrier();
    for(i=[0:pod_count-1])
        translate([-105+pod_x(i)+65,-65+pod_y(i),0])
            one_pod();

    translate([45,-65,0]) rounded_lid();
    translate([110,-65,0]) pod_rotor();
    translate([155,-65,0]) display_insert();
    translate([195,-65,0]) push_button();
}

// ---------------- DEFAULT VIEW ----------------
if (view_mode == "assembled") {
    assembled_view();
} else if (view_mode == "exploded") {
    exploded_view();
} else if (view_mode == "print") {
    print_layout_view();
} else {
    assembled_view();
}
