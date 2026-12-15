/*
 FOUR-CHANNEL PILL DISPENSER - reference-inspired OpenSCAD model
 Based on the user's photos:
 - compact rounded/octagonal vertical enclosure
 - four small round rotary dispensing cups grouped on an upper carrier
 - removable top cover
 - front display/button openings
 - internal common collection funnel/chute
 - removable collection cup in lower base

 Four 28BYJ-48 stepper motors are represented as envelopes beneath the four rotors.
 This is a concept/fit-check model. Dimensions and mechanisms must be measured,
 refined and tested with dummy pills before any real medication use.
*/

$fn = 72;

// ---------- USER PARAMETERS (mm) ----------
module_count = 4;
pod_d = 58;                 // outer diameter of each small dispenser pod
pod_h = 38;
pod_wall = 2.2;
pod_spacing = 64;           // spacing in 2x2 pod arrangement
rotor_d = 49;
rotor_t = 3;
shaft_d = 5.2;              // verify coupler/shaft dimensions
pod_outlet_w = 18;
pod_outlet_h = 13;

body_w = 170;               // rounded-square/octagonal body width
body_d = 170;
body_h = 175;
body_corner = 22;
body_wall = 3;
top_cover_t = 5;
pod_carrier_t = 5;

base_h = 42;
collection_cup_d = 66;
collection_cup_h = 48;
collection_cup_wall = 2.4;

display_w = 55;
display_h = 30;
button_d = 16;

motor_body_w = 28.5;        // approximate 28BYJ-48 envelope; measure actual motor
motor_body_h = 19;
motor_mount_w = 42;
motor_mount_h = 29;

show_enclosure = true;
show_top_cover = true;
show_pods = true;
show_rotors = true;
show_motor_envelopes = true;
show_funnel = true;
show_collection_cup = true;
exploded_view = false;
print_parts_layout = false;

// ---------- GEOMETRY HELPERS ----------
module rounded_prism(w,d,h,r) {
    linear_extrude(height=h)
        offset(r=r)
            square([w-2*r,d-2*r],center=true);
}

function pod_x(i) = (i%2==0 ? -pod_spacing/2 : pod_spacing/2);
function pod_y(i) = (i<2 ? -pod_spacing/2 : pod_spacing/2);

module hollow_round_pod() {
    difference() {
        cylinder(d=pod_d,h=pod_h);
        translate([0,0,-0.2])
            cylinder(d=pod_d-2*pod_wall,h=pod_h+0.4);
        // side outlet points toward the central collection funnel
        translate([-pod_outlet_w/2,-pod_d/2-0.5,4])
            cube([pod_outlet_w,14,pod_outlet_h]);
    }
    // two mounting tabs with screw holes
    for (sx=[-1,1]) {
        translate([sx*(pod_d/2+3),0,3])
            difference() {
                cube([10,18,5],center=true);
                cylinder(d=3.2,h=6,center=true);
            }
    }
}

module pod_rotor() {
    difference() {
        cylinder(d=rotor_d,h=rotor_t);
        translate([0,0,-0.2]) cylinder(d=shaft_d,h=rotor_t+0.4);
        // single pill-transfer pocket/notch
        translate([-pod_outlet_w/2,-rotor_d/2-0.5,-0.2])
            cube([pod_outlet_w,18,rotor_t+0.4]);
    }
    // central raised hub
    translate([0,0,rotor_t])
        difference() {
            cylinder(d=13,h=7);
            translate([0,0,-0.2]) cylinder(d=shaft_d,h=7.4);
        }
}

module pod_fixed_floor() {
    difference() {
        cylinder(d=pod_d+2,h=4);
        translate([0,0,-0.2]) cylinder(d=shaft_d+2,h=4.4);
        translate([-pod_outlet_w/2,-pod_d/2-2,-0.2])
            cube([pod_outlet_w,20,4.4]);
        for (a=[0:90:270])
            rotate([0,0,a])
                translate([pod_d/2-4,0,-0.2])
                    cylinder(d=3.2,h=4.4);
    }
}

module motor_mount() {
    difference() {
        rounded_prism(motor_mount_w,motor_mount_w,motor_mount_h,4);
        translate([0,0,5])
            cube([motor_body_w+1,motor_body_w+1,motor_body_h+3],center=true);
        translate([0,0,motor_mount_h-7])
            cylinder(d=9,h=16,center=true);
        translate([0,motor_mount_w/2,7])
            cube([12,16,13],center=true); // cable exit
        for (x=[-15,15],y=[-15,15])
            translate([x,y,-0.2]) cylinder(d=3.2,h=motor_mount_h+0.4);
    }
}

module one_pod(explode=false) {
    // Pod floor, rotor, cup and lid are separated vertically in exploded mode.
    color("DarkTurquoise")
        pod_fixed_floor();

    color("Turquoise")
        translate([0,0,4+(explode?10:0)])
            pod_rotor();

    color("MediumTurquoise")
        translate([0,0,7+rotor_t+(explode?22:0)])
            hollow_round_pod();

    color("DarkTurquoise")
        translate([0,0,7+rotor_t+pod_h+(explode?34:0)])
            difference() {
                cylinder(d=pod_d,h=3);
                translate([0,0,-0.2]) cylinder(d=6,h=3.4);
            }
}

// ---------- POD CARRIER ----------
module pod_carrier() {
    difference() {
        rounded_prism(body_w-18,body_d-18,pod_carrier_t,18);
        for (i=[0:module_count-1])
            translate([pod_x(i),pod_y(i),-0.2])
                cylinder(d=pod_d+5,h=pod_carrier_t+0.4);
        // corner mounting holes
        for (x=[-65,65],y=[-65,65])
            translate([x,y,-0.2]) cylinder(d=3.2,h=pod_carrier_t+0.4);
    }
}

// ---------- ENCLOSURE BODY ----------
module enclosure_shell() {
    difference() {
        rounded_prism(body_w,body_d,body_h,body_corner);
        translate([0,0,body_wall])
            rounded_prism(body_w-2*body_wall,body_d-2*body_wall,
                          body_h,body_corner-body_wall);

        // top opening
        translate([0,0,body_h-10])
            rounded_prism(body_w-14,body_d-14,20,18);

        // front display window and pushbutton hole (front is -Y)
        translate([0,-body_d/2-0.5,body_h-45])
            cube([display_w,body_wall+2,display_h],center=true);
        translate([48,-body_d/2-0.5,body_h-45])
            rotate([90,0,0]) cylinder(d=button_d,h=body_wall+3,center=true);

        // large lower access opening for removable cup
        translate([0,-body_d/2-0.5,base_h+20])
            cube([82,body_wall+3,42],center=true);
    }
    // internal ledge supporting the pod carrier
    translate([0,0,body_h-38])
        difference() {
            rounded_prism(body_w-12,body_d-12,5,16);
            rounded_prism(body_w-28,body_d-28,6,12);
        }
}

// ---------- SHARED FUNNEL AND CHUTES ----------
module central_funnel() {
    // funnel under four pod outlets, leading to a single central throat
    difference() {
        hull() {
            for (x=[-pod_spacing/2,pod_spacing/2],
                 y=[-pod_spacing/2,pod_spacing/2])
                translate([x,y,0])
                    cylinder(d=31,h=3);
            translate([0,0,-35])
                cylinder(d=42,h=3);
        }
        hull() {
            for (x=[-pod_spacing/2,pod_spacing/2],
                 y=[-pod_spacing/2,pod_spacing/2])
                translate([x,y,-0.2])
                    cylinder(d=26,h=3.4);
            translate([0,0,-35.2])
                cylinder(d=35,h=3.4);
        }
    }
    // short outlet neck
    translate([0,0,-43])
        difference() {
            cylinder(d=42,h=12);
            translate([0,0,-0.2]) cylinder(d=34,h=12.4);
        }
}

module collection_cup() {
    difference() {
        cylinder(d=collection_cup_d,h=collection_cup_h);
        translate([0,0,collection_cup_wall])
            cylinder(d=collection_cup_d-2*collection_cup_wall,
                     h=collection_cup_h);
    }
    translate([0,0,collection_cup_h-2])
        difference() {
            cylinder(d=collection_cup_d+4,h=3);
            translate([0,0,-0.2])
                cylinder(d=collection_cup_d-2*collection_cup_wall,h=3.4);
        }
}

// ---------- FRONT DISPLAY / BUTTON BEZEL ----------
module front_bezel() {
    difference() {
        rounded_prism(76,5,48,5);
        translate([0,0,8]) cube([display_w+2,8,display_h+2],center=true);
        translate([25,0,-12])
            rotate([90,0,0]) cylinder(d=button_d+1,h=8,center=true);
    }
}

// ---------- COMPLETE ASSEMBLY ----------
module assembled() {
    if(show_enclosure)
        color("WhiteSmoke") enclosure_shell();

    // Four pods on removable carrier plate, grouped like reference photo
    translate([0,0,body_h-33])
        color("Gainsboro") pod_carrier();

    if(show_pods) {
        for (i=[0:module_count-1])
            translate([pod_x(i),pod_y(i),body_h-28])
                one_pod(exploded_view);
    }

    if(show_motor_envelopes) {
        for (i=[0:module_count-1])
            translate([pod_x(i),pod_y(i),body_h-66])
                color("DimGray") motor_mount();
    }

    if(show_funnel)
        translate([0,0,body_h-80])
            color("Silver") central_funnel();

    if(show_collection_cup)
        translate([0,0,base_h-collection_cup_h+5])
            color("Turquoise") collection_cup();

    // removable top cover
    if(show_top_cover)
        translate([0,0,body_h+2])
            color("LightSeaGreen")
                rounded_prism(body_w+2,body_d+2,top_cover_t,body_corner+2);

    // front bezel over the display opening
    translate([0,-body_d/2-3,body_h-45])
        color("DimGray") front_bezel();
}

// ---------- EXPLODED / PRINT LAYOUT ----------
module exploded_assembly() {
    // Show body, carrier, pods, top cover and funnel separated vertically.
    if(show_enclosure) color("WhiteSmoke") enclosure_shell();
    translate([0,0,body_h+18]) color("Gainsboro") pod_carrier();
    for (i=[0:module_count-1])
        translate([pod_x(i),pod_y(i),body_h+28])
            one_pod(true);
    translate([0,0,body_h-25]) color("Silver") central_funnel();
    translate([0,0,body_h+70])
        color("LightSeaGreen")
            rounded_prism(body_w+2,body_d+2,top_cover_t,body_corner+2);
    if(show_collection_cup)
        translate([0,0,-collection_cup_h-5])
            color("Turquoise") collection_cup();
}

module print_layout() {
    // Flat sample layout of printable repeated parts. Export parts individually
    // by temporarily enabling only the desired module in this section.
    for (i=[0:3]) {
        translate([i*75,0,0]) pod_rotor();
        translate([i*75,90,0]) pod_fixed_floor();
        translate([i*75,160,0]) motor_mount();
    }
    translate([330,0,0]) pod_carrier();
    translate([330,190,0]) collection_cup();
}

if(print_parts_layout)
    print_layout();
else if(exploded_view)
    exploded_assembly();
else
    assembled();
