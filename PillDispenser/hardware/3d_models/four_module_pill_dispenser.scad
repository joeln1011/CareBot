// Four-module pill dispenser concept for OpenSCAD
// Four independent 28BYJ-48 rotor modules feed one shared rail and cup.
// Dimensions are prototype assumptions; measure actual hardware before printing.
// Use dummy pills only. This is not a validated medication dispenser.

$fn=64;

// ---------- Editable dimensions (mm) ----------
n=4;
spacing=88;
hopper_d=80;
hopper_h=42;
wall=2.4;
rotor_d=70;
rotor_t=3.2;
base_d=82;
base_t=4;
shaft_d=5.2;
outlet_w=20;
outlet_l=24;

station_w=390;
station_d=190;
station_h=190;
rail_w=360;
rail_d=42;
rail_t=3;
cup_d=62;
cup_h=55;

motor_w=28.5;       // approximate 28BYJ-48 envelope; verify yours
motor_h=19;
motor_mount=46;
show_exploded=false;
show_enclosure=true;
show_rail=true;
show_cup=true;
print_layout=false;

function px(i)=(i-(n-1)/2)*spacing;

module hollow_cyl(d,t,h) {
    difference() {
        cylinder(d=d,h=h);
        translate([0,0,-0.2]) cylinder(d=d-2*t,h=h+0.4);
    }
}

module hopper() {
    difference() {
        hollow_cyl(hopper_d,wall,hopper_h);
        // outlet opening faces forward (-Y)
        translate([-outlet_w/2,-hopper_d/2-0.5,-0.2])
            cube([outlet_w,17,15]);
    }
}

module rotor() {
    difference() {
        cylinder(d=rotor_d,h=rotor_t);
        translate([0,0,-0.2]) cylinder(d=shaft_d,h=rotor_t+0.4);
        // single transfer notch
        translate([-outlet_w/2,-rotor_d/2-1,-0.2])
            cube([outlet_w,22,rotor_t+0.4]);
    }
}

module fixed_plate() {
    difference() {
        cylinder(d=base_d,h=base_t);
        translate([0,0,-0.2]) cylinder(d=shaft_d+1,h=base_t+0.4);
        translate([-outlet_w/2,-base_d/2-1,-0.2])
            cube([outlet_w,outlet_l,base_t+0.4]);
        for(a=[45:90:315])
            rotate([0,0,a]) translate([base_d/2-7,0,-0.2])
                cylinder(d=3.2,h=base_t+0.4);
    }
}

module motor_cradle() {
    difference() {
        cube([motor_mount,motor_mount,32],center=true);
        cube([motor_w+1,motor_w+1,motor_h+3],center=true);
        translate([0,0,12]) cylinder(d=9,h=12,center=true);
        translate([0,20,0]) cube([12,16,12],center=true); // wire exit
        for(x=[-16,16],y=[-16,16])
            translate([x,y,-16.2]) cylinder(d=3.2,h=33);
    }
}

module one_module() {
    color("BurlyWood") translate([0,0,0]) motor_cradle();
    color("Silver") translate([0,0,7]) cube([motor_w,motor_w,motor_h],center=true);
    color("Wheat") translate([0,0,19]) fixed_plate();
    color("SandyBrown") translate([0,0,23+(show_exploded?12:0)]) rotor();
    color("Tan") translate([0,0,26+rotor_t+(show_exploded?24:0)]) hopper();
    color("BurlyWood")
        translate([0,0,26+rotor_t+hopper_h+(show_exploded?36:0)])
            difference() {
                cylinder(d=hopper_d,h=3);
                translate([0,0,-0.2]) cylinder(d=6,h=3.4);
            }
}

module shared_rail() {
    // Open trough with a central outlet and tapered funnel below.
    difference() {
        union() {
            translate([0,0,0]) cube([rail_w,rail_d,rail_t],center=true);
            translate([0,rail_d/2-rail_t/2,8]) cube([rail_w,rail_t,16],center=true);
            translate([0,-rail_d/2+rail_t/2,8]) cube([rail_w,rail_t,16],center=true);
            translate([rail_w/2-rail_t/2,0,8]) cube([rail_t,rail_d,16],center=true);
            translate([-rail_w/2+rail_t/2,0,8]) cube([rail_t,rail_d,16],center=true);
        }
        translate([0,0,-10]) cylinder(d=34,h=30,center=true);
    }
    translate([0,0,-17])
        difference() {
            cylinder(d1=52,d2=34,h=18);
            translate([0,0,-0.2]) cylinder(d1=46,d2=28,h=18.4);
        }
}

module collection_cup() {
    difference() {
        cylinder(d=cup_d,h=cup_h);
        translate([0,0,2.4]) cylinder(d=cup_d-4.8,h=cup_h);
    }
}

module enclosure() {
    // Simple open-front, open-top cabinet shell.
    difference() {
        cube([station_w,station_d,station_h],center=true);
        translate([0,4,4])
            cube([station_w-8,station_d-8,station_h+2],center=true);
        translate([0,-station_d/2,0])
            cube([station_w-35,24,station_h-35],center=true);
        translate([0,0,station_h/2])
            cube([station_w-8,station_d-8,22],center=true);
    }
    // lower front ledge
    translate([0,-station_d/2+8,-station_h/2+9])
        cube([station_w-20,16,18],center=true);
    // display bezel at upper front
    translate([0,-station_d/2-1,station_h/2-30])
        difference() {
            cube([125,4,52],center=true);
            cube([100,8,34],center=true);
        }
}

module assembly() {
    if(show_enclosure) color("Peru") enclosure();

    // Four separate modules; outlets face the shared rail.
    for(i=[0:n-1])
        translate([px(i),-34,-station_h/2+42])
            one_module();

    if(show_rail)
        color("BurlyWood")
            translate([0,-station_d/2+35,-station_h/2+32])
                shared_rail();

    if(show_cup)
        color("WhiteSmoke")
            translate([0,-station_d/2+35,-station_h/2+32-17-cup_h])
                collection_cup();

    // TFT screen placeholder
    color("DimGray")
        translate([0,-station_d/2-3,station_h/2-30])
            cube([100,2,34],center=true);
}

module print_layout_view() {
    // Flat component preview: four rotors, four fixed plates, four lids,
    // four motor cradles, plus a cup. Hopper walls are rolled strips.
    for(i=[0:3]) {
        translate([i*92,0,0]) rotor();
        translate([i*92,90,0]) fixed_plate();
        translate([i*92,185,0]) cylinder(d=hopper_d,h=3);
        translate([i*92,280,0]) motor_cradle();
    }
    translate([400,0,0]) collection_cup();
}

if(print_layout) print_layout_view();
else assembly();
