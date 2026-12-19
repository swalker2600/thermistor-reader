/*
	8-channel thermistor reader enclosure
	built with HDHingeBox (https://github.com/swalker2600/HDHingeBox)

	Needs HDHingeBox in the OpenSCAD library folder, e.g.
	ln -s ~/github/HDHingeBox ~/.local/share/OpenSCAD/libraries/HDHingeBox
*/

include <HDHingeBox/HDHingeBox.scad>

// ---------------------------------------------------------------
// settings (library defaults shown, uncomment to change)
// ---------------------------------------------------------------

// inplace         = false;  // true = show assembled, false = laid out for printing
// showtop         = true;
// showBase        = true;
// showBasePlate   = false;
// showButtons     = true;

// hinges          = true;
// magHoles        = true;   // magnet closers (false = screw-down lid)
// screwHoles      = false;
// supports        = false;  // full height corner supports
// taperedSupports = true;
// lipHeight       = 0;      // not with hinges
rims            = false;   // not with an angled lid
// basePlate       = false;

 angle           = 0;      // lid slope in degrees
 width           = 70;     // inside dimensions
 depth           = 70;
 topHeight       = 15;
 baseHeight      = 40;

 ws              = 4.8;    // wall size
 topThickness    = 2;
 bottomThickness = 1.2;
 magDia          = 6;

// your own boards for pushcage / twistcage: ["name", width, depth, thickness]
// userParts = [ ["my-board", 40, 20, 1.6] ];

// ---------------------------------------------------------------
// cutouts
// [enable, part, side, x, y, rotate, "module", [args]]
//   part: "top" or "base"
//   side: sTop (= sBottom), sFront, sBack, sLeft, sRight
//   x, y: position on that side from its center
// ---------------------------------------------------------------
cutouts = [
	// displays
	[enable,"top",sTop,0,-14,0,"display-oled128x64-1.3in"],
	[disable,"top",sTop,0,0,0,"display-oled128x64-1.3in-encoder"],  // needs topThickness >= 5.2
	[disable,"top",sTop,0,0,0,"display-oled128x64-2.42in"],
	[disable,"top",sTop,0,0,0,"display-tft240x240round"],
	[disable,"top",sTop,0,0,0,"display-tft240x240rect"],
	[disable,"top",sTop,0,0,0,"display-lcd16x2"],

	// buttons: [rows, cols, span (unused), x scale, sides (4 = square)]
	[disable,"top",sTop,0,0,0,"button",[1,2,1,1,4]],

	// connectors and controls
	[disable,"base",sBack, 0,0,0,"usbc",[1]],          // [halo]
	[enable,"base",sBack, 0,0,0,"xt60-male"],
	[disable,"base",sBack, 0,0,0,"xt60-female"],
	[disable,"base",sBack, 0,0,0,"iec"],
	[disable,"base",sBack, 0,0,0,"powerbutton"],
	[disable,"base",sFront,0,0,0,"pot"],
	[disable,"base",sBack, 0,0,0,"zipcord"],

	// generic shapes
	[disable,"base",sFront,0,0,0,"cylinder",[10,4]],           // [diameter, halo]
	[enable,"top",sLeft,20,0,0,"cube",[12,8,30,0]],         // [w, d, h, halo]
	[disable,"top", sTop,  0,0,0,"window",[40,20,2]],          // [w, d, corner radius]
	[enable,"base", sBack,  0,0,0,"holes",[10,50,0,0]],       // [hole size, x spacing, y spacing, z shift]
	[disable,"top", sTop,  0,0,0,"holes",[4.5,fanHoleSpacing(80),fanHoleSpacing(80)]],  // 80mm fan
	[enable,"top", sTop,  0,-14,0,"slots",[2,20,12,true]],       // [width, length, count, vertical]
	[disable,"base",sFront,0,0,0,"knockout",[20,12,10,0,6,2.8]], // [w, d, halo, spin, extra hole spacing, hole size]
	[disable,"base",sFront,0,0,0,"halo",[20,20]],              // [w, d] thin the wall only
	[disable,"base",sFront,0,0,0,"write",["LABEL",5,true]],    // [text, size, flip]
];

// ---------------------------------------------------------------
// addons
// ---------------------------------------------------------------
/*
	board names for pushcage / twistcage (or an index into parts):
	cccv-5a, mini560-3.3, relay-h/low, ac-transformer-lm358,
	esp32-s3 (pushcage only), esp32-c3, promicro-usbc, h-bridge-dual,
	ina226, ina228, ads1256, mswitch, greenswitch, plus your userParts
*/
addons = [
	[enable,"base",sBottom,0,-10,0,"standoffs",[8,2.8,54,29.5]],   // [height, hole size, x spacing, y spacing]
	[disable,"base",sFront, 0,0,0,"estandoffs",[5,2.8,30,20]],  // outside the wall, side walls only
	[disable,"base",sBottom,0,0,0,"pushcage",["esp32-c3"]],     // top/bottom only
	[disable,"base",sBottom,0,0,0,"twistcage",["esp32-c3"]],
	[disable,"base",sBottom,0,0,0,"cube",[10,10,5]],            // [w, d, h]
	[disable,"base",sBottom,0,0,0,"rim",[3.6,baseHeight/2]],    // [size, height] extra stiffening rim
];

hdbox();
//