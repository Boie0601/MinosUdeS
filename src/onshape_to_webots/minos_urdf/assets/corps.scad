% scale(1000) import("corps.stl");

// Sketch PureShapes 3
multmatrix([[-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 300.00000000000006], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]) {
thickness = 3.000000;
translate([0, 0, -thickness]) {
  translate([-200.000000, 0.000000, 0]) {
    rotate([0, 0, 0.0]) {
      cube([400.000000, 200.000000, thickness]);
    }
  }
}
}

// Sketch PureShapes 3
multmatrix([[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, -1.0, -300.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]) {
thickness = 3.000000;
translate([0, 0, -thickness]) {
  translate([-200.000000, 0.000000, 0]) {
    rotate([0, 0, 0.0]) {
      cube([400.000000, 200.000000, thickness]);
    }
  }
}
}

// Sketch PureShapes 3
multmatrix([[1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]) {
thickness = 3.000000;
translate([0, 0, -thickness]) {
  translate([-200.000000, -300.000000, 0]) {
    rotate([0, 0, 0.0]) {
      cube([400.000000, 600.000000, thickness]);
    }
  }
}
}

// Sketch PureShapes 3
multmatrix([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 200.0], [0.0, 0.0, 0.0, 1.0]]) {
thickness = 3.000000;
translate([0, 0, -thickness]) {
  translate([-200.000000, -300.000000, 0]) {
    rotate([0, 0, 0.0]) {
      cube([400.000000, 600.000000, thickness]);
    }
  }
}
}

// Sketch PureShapes 3
multmatrix([[4.625929269271485e-17, 0.0, 1.0, 200.0], [1.0, 0.0, -4.625929269271485e-17, -9.25185853854297e-15], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]) {
thickness = 3.000000;
translate([0, 0, -thickness]) {
  translate([-300.000000, 0.000000, 0]) {
    rotate([0, 0, 0.0]) {
      cube([600.000000, 200.000000, thickness]);
    }
  }
}
}

// Sketch PureShapes 3
multmatrix([[-4.625929269271485e-17, 0.0, -1.0, -200.0], [-1.0, 0.0, 4.625929269271485e-17, 9.25185853854297e-15], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]) {
thickness = 3.000000;
translate([0, 0, -thickness]) {
  translate([-300.000000, 0.000000, 0]) {
    rotate([0, 0, 0.0]) {
      cube([600.000000, 200.000000, thickness]);
    }
  }
}
}
