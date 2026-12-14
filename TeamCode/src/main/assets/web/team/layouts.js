// Kill-A-Watt layouts for Panels. They show up in the Presets menu (top right, the sliders icon).
// Runs before Panels' own code and adds any of these that the browser doesn't have yet, by name,
// so layouts people made themselves are never touched.
//
// The grid is 16 wide and 12 tall; x, y, w, h are in grid squares. Each box holds one or more
// widgets (more than one = tabs). Bump VERSION after changing a layout here so browsers that
// already have the old one get the new one.
(function () {
  var VERSION = "1";

  var W = {
    opModes: { pluginID: "com.bylazar.opmodecontrol", widgetID: "OpModes Control" },
    timer: { pluginID: "com.bylazar.opmodecontrol", widgetID: "OpModes Timer" },
    field: { pluginID: "com.bylazar.field", widgetID: "Field" },
    telemetry: { pluginID: "com.bylazar.telemetry", widgetID: "Telemetry" },
    graph: { pluginID: "com.bylazar.graph", widgetID: "Graph" },
    configurables: { pluginID: "com.bylazar.configurables", widgetID: "Configurables" },
    changed: { pluginID: "com.bylazar.configurables", widgetID: "ChangedConfigurables" },
    gamepads: { pluginID: "com.bylazar.gamepad", widgetID: "Combined Gamepad" },
    gamepad1: { pluginID: "com.bylazar.gamepad", widgetID: "First Gamepad" },
    gamepad2: { pluginID: "com.bylazar.gamepad", widgetID: "Second Gamepad" },
    capture: { pluginID: "com.bylazar.capture", widgetID: "Capture" },
    lights: { pluginID: "com.bylazar.lights", widgetID: "Lights" },
    llCamera: { pluginID: "com.bylazar.limelightproxy", widgetID: "CameraStream" },
    llDash: { pluginID: "com.bylazar.limelightproxy", widgetID: "Dashboard" },
    llStats: { pluginID: "com.bylazar.limelightproxy", widgetID: "Stats" },
  };
  var NAV = {
    battery: { pluginID: "com.bylazar.battery", navletID: "Battery" },
    ping: { pluginID: "com.bylazar.pinger", navletID: "Ping" },
    llTemp: { pluginID: "com.bylazar.limelightproxy", navletID: "Temperature" },
  };
  function box(x, y, w, h, widgets) {
    return { x: x, y: y, w: w, h: h, widgets: widgets };
  }

  var LAYOUTS = [
    {
      // Driving practice and watching a run: big field, live numbers, match timer.
      name: "KAW Drive",
      navlets: [NAV.battery, NAV.ping],
      widgets: [
        box(0, 0, 4, 4, [W.opModes]),
        box(0, 4, 4, 3, [W.timer]),
        box(0, 7, 4, 5, [W.gamepads, W.capture]),
        box(4, 0, 7, 12, [W.field]),
        box(11, 0, 5, 7, [W.telemetry]),
        box(11, 7, 5, 5, [W.graph]),
      ],
    },
    {
      // Tuning: change values live and watch the graph react.
      name: "KAW Tuning",
      navlets: [NAV.battery, NAV.ping],
      widgets: [
        box(0, 0, 4, 4, [W.opModes]),
        box(0, 4, 4, 8, [W.telemetry]),
        box(4, 0, 6, 12, [W.configurables, W.changed]),
        box(10, 0, 6, 7, [W.graph]),
        box(10, 7, 6, 5, [W.field, W.capture]),
      ],
    },
    {
      // Limelight: camera, its settings page and stats, next to where the robot thinks it is.
      name: "KAW Vision",
      navlets: [NAV.battery, NAV.llTemp, NAV.ping],
      widgets: [
        box(0, 0, 4, 4, [W.opModes]),
        box(0, 4, 4, 8, [W.telemetry]),
        box(4, 0, 8, 8, [W.llCamera, W.llDash]),
        box(4, 8, 8, 4, [W.llStats]),
        box(12, 0, 4, 6, [W.field]),
        box(12, 6, 4, 6, [W.graph]),
      ],
    },
    {
      // Pit checks: both controllers, lights, OpModes and telemetry, no field.
      name: "KAW Pit",
      navlets: [NAV.battery, NAV.ping],
      widgets: [
        box(0, 0, 5, 4, [W.opModes]),
        box(0, 4, 5, 8, [W.telemetry]),
        box(5, 0, 5, 6, [W.gamepad1]),
        box(5, 6, 5, 6, [W.gamepad2]),
        box(10, 0, 6, 6, [W.lights]),
        box(10, 6, 6, 6, [W.graph, W.capture]),
      ],
    },
  ];

  // Same shape Panels makes from a template (Panels' processTemplate).
  function toPreset(t) {
    return {
      name: t.name,
      navlets: t.navlets,
      widgets: t.widgets.map(function (g) {
        return {
          offset: { x: 0, y: 0 },
          move: { x: 0, y: 0 },
          selected: 0,
          isMoving: false,
          id: Math.random().toString(),
          widgets: g.widgets.map(function (w) {
            return { isMoving: false, pluginID: w.pluginID, widgetID: w.widgetID };
          }),
          x: g.x, y: g.y, w: g.w, h: g.h,
          minW: 1, maxW: 60, minH: 1, maxH: 60,
        };
      }),
    };
  }

  try {
    var saved = null;
    try { saved = JSON.parse(localStorage.getItem("layout")); } catch (e) {}
    var fresh = !saved || !saved.data || !saved.data.length ||
      (saved.data.length === 1 && saved.data[0].widgets.length === 0); // Panels' empty start
    var layout = fresh ? { selected: 0, data: [] } : saved;
    var update = localStorage.getItem("kawLayouts") !== VERSION;

    LAYOUTS.forEach(function (t) {
      var i = layout.data.findIndex(function (p) { return p.name === t.name; });
      if (i < 0) layout.data.push(toPreset(t));
      else if (update) layout.data[i] = toPreset(t);
    });
    if (fresh) layout.selected = 0; // first visit opens on KAW Drive
    localStorage.setItem("layout", JSON.stringify(layout));
    localStorage.setItem("kawLayouts", VERSION);
  } catch (e) {
    // never break Panels over a layout
  }
})();
