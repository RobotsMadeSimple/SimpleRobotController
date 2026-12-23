// Fill/Clear rebuilt with REUSABLE FUNCTIONS (routines) instead of 245 unrolled steps.
//
//   Routine "Load Checker"(square, color, siloPoint, gripGap)   — silo -> board, places at jaw-open
//   Routine "Unload Checker"(square, siloPoint, gripGap)        — board -> silo, removes at grip
//   "Load Board from Silos"   — clear, refill, then two 12x loops calling Load Checker
//   "Clear Board to Silos"    — set full board, home, then two 12x loops calling Unload Checker
//
// Each loop carries the ONE field that can't be an expression (the silo's aux-axis index) as a literal
// in its own SiloAction; everything else (target square, silo point, grip gap, colour) flows into the
// routine as a parameter. The grid cell is computed from $square with the same row/col formula as before.
//
// SPEED: moves set NO override speed — they leave `speed` unset so the robot uses its configured linear
// speed default (RobotController: `Speed ?? SpeedS`). Adjust the whole program with a SetSpeedFactor /
// SetSpeedL step or the robot's speed settings, not a per-move override. (Preference, order 9196e445.)
const HOST = "127.0.0.1:9000";
const GRID = "checkers-board";
const SILO = { black: { pt: "Checkers Silo Black", axis: 0, gap: 6 }, white: { pt: "Checkers Silo White", axis: 1, gap: 10 } };
const BOARD_LIFT = 165, SILO_LIFT = 30, GVEL = 12000;

let n = 0; const id = p => `${p}${++n}`;
const range = (a, b) => Array.from({ length: b - a }, (_, i) => a + i);

// ── parameters ──
const numParam = name => ({ id: id("v"), name, value: 0, elementType: "Number", paramMode: "in" });
const strParam = name => ({ id: id("v"), name, value: 0, isString: true, stringValue: "", paramMode: "in" });
const listVar  = (name, set) => ({ id: id("v"), name, value: 0, elementType: "Number", items: range(0, 32).map(i => ({ value: set.has(i) ? 1 : 0 })) });

// ── step helpers (sqE / ptE / gapE are expression strings) ──
const gridMove = (sqE, name, above) => ({
  id: id("mv"), type: "MoveL", name,
  gridPoint: { gridId: GRID, rowIndex: 0, colIndex: 0, useGridIndex: false },
  expressions: {
    gridRowIndex: `floor((${sqE}) / 4)`,
    gridColIndex: `2 * mod((${sqE}), 4) + 1 - mod(floor((${sqE}) / 4), 2)`,
    ...(above ? { offsetZ: String(BOARD_LIFT) } : {}),
  },
});
const siloMove = (ptE, name, above) => ({
  id: id("mv"), type: "MoveL", name, pointNameExpr: ptE,
  ...(above ? { expressions: { offsetZ: String(SILO_LIFT) } } : {}),
});
const gripTo = (gapE, name) => ({ id: id("gr"), type: "GripperAction", name, auxDeviceId: "AUX_STEPPER_001", auxAxisIndex: 2, gripperAction: "GripTo", gripTargetMm: 8, auxVelocity: GVEL, expressions: { gripTargetMm: gapE } });
const openJaw = name => ({ id: id("gr"), type: "GripperAction", name, auxDeviceId: "AUX_STEPPER_001", auxAxisIndex: 2, gripperAction: "Open", auxVelocity: GVEL });
const place   = (sqE, color, name) => ({ id: id("pc"), type: "Plugin", name, pluginId: "checkers", pluginStepId: "placePiece",  pluginParams: { square: sqE, color } });
const remove  = (sqE, name)        => ({ id: id("rm"), type: "Plugin", name, pluginId: "checkers", pluginStepId: "removePiece", pluginParams: { square: sqE } });
const clearBoard = name            => ({ id: id("cl"), type: "Plugin", name, pluginId: "checkers", pluginStepId: "clearBoard",  pluginParams: {} });
const setBoard   = (bVar, wVar, name) => ({ id: id("sb"), type: "Plugin", name, pluginId: "checkers", pluginStepId: "setBoard", pluginParams: { black: `$${bVar}`, white: `$${wVar}`, turn: "black" } });
const silo = (action, axis, name) => ({ id: id("si"), type: "SiloAction", name, auxDeviceId: "AUX_STEPPER_001", auxAxisIndex: axis, siloAction: action });
const siloEmpty = (axis, name) => ({ id: id("si"), type: "SiloAction", name, auxDeviceId: "AUX_STEPPER_001", auxAxisIndex: axis, siloAction: "SetCount", siloCount: 0 });
const note = msg => ({ id: id("st"), type: "StatusUpdate", statusMessage: msg, statusSeverity: "Info" });
// place a checker of the routine's $color (placePiece's colour is an enum, so branch on it)
const placeByColor = (sqE, name) => ({
  id: id("if"), type: "IfCondition", name,
  condition: { combinator: "ALL", items: [{ id: id("ci"), left: "$color", operator: "==", right: "black" }] },
  ifSteps:   [place(sqE, "black", "Black checker lands")],
  elseSteps: [place(sqE, "white", "White checker lands")],
});
const loop = (count, idxVar, name, steps) => ({ id: id("lp"), type: "Loop", name, loopMode: "count", loopCount: count, forEachIndexVariableName: idxVar, loopSteps: steps });
const callLoad   = (sqE, color, siloPt, gapE, name) => ({ id: id("cr"), type: "CallRoutine", name, routineName: "Load Checker",   routineArgs: { square: sqE, color, siloPoint: siloPt, gripGap: gapE } });
const callUnload = (sqE, siloPt, gapE, name)        => ({ id: id("cr"), type: "CallRoutine", name, routineName: "Unload Checker", routineArgs: { square: sqE, siloPoint: siloPt, gripGap: gapE } });

// ── routines (the reusable functions) ──
const loadRoutine = {
  name: "Load Checker", isRoutine: true,
  description: "Reusable: present + grip a checker from $siloPoint, carry it to board square $square, release it and show a $color checker there. Grip gap $gripGap.",
  variables: [numParam("square"), strParam("color"), strParam("siloPoint"), numParam("gripGap")],
  steps: [
    siloMove("$siloPoint", "Above the silo", true),
    siloMove("$siloPoint", "Down to the silo", false),
    gripTo("$gripGap", "Grip the checker"),
    siloMove("$siloPoint", "Lift clear of the silo", true),
    gridMove("$square", "Above board square $square", true),
    gridMove("$square", "Down onto the square", false),
    openJaw("Release the checker"),
    placeByColor("$square", "Show the checker on the board"),
    gridMove("$square", "Lift off the board", true),
  ],
};
const unloadRoutine = {
  name: "Unload Checker", isRoutine: true,
  description: "Reusable: pick the checker off board square $square (removing it from the board the moment it is gripped) and return it to $siloPoint. Grip gap $gripGap.",
  variables: [numParam("square"), strParam("siloPoint"), numParam("gripGap")],
  steps: [
    gridMove("$square", "Above board square $square", true),
    gridMove("$square", "Down onto the square", false),
    gripTo("$gripGap", "Grip the checker"),
    remove("$square", "Take the checker off the board"),
    gridMove("$square", "Lift off the board", true),
    siloMove("$siloPoint", "Above the silo", true),
    siloMove("$siloPoint", "Down to the silo", false),
    openJaw("Release into the silo"),
    siloMove("$siloPoint", "Lift clear of the silo", true),
  ],
};

// ── main programs ──
const loadMain = {
  name: "Load Board from Silos",
  description: "Lay the full starting position from the silos using the reusable 'Load Checker' function — one call per checker, driven by two 12× loops.",
  variables: [],
  steps: [
    note("Loading the board from the silos…"),
    clearBoard("Start from an empty board"),
    silo("Refill", SILO.black.axis, "Fill the black silo (12)"),
    silo("Refill", SILO.white.axis, "Fill the white silo (12)"),
    loop(12, "bi", "Place the 12 black checkers (squares 0–11)", [
      silo("Present", SILO.black.axis, "Present the next black checker"),
      callLoad("$bi", "black", SILO.black.pt, String(SILO.black.gap), "Load a black checker at square $bi"),
    ]),
    loop(12, "wi", "Place the 12 white checkers (squares 20–31)", [
      silo("Present", SILO.white.axis, "Present the next white checker"),
      callLoad("$wi + 20", "white", SILO.white.pt, String(SILO.white.gap), "Load a white checker at square ($wi + 20)"),
    ]),
    note("Board loaded."),
  ],
};
const clearMain = {
  name: "Clear Board to Silos",
  description: "Pick every checker off the board back to its colour's silo using the reusable 'Unload Checker' function — one call per checker, driven by two 12× loops.",
  variables: [listVar("startBlack", new Set(range(0, 12))), listVar("startWhite", new Set(range(20, 32)))],
  steps: [
    note("Clearing the board to the silos…"),
    setBoard("startBlack", "startWhite", "Start from the full board"),
    silo("Home", SILO.black.axis, "Home the black silo"),
    silo("Home", SILO.white.axis, "Home the white silo"),
    siloEmpty(SILO.black.axis, "Empty the black silo (count 0, ready to receive)"),
    siloEmpty(SILO.white.axis, "Empty the white silo (count 0, ready to receive)"),
    loop(12, "wi", "Clear the 12 white checkers (squares 31→20)", [
      silo("Accept", SILO.white.axis, "Lower the white silo to receive"),
      callUnload("31 - $wi", SILO.white.pt, String(SILO.white.gap), "Unload the white checker at (31 − $wi)"),
    ]),
    loop(12, "bi", "Clear the 12 black checkers (squares 11→0)", [
      silo("Accept", SILO.black.axis, "Lower the black silo to receive"),
      callUnload("11 - $bi", SILO.black.pt, String(SILO.black.gap), "Unload the black checker at (11 − $bi)"),
    ]),
    note("Board cleared."),
  ],
};

// ── save ──
const ws = new WebSocket(`ws://${HOST}/control`);
const pending = new Map(); let seq = 0;
await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
ws.onmessage = ev => { const m = JSON.parse(ev.data); if (m.type === "ack" && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); } };
const cmd = (c, p = {}) => new Promise((res, rej) => { const i = `s${++seq}`; const to = setTimeout(() => rej(new Error("timeout " + c)), 10000); pending.set(i, m => { clearTimeout(to); res(m); }); ws.send(JSON.stringify({ type: "Command", id: i, command: c, params: p })); });

for (const prog of [loadRoutine, unloadRoutine, loadMain, clearMain]) {
  const r = await cmd("SaveBuiltProgram", prog);
  const kind = prog.isRoutine ? "routine" : "program";
  console.log(`${r.ok ? "saved " : "FAILED"} ${kind} "${prog.name}": ${r.error || ""} (${prog.steps.length} steps, ${prog.variables.length} vars)`);
}
ws.close();
