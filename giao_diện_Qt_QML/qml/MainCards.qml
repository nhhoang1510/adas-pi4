import QtQuick 2.12
import QtQuick.Window 2.12

// =============================================================================
// ADAS CLUSTER HMI — 3.5" 480x320 — SEGMENT-LCD REDESIGN
// Every element is a segment that is either ON (lit colour) or OFF (dim "ghost"),
// like a real automotive segment LCD. Fixed positions, no moving text, so the
// driver learns where to look.
//
//   ┌──────────────────────────────────────────────────────────┐
//   │  ◄   [WIFI]  [BT]   [AI]   [CAM]  [FCW]   ►  │  telltale strip
//   ├──────────────────────────────────────────────────────────┤
//   │           ╭─────────╮                  │                       │
//   │          ╱   km/h    ╲             │   ╱  ▬ lead car ▬  ╲   │
//   │         │    7 2      │            │  ╱                  ╲  │
//   │          ╲   (60)    ╱             │ ╱       27 m          ╲ │
//   └───────────────────────────────────┴───────────────────────┘
//   Left: a round 240° speed dial open at the bottom (an aftermarket HUD look, photo
//   2026-12-04): fill arc to the speed, digits in the middle.
//   Right: the road pictogram, drawn straight, the lead distance ("27 m") at the bottom of
//   the lane, centred, under the lead car.
//
// Rectangles + Text only (no QtQuick.Shapes): renders on eglfs AND on
// linuxfb + QT_QUICK_BACKEND=software. No layer.enabled anywhere.
// ISO 2575 colours: green = info/OK, amber = caution, red = danger.
// =============================================================================
Window {
    id: root
    width: 480
    height: 320
    visible: true
    color: "#000000"
    title: "ADAS Segment Cluster"

    // =========================================================================
    // 1. BACKEND INTERFACE (unchanged names; safe when adasBackend is absent)
    // =========================================================================
    readonly property bool hasBackend: typeof adasBackend !== "undefined"
    readonly property int    speed:       mock ? mk.s.speed : hasBackend ? adasBackend.speed : 0
    readonly property real   distance:    mock ? mk.s.dist : hasBackend ? adasBackend.leadDist : -1.0
    readonly property string laneStatus:  mock ? mk.s.lane : hasBackend ? adasBackend.laneStatus : "NORMAL"
    readonly property string laneOffset:  hasBackend ? adasBackend.laneOffset : "+0.00m"
    readonly property int    threat:      mock ? mk.s.threat : hasBackend ? adasBackend.threatLevel : 0
    readonly property string sourceState: mock ? mk.s.source : (hasBackend && typeof adasBackend.sourceState !== "undefined") ? adasBackend.sourceState : "LIVE"
    readonly property bool   aiHealthy:   mock ? mk.s.ai : (hasBackend && typeof adasBackend.aiHealthy !== "undefined") ? adasBackend.aiHealthy : true
    // "off", "no_device", "no_elm", "no_car", "ok" (obd_reader.hpp); an older backend has no OBD: treat as ok
    // 1/m, + = the road ahead bends right: the lanes' curve, or the predicted path while turning
    readonly property real   roadBend:    mock ? mk.s.bend : hasBackend && typeof adasBackend.roadBend !== "undefined" ? adasBackend.roadBend : 0.0
    readonly property string obdState:    mock ? mk.s.obd : hasBackend && typeof adasBackend.obdState !== "undefined" ? adasBackend.obdState : "ok"
    // camera self-calibration 0..100, -1 = calibrated
    // Wi-Fi hotspot / Bluetooth really up (broadcasting or connected): white telltales, else dark
    readonly property bool   wifiOn:      mock ? mk.s.wifi : hasBackend && typeof adasBackend.wifiOn !== "undefined" ? adasBackend.wifiOn : false
    readonly property bool   btOn:        mock ? mk.s.bt : hasBackend && typeof adasBackend.btOn !== "undefined" ? adasBackend.btOn : false
    readonly property bool   btConnected: mock ? mk.s.bt : hasBackend && typeof adasBackend.btConnected !== "undefined" ? adasBackend.btConnected : false
    readonly property int    calibProgress: mock ? mk.s.calib : hasBackend && typeof adasBackend.calibProgress !== "undefined" ? adasBackend.calibProgress : -1

    // Turn signals: CAN/OBD binding kept intact; debug keys use separate overrides
    readonly property bool debugKeys: Qt.application.arguments.indexOf("--debug-keys") >= 0
    // --smooth: keep the anti-aliased edges of the digits and the dial instead of
    // snapping every pixel to the drawing's colours. Snapping is for the TN panel, where blended
    // mid tones smear; on a desktop screen (and perhaps on the panel too: try both) it only
    // shows as stepped outlines, strokes a pixel short or long (user, 2026-12-04).
    readonly property bool smoothEdges: Qt.application.arguments.indexOf("--smooth") >= 0
    // --screenshot <png> [--shot-at <ms>]: desk test without the panel (offscreen platform,
    // software backend): save the HUD as drawn <ms> after start (default 4000, past the bulb
    // check) and quit
    readonly property string shotPath: { var a = Qt.application.arguments, i = a.indexOf("--screenshot"); return i >= 0 && i + 1 < a.length ? a[i + 1] : "" }
    readonly property int    shotAt:   { var a = Qt.application.arguments, i = a.indexOf("--shot-at"); return i >= 0 && i + 1 < a.length ? parseInt(a[i + 1]) : 4000 }
    Timer {
        interval: root.shotAt; running: root.shotPath !== ""
        onTriggered: hud.grabToImage(function(r) { r.saveToFile(root.shotPath); Qt.quit() })
    }
    // --mock (or /opt/adas/mock on the Pi, see adas-launch.sh): fake data with every readout
    // changing at once, each on its own period, so they keep interleaving like a real drive
    // (speed swinging, a lead closing in to FCW, lane drifts,
    // turn signals, and now and then a camera / OBD fault and a calibration).
    readonly property bool mock: Qt.application.arguments.indexOf("--mock") >= 0
    QtObject {
        id: mk
        property real t: 0                                    // seconds since the bulb check
        readonly property var s: state(t)
        function state(t) {
            var o = { speed: 0, dist: -1, threat: 0, lane: "NORMAL", source: "LIVE", ai: true, obd: "ok",
                      calib: -1, turnL: false, turnR: false, wifi: true, bt: false, bend: 0 }
            o.speed = Math.max(0, Math.round(55 + 25 * Math.sin(t / 4) + 8 * Math.sin(t / 1.3)))
            var lp = t % 13                                              // lead: 10 s closing in, 3 s none
            if (lp < 10) {
                o.dist = 70 - 64 * lp / 10
                o.threat = o.dist < 12 ? 2 : o.dist < 22 ? 1 : 0
            }
            var lanes = ["NORMAL", "NORMAL", "DRIFT_LEFT", "DEPARTURE_LEFT", "NORMAL", "NORMAL",
                         "DRIFT_RIGHT", "DEPARTURE_RIGHT", "NORMAL", "HOLD", "NORMAL", "DEPARTURE_LEFT"]
            var lk = Math.floor(t / 1.5) % lanes.length
            o.lane = lanes[lk]
            o.turnL = lk === 11                                          // signalled: no warning
            o.turnR = t % 17 < 2.5
            var f = t % 60                                               // faults, now and then
            if (f >= 40 && f < 43) o.source = "CAMERA_LOST"
            else if (f >= 43 && f < 45) o.ai = false
            else if (f >= 45 && f < 50) o.calib = Math.round((f - 45) / 5 * 100)
            if (t % 47 >= 42) o.obd = "no_elm"
            o.bt = t % 20 < 12                                           // ELM327 linked, then not
            o.wifi = t % 33 < 28
            var bp = t % 24                                              // straight, a right turn, straight, a left curve
            o.bend = bp < 6 ? 0 : bp < 12 ? 0.05 * Math.sin((bp - 6) / 6 * Math.PI) : bp < 18 ? 0 : -0.01 * Math.sin((bp - 18) / 6 * Math.PI)
            return o
        }
    }
    Timer {
        interval: 100; repeat: true; running: root.mock && !root.bulbCheck
        onTriggered: mk.t += 0.1
    }

    property bool dbgTurnLeft: false
    property bool dbgTurnRight: false
    readonly property bool turnLeftActive:  (mock && mk.s.turnL) || (hasBackend && adasBackend.turnLeft === true)  || dbgTurnLeft
    readonly property bool turnRightActive: (mock && mk.s.turnR) || (hasBackend && adasBackend.turnRight === true) || dbgTurnRight

    property int displayRotation: 0     // desk testing only; rotate the panel in the DT overlay

    // =========================================================================
    // 2. DERIVED STATE
    // =========================================================================
    readonly property real u: Math.min(width / 480, height / 320)

    // -------------------------------------------------------------------------
    // PALETTE: production-cluster convention
    //  - Information is white (primary) / grey (secondary); colour is kept for meaning only.
    //  - ISO 2575 colour code: green = function operating (turn signals), amber = caution /
    //    system unavailable, red = danger, act now. No decorative colours (no cyan).
    //  - Dark cockpit: a telltale that has nothing to report is not lit.
    //  - Neutral greys (R = G = B), no blue tint: the TN panel shifts tinted greys.
    // -------------------------------------------------------------------------
    // Pure white glared on the panel at night: values use a soft, slightly cool white (like
    // the "ice white" of production clusters) and the road pictogram a dimmer steel grey, so
    // only the numbers stand out and the large lit areas stay calm.
    // values: distance, speed, lead car. Pure white, the same as the signs' white: #D4DEE6 read
    // greyer than the sign beside it (user, 2026-11-01)
    readonly property color colPrimary:   "#FFFFFF"
    readonly property color colRoad:      "#6E7C88"   // lane lines, gap bars (no threat)
    readonly property color colHold:      "#404040"   // lane lines held / predicted (lines lost): exact neutral grey
    readonly property color colSecondary: "#87919A"   // labels, units (small text only)
    // The no-value dash is drawn in colPrimary: on the TN panel every mid grey tried (#87919A,
    // #8C8A8C, #A4A2A4, #6E7C88, #5A595A) shows white / red fringes on a large bar; only the
    // near-white #D4DEE6 is clean (test pattern on the real panel, 2026-10-31); pure white is too.
    // ONE colour per meaning across the whole screen (user, 2026-11-02): the top bar, the lane
    // lines, the readouts and the signs share these.
    // Green: lane lines and turn signals alike. Pure G (no mid-level B / R: smears on the TN panel),
    // dimmed from #00FF00, which glared over the large lit lane lines.
    readonly property color colSafe:      "#00B000"
    readonly property color colLane:      colSafe
    readonly property color colCaution:   "#FF7A00"   // orange: caution / system unavailable (reads apart from the yellow warning signs)
    readonly property color colDanger:    "#FF0000"   // red: pure red
    readonly property color colFrame:     "#282828"   // dividers: one exact neutral grey (RGB565)
    // Telltale with nothing to say: every top-bar icon the same faint ghost, so the driver always
    // sees where each one sits (lit: its ISO colour). Exact neutral grey in RGB565.
    readonly property color colTellOff:   colIdle
    readonly property color colGhost:     "#080808"   // unlit segment beside a shown value (exact grey)
    // Ghost for anything lit-able that has nothing to show yet (telltales, idle lane lines, the lead
    // car): one exact neutral grey, so the idle panel reads as one instrument. (#16181A came out as
    // (16, 24, 24) in RGB565: a teal tint next to the grey telltales.)
    readonly property color colIdle:      "#181818"
    readonly property color colWait:      colPrimary  // lane lines while waiting (no lane / AI yet): the digits' white
    readonly property color colBtLink:    "#0038FF"   // Bluetooth connected: pure blue
    readonly property color colOff:       "#000000"   // telltale off (dark cockpit)
    // Distance: white while safe; amber / red flag FCW
    readonly property color readoutColor: leadThreat >= 2 ? colDanger : leadThreat === 1 ? colCaution : colPrimary

    // Lead car as measured this frame
    readonly property bool rawLead: distance > 0 && distance <= 80.0
    // Lead shown on the panel: also while a lost lead fades out (see shownBars), so a dropped
    // detection never makes the readout vanish at once
    readonly property bool hasLead: rawLead || shownBars > 0
    // last measurement, held while a lost lead fades out
    property real lastDist: 0
    property int lastThreat: 0
    // test the value itself: inside the handler rawLead may not be re-evaluated yet
    onDistanceChanged: if (distance > 0 && distance <= 80.0) lastDist = distance
    onThreatChanged: if (distance > 0 && distance <= 80.0) lastThreat = threat
    readonly property real leadDist: rawLead ? distance : lastDist
    readonly property int leadThreat: rawLead ? threat : lastThreat
    readonly property bool hasLane: laneStatus !== "NO_LANE"
    readonly property bool hasVideo: (mock || hasBackend) && sourceState !== "NO_CAMERA" && sourceState !== "CAMERA_LOST"

    // Lane state per side: 0 = OK, 1 = drift (amber, steady), 2 = departure (red, blinking)
    readonly property int leftLevel:  turnLeftActive  ? 0 : laneStatus === "DEPARTURE_LEFT"  ? 2 : laneStatus === "DRIFT_LEFT"  ? 1 : 0
    readonly property int rightLevel: turnRightActive ? 0 : laneStatus === "DEPARTURE_RIGHT" ? 2 : laneStatus === "DRIFT_RIGHT" ? 1 : 0
    readonly property int laneLevel: Math.max(leftLevel, rightLevel)

    readonly property bool collision: threat >= 2
    readonly property bool obdOk: obdState === "ok"
    readonly property color speedColor: colPrimary
    // The dial's own colours (user, 2026-12-04, after a red ring / blue ticks / green arc try
    // that "did not go together"): the frame neutral like a production cluster, colour only
    // where it means something. The ring as dim as an unlit telltale (user: "mờ giống các biểu
    // tượng ở thanh trên"); grey ticks; the fill arc in the lane lines' green.
    readonly property color colDialRing:  colIdle
    readonly property color colDialTick:  hud.colCentre
    readonly property color gaugeColor: colSafe

    // Bulb check at power-on, like a car cluster: every segment, telltale and bar lit for ~1.7 s,
    // so the driver sees the panel is alive and no segment is dead.
    // One rule for the whole panel, driven by one lit level (0-7):
    //   steps 1-7   (80 ms each) level rises: every digit lights segment by segment in the same
    //               order (a b c d e f g: round the digit clockwise from the top, then the
    //               middle); meanwhile the telltales light left to right (1-5), the gap bars
    //               bottom to top (1-5), the lead car (6)
    //   steps 8-17  (80 ms each) everything held lit
    //   steps 18-24 (40 ms each) level falls: the same elements go out in reverse order
    //               (g..a, right to left, top to bottom), twice as fast
    //   step 25     the normal display takes over
    property int bootStep: 0
    readonly property bool introDone: !logoPage.visible && !(setupPages.visible && bootStep === 0)
    readonly property bool bulbCheck: bootStep < 25
    readonly property int bootLevel: bootStep <= 7 ? bootStep : bootStep <= 17 ? 7 : Math.max(0, 24 - bootStep)
    readonly property int bootSweep: bulbCheck ? bootLevel : -1
    function bootLit(step) { return bulbCheck && bootLevel >= step }
    // (the bulb check waits for the logo and the setup pages: it opens the HMI itself)
    Timer { interval: root.bootStep < 17 ? 80 : 40; repeat: true; running: root.bulbCheck && root.introDone; onTriggered: root.bootStep++ }

    // Camera self-calibration running (only while the camera and the AI work). No text anywhere
    // for the camera side: camera telltale amber = waiting for the camera, amber flashing =
    // calibrating, red = camera lost; AI telltale amber flashing = AI engines starting.
    readonly property bool showCalib: !bulbCheck && hasVideo && aiHealthy && calibProgress >= 0
    readonly property bool degraded: !hasVideo || !aiHealthy

    // Threat colour comes ONLY from the backend (single source of truth)
    readonly property color threatColor: threat >= 2 ? colDanger : threat === 1 ? colCaution : colRoad

    // Gap bars: 1 (very close) .. 5 (far), as measured
    readonly property int targetBars: !rawLead ? 0
                                    : distance < 12 ? 1 : distance < 25 ? 2
                                    : distance < 40 ? 3 : distance < 60 ? 4 : 5
    // Gap bars shown: they step one bar at a time towards the measured count, so
    //  - lead lost: after a 200 ms grace (a dropped frame or two changes nothing) the bars run
    //    down to 0 fast, 60 ms a bar, the distance held at its last value until the last bar goes
    //  - lead found again, even mid-fade: they climb back from where they are
    property int shownBars: 0
    readonly property int gapBars: shownBars
    onRawLeadChanged: if (rawLead) leadGrace.stop(); else leadGrace.restart()
    Timer { id: leadGrace; interval: 200 }
    Timer {
        interval: 60; repeat: true
        running: root.shownBars !== root.targetBars && !(root.targetBars === 0 && leadGrace.running)
        onTriggered: root.shownBars += root.targetBars > root.shownBars ? 1 : -1
    }

    // 2.5 Hz blink, running only while something blinks
    property bool blink: true
    Timer {
        interval: 200; repeat: true
        running: root.collision || root.laneLevel === 2
        onTriggered: root.blink = !root.blink
        onRunningChanged: if (!running) root.blink = true
    }
    // slow 1 Hz flash: the camera telltale while self-calibrating, the AI telltale while the AI
    // engines start
    property bool blinkSlow: true
    Timer {
        interval: 500; repeat: true
        running: root.showCalib || (!root.bulbCheck && root.hasVideo && !root.aiHealthy)
        onTriggered: root.blinkSlow = !root.blinkSlow
        onRunningChanged: if (!running) root.blinkSlow = true
    }
    // turn-signal flash rate is set by the indicator relay rate (ECE R48: 1.5 Hz, 50 % on)
    property bool blinkTurn: true
    Timer {
        interval: 333; repeat: true
        running: root.turnLeftActive || root.turnRightActive
        onTriggered: root.blinkTurn = !root.blinkTurn
        onRunningChanged: if (!running) root.blinkTurn = true
    }

    function sideColor(level) {
        if (root.bulbCheck) return root.bootLit(1) ? root.colSafe : root.colIdle
        if (!root.hasLane || root.degraded) return root.colWait    // waiting: no lane / AI yet, white

        if (root.laneStatus === "HOLD") return root.colHold        // lines lost: held / predicted lane, dimmer
        if (level === 2) return root.blink ? root.colDanger : root.colGhost
        if (level === 1) return root.colCaution
        return root.colLane                                         // in lane: green
    }

    // Strings for the segment displays (empty string keeps digits completely in unlit ghost state when no data)
    readonly property string speedText: Math.max(0, Math.min(999, speed)).toString()
    // Whole numbers only (no decimal points on the panel). Lead distance on 2 digits; the error is
    // the monocular range noise the tracker's range filter assumes (0.5 m + 8 %, vehicle_tracker.hpp)
    readonly property string distText: !hasLead ? "" : Math.round(leadDist).toString()
    readonly property string distErrText: !hasLead ? "" : "±" + Math.max(1, Math.round(0.5 + 0.08 * leadDist))

    // =========================================================================
    // 3. DISPLAY
    // =========================================================================
    Item {
        id: hud
        anchors.fill: parent
        rotation: root.displayRotation
        transformOrigin: Item.Center

        // ---------------------------------------------------------------------
        // 3.1 Telltale strip (fixed icon positions, ghost when off)
        // ---------------------------------------------------------------------
        // Telltales drawn after ISO 2575 / ISO 7000 graphical symbols, filled shapes on a
        // fixed 1-unit grid (Canvas: works on eglfs and on the software backend).
        // ISO 2575 colour code: green = function operating, amber = caution / malfunction,
        // red = danger, act now. A telltale that is not active stays dark (ghost).
        //
        // Left turn signal indicator (ISO 2575 F.01 / ISO 7000-0109): filled arrow, green,
        // flashing at the turn-signal rate (~1.5 Hz, ECE R48 90 +/- 30 per minute).
        Telltale {
            id: turnL
            x: 14 * root.u; y: 10 * root.u; width: 44 * root.u; height: 30 * root.u
            design: Qt.size(44, 30)
            c: root.bootLit(1) || (root.turnLeftActive && root.blinkTurn) ? root.colSafe : root.colTellOff
            draw: function(ctx) {
                ctx.moveTo(1, 15); ctx.lineTo(19, 1); ctx.lineTo(19, 9); ctx.lineTo(43, 9)
                ctx.lineTo(43, 21); ctx.lineTo(19, 21); ctx.lineTo(19, 29); ctx.closePath(); ctx.fill()
            }
        }
        // Right turn signal indicator (mirror)
        Telltale {
            id: turnR
            x: root.width - 58 * root.u; y: 10 * root.u; width: 44 * root.u; height: 30 * root.u
            design: Qt.size(44, 30)
            c: root.bootLit(5) || (root.turnRightActive && root.blinkTurn) ? root.colSafe : root.colTellOff
            draw: function(ctx) {
                ctx.moveTo(43, 15); ctx.lineTo(25, 1); ctx.lineTo(25, 9); ctx.lineTo(1, 9)
                ctx.lineTo(1, 21); ctx.lineTo(25, 21); ctx.lineTo(25, 29); ctx.closePath(); ctx.fill()
            }
        }

        // Forward collision warning: general warning sign (ISO 7000-0434, "!" in a triangle).
        // Amber = FCW pre-warning, red flashing = imminent collision, dark = no threat.
        Telltale {
            id: fcwIcon
            // five telltales evenly between the turn arrows (58..422), centres 119 Wi-Fi, 179
            // Bluetooth, 240 AI, 301 camera, 361 FCW: connectivity left, ADAS right, AI in the middle
            x: 337 * root.u; y: 8 * root.u; width: 48 * root.u; height: 34 * root.u   // centre 361
            design: Qt.size(48, 34)
            c: root.bulbCheck ? (root.bootLit(2) ? root.colDanger : root.colTellOff)
               : root.collision ? (root.blink ? root.colDanger : root.colTellOff)
               : root.threat === 1 ? root.colCaution : root.colTellOff
            draw: function(ctx) {
                // triangle frame (outer minus inner, 4.5 units thick)
                ctx.moveTo(24, 1); ctx.lineTo(47, 33); ctx.lineTo(1, 33); ctx.closePath()
                ctx.fill()
                ctx.fillStyle = "#000000"
                ctx.beginPath()
                ctx.moveTo(24, 8.7); ctx.lineTo(38.2, 28.5); ctx.lineTo(9.8, 28.5); ctx.closePath()
                ctx.fill()
                // exclamation mark
                ctx.fillStyle = fcwIcon.c
                ctx.beginPath()
                ctx.rect(22, 13, 4, 9.5)
                ctx.rect(22, 24, 4, 3)
                ctx.fill()
            }
        }

        // Camera / vision-system status (ISO 7000-0270 camera form), dark cockpit: not lit while the
        // camera works, amber (system unavailable) while waiting for the camera, amber flashing at
        // 1 Hz while self-calibrating, red when the camera is lost.
        Telltale {
            id: camIcon
            x: 277 * root.u; y: 8 * root.u; width: 48 * root.u; height: 34 * root.u   // centre 301
            design: Qt.size(48, 34)
            c: root.bulbCheck ? (root.bootLit(4) ? root.colCaution : root.colTellOff)
               : root.sourceState === "CAMERA_LOST" ? root.colDanger                // lost: red
               : !root.hasVideo ? root.colCaution                                    // waiting: amber
               : root.showCalib ? (root.blinkSlow ? root.colCaution : root.colTellOff) // calibrating: flashing
               : root.colTellOff                                                     // all fine: ghost
            draw: function(ctx) {
                // body + viewfinder hump, centred in the 48-wide slot like the other telltales
                ctx.rect(6, 10, 36, 20)                                      // body
                ctx.rect(17, 6, 14, 4)                                       // top
                ctx.fill()
                ctx.fillStyle = "#000000"
                ctx.beginPath(); ctx.arc(24, 20, 7, 0, 2 * Math.PI); ctx.fill()
                ctx.fillStyle = camIcon.c
                ctx.beginPath(); ctx.arc(24, 20, 3.5, 0, 2 * Math.PI); ctx.fill()
            }
        }
        // AI engines (lane / vehicle models): a chip with "AI" on it, ghost while they run,
        // amber flashing at 1 Hz while they start (or restart after a fault). Only while there is
        // video: without a camera the camera telltale already says why nothing works.
        Telltale {
            id: aiIcon
            x: 216 * root.u; y: 8 * root.u; width: 48 * root.u; height: 34 * root.u   // centre 240
            design: Qt.size(48, 34)
            c: root.bulbCheck ? (root.bootLit(4) ? root.colCaution : root.colTellOff)
               : root.hasVideo && !root.aiHealthy ? (root.blinkSlow ? root.colCaution : root.colTellOff)
               : root.colTellOff
            draw: function(ctx) {
                ctx.rect(13, 6, 22, 22)                                      // chip body
                for (var k = 0; k < 3; ++k) {                                // 3 pins a side
                    ctx.rect(9, 9 + 6 * k, 4, 2.5); ctx.rect(35, 9 + 6 * k, 4, 2.5)
                    ctx.rect(16 + 6 * k, 2, 2.5, 4); ctx.rect(16 + 6 * k, 28, 2.5, 4)
                }
                ctx.fill()
                ctx.fillStyle = "#000000"                                    // "AI" cut out of the body
                ctx.font = "bold 12px sans-serif"
                ctx.textAlign = "center"; ctx.textBaseline = "middle"
                ctx.fillText("AI", 24, 17.5)
            }
        }
        // Wi-Fi and Bluetooth, the left two of the five telltales: white while the
        // radio really works (hotspot broadcasting / joined; Bluetooth connected / discoverable),
        // dark otherwise. Polled by the backend every 3 s.
        Telltale {
            id: wifiIcon
            x: 101 * root.u; y: 10 * root.u; width: 36 * root.u; height: 28 * root.u   // centre 119, as tall as the camera
            design: Qt.size(28, 22)
            c: root.bootLit(4) || (!root.bulbCheck && root.wifiOn) ? root.colPrimary : root.colTellOff
            draw: function(ctx) {
                // three arcs over a dot, centred on (14, 21)
                var r = [[6, 9], [11, 14], [16, 19]], a0 = -0.75 * Math.PI, a1 = -0.25 * Math.PI
                for (var k = 0; k < 3; ++k) {
                    ctx.beginPath()
                    ctx.arc(14, 21, r[k][1], a0, a1, false)
                    ctx.arc(14, 21, r[k][0], a1, a0, true)
                    ctx.closePath(); ctx.fill()
                }
                ctx.beginPath(); ctx.arc(14, 19.5, 2.5, 0, 2 * Math.PI); ctx.fill()
            }
        }
        Telltale {
            id: btIcon
            x: 170 * root.u; y: 9 * root.u; width: 18 * root.u; height: 31 * root.u    // centre 179
            design: Qt.size(14, 24)
            // blue while a device is connected (e.g. the ELM327), white while only discoverable
            c: root.bootLit(4) ? root.colPrimary : root.bulbCheck || !root.btOn ? root.colTellOff
               : root.btConnected ? root.colBtLink : root.colPrimary
            draw: function(ctx) {
                // the Bluetooth rune
                ctx.strokeStyle = btIcon.c; ctx.lineWidth = 2.2; ctx.lineJoin = "miter"
                ctx.moveTo(2, 7); ctx.lineTo(12, 16.5); ctx.lineTo(7, 21.5); ctx.lineTo(7, 2.5)
                ctx.lineTo(12, 7.5); ctx.lineTo(2, 17)
                ctx.stroke()
            }
        }

        // Strip divider: one straight 1 px line at y 50 under the telltales. Aliased, exact grey: no
        // blended edge to fringe.
        Rectangle { antialiasing: false; x: 14 * root.u; y: 50 * root.u; width: 452 * root.u; height: Math.max(1, root.u); color: root.colFrame }

        // ---------------------------------------------------------------------
        // DEMO "cards" layout (after the user's photo of 2026-12-04, 23:45: a dial in the middle
        // with the road under it, outlined cards in a column either side). Desk demo only.
        // ---------------------------------------------------------------------
        readonly property color colCard: root.colBtLink
        Repeater {
            model: [ { x: 8,   y: 58,  h: 128, t: "CẢNH BÁO" },
                     { x: 8,   y: 194, h: 118, t: "LÀN ĐƯỜNG" },
                     { x: 330, y: 58,  h: 128, t: "XE TRƯỚC" },
                     { x: 330, y: 194, h: 118, t: "OBD" } ]
            Item {
                x: modelData.x * root.u; y: modelData.y * root.u; width: 142 * root.u; height: modelData.h * root.u
                PixRect { anchors.fill: parent; radius: 10 * root.u; borderWidth: Math.max(1, Math.round(2 * root.u)); borderColor: hud.colCard }
                Text { x: 10 * root.u; y: 6 * root.u; text: modelData.t; color: root.colSecondary; font.pixelSize: 12 * root.u; font.bold: true }
            }
        }
        // lane card: state in words, in the lane lines' colour code, the offset small under it
        Text {
            x: 79 * root.u - width / 2; y: 232 * root.u
            text: root.bulbCheck ? "" : !root.hasLane ? "KHÔNG LÀN" : root.laneLevel === 0 ? "GIỮA LÀN"
                : root.leftLevel > 0 ? "LỆCH TRÁI" : "LỆCH PHẢI"
            color: !root.hasLane ? root.colSecondary : root.laneLevel === 2 ? root.colDanger : root.laneLevel === 1 ? root.colCaution : root.colSafe
            font.pixelSize: 22 * root.u; font.bold: true
        }
        Text {
            x: 79 * root.u - width / 2; y: 272 * root.u
            visible: !root.bulbCheck && root.hasLane
            text: root.laneOffset; color: root.colPrimary
            font.pixelSize: 16 * root.u; font.bold: true
        }
        // warning card: the backend's threat level in words
        Text {
            x: 79 * root.u - width / 2; y: 106 * root.u
            text: root.bulbCheck ? "" : root.threat >= 2 ? "NGUY HIỂM" : root.threat === 1 ? "CHÚ Ý" : "AN TOÀN"
            color: root.threat >= 2 ? root.colDanger : root.threat === 1 ? root.colCaution : root.colSafe
            font.pixelSize: 22 * root.u; font.bold: true
        }
        // OBD card: the speed source's link
        Text {
            x: 401 * root.u - width / 2; y: 238 * root.u
            text: root.bulbCheck ? "" : root.obdOk ? "ĐÃ NỐI" : root.obdState === "off" ? "TẮT" : "CHƯA NỐI"
            color: root.obdOk ? root.colSafe : root.colCaution
            font.pixelSize: 22 * root.u; font.bold: true
        }
        // no lead: a dim dash in the card so it never stands empty
        Text {
            x: 401 * root.u - width / 2; y: 104 * root.u; visible: !root.bulbCheck && distDisp.text === ""
            text: "--"; color: root.colSecondary; font.pixelSize: 34 * root.u; font.bold: true
        }

        // ---------------------------------------------------------------------
        // 3.2 Speed dial (left column, 14..238 x 50..320): a round scale open at the bottom, like
        // an aftermarket HUD (photo 2026-12-04). Centre (126, 196), fill arc out to r 110 (r 126
        // in a 256 column was "a bit big" next to the road, "a bit small": user, 2026-12-04, so
        // the road column grew to 240 px), 0..160
        // km/h over 290°: a thin dim ring with grey ticks inside, the arc outside it filled from
        // 0 to the speed in the lane lines' green , the speed in big upright digits in the
        // middle with "km/h" under them. The lead distance
        // stands down in the lane (3.5). (First cut with 7-segment digits and a wide
        // white arc over a thin track read crude: "xấu thế", user 2026-12-04.)
        // ---------------------------------------------------------------------
        SpeedGauge {
            id: gauge
            // Re-laid 2026-12-04 (same parts, only places and sizes): the dial sits higher and a
            // little larger, centre (124, 182), r 112 (y 70..294), so the number and "km/h"
            // each get air: number 140..208, unit 210..227.
            // smaller: r 66, the road under the dial
            x: 150 * root.u; y: 56 * root.u; width: 180 * root.u; height: 180 * root.u
            u: root.u
            cx: 90; cy: 68; r: 66                                              // (240, 124) on the panel
            // the bulb check sweeps the arc up and down with the digits; no OBD: empty, like the dash
            fillFrac: root.bulbCheck ? root.bootLevel / 7 : !root.obdOk ? 0 : Math.min(1, root.speed / 160)
            fillColor: root.bulbCheck ? root.colSafe : root.gaugeColor
            trackColor: root.colDialRing
            tickColor: root.colDialTick
            arcGhostColor: root.colFrame                                       // the arc's path, dim
            crisp: !root.smoothEdges
        }
        // the speed: 90 px bold digits (66 tall), centred on the dial, inside the ticks (their
        // inner ends, r 80, clear the digits' corners at 72 from the centre); three digits are
        // squeezed to the same width
        DialNumber {
            id: speedDisp
            x: 204 * root.u; y: 100 * root.u; width: 72 * root.u
            px: 48; u: root.u; crisp: !root.smoothEdges
            // no speed source (OBD not connected): nothing, the dial stays empty (user, 2026-12-04:
            // no no-value bar here); a "0" read as the car standing still
            text: root.bulbCheck ? (root.bootLit(1) ? "888" : "") : !root.obdOk ? "" : root.speedText
            color: root.speedColor
        }
        // "km/h" under the digits (not over them as on the photographed HUD: user, 2026-12-04),
        // small, always white (user: the units white, whatever the number's colour)
        Text {
            id: speedUnit
            x: 240 * root.u - width / 2; y: 139 * root.u
            text: "km/h"; color: root.colPrimary
            font.pixelSize: 12 * root.u; font.bold: true
        }
        // ---------------------------------------------------------------------
        // 3.4 Road pictogram (right column): lane lines + gap bars + lead car, in perspective
        // ---------------------------------------------------------------------
        // A flat road seen from the driver: depth z = 1 at the bottom edge, rows and widths
        // shrink as 1/z towards a vanishing row above the panel. Dashes, gap bars and the car
        // all use the same projection, so they read as one scene.
        readonly property real roadX: 240          // road centre (design units): the 244..480 column
        readonly property real roadY0: 314         // row of depth z = 1
        // vanishing row: INSIDE the panel, a horizon at y 120 with black "sky" above, the lane
        // closing from 180 units at the bottom to 9 at roadTop (z 19). With the vanishing row
        // above the panel (14, then rungs across the lane) the road read as a tall triangle
        // running out of the frame, not as depth (user, 2026-12-04: "hạ thấp xuống").
        readonly property real roadYh: 216          // under the strip (120, then 100, left the top empty)
        readonly property real roadHW0: 76        // lane-line offset from the centre at z = 1: the column's corners
        readonly property real roadTop: 230         // nothing drawn above this row (10 under the horizon)
        function rz(z) { return roadYh + (roadY0 - roadYh) / z }
        function rhw(z) { return roadHW0 / z }
        // Bend: the road drawn on the curve the car will drive (roadBend, 1/m). HUD depth z ~ 6 z
        // metres ahead, 1 m = 51.4 / z units (a 3.5 m lane is 180 units at z = 1). The offset is
        // taken from the bottom edge and squashed (tanh) so a junction turn still fits the panel.
        // Quantised: each step repaints the canvases (software rendering on the Pi).
        // Drawn straight (user, 2026-12-04): the bend swung the lane lines over the readouts
        // beside the road. roadBend stays in the backend interface; to draw it again:
        //   Math.round(root.roadBend / 0.0005) * 0.0005
        readonly property real bend: 0
        function pathX(k, d) {                 // lateral offset of a circle of curvature k at distance d [m]
            if (Math.abs(k) < 1e-5) return 0
            var kd = Math.min(1, Math.abs(k * d))
            return (1 - Math.sqrt(1 - kd * kd)) / k
        }
        function bx(z) {
            var raw = (pathX(bend, 6 * z) - pathX(bend, 6)) * 51.4 / z
            return 95 * Math.tanh(raw / 95)
        }
        // distance-band depths, band 0 = closest (the lead car stands at these depths). The
        // closest, z 1.3, keeps the car's bottom at y 238, above the lead distance drawn under
        // it (3.5); the farthest, z 2.9, is where it was.
        // (1.3 was set for the old vanishing row; with the horizon at 80 it put the closest car's
        // bottom at y 253, over the distance. 1.45: bottom at y 235, the number starts at 242.)
        function barZ(i) { return 1.2 + i * 0.45 }
        // lane line half-width at depth z (14 units wide at the bottom edge)
        function laneHW(z) { return 5 / z }

        // No road surface: the road is the black background between the lane lines. Tried: one
        // dark grey, a gradient (green-tinted steps in RGB565), 5..20 clean grey bands (steps show;
        // brighter bands looked washed out) and dithered blends (grainy / striped). Black read best.
        // predicted centre line: dim neutral grey, 8-level step (RGB565)
        readonly property color colCentre:   "#7B797B"   // clean grey (exact in RGB565)
        readonly property real zTop: (roadY0 - roadYh) / (roadTop - roadYh)
        Canvas {
            id: roadCentre
            x: 158 * root.u; y: 56 * root.u; width: 164 * root.u; height: 262 * root.u
            antialiasing: false
            renderStrategy: Canvas.Immediate
            readonly property real bend: hud.bend
            onBendChanged: requestPaint()
            // the nearest dash gives way to the lead distance while one is shown
            readonly property bool distShown: distDisp.text !== ""
            onDistShownChanged: requestPaint()
            onPaint: {
                var ctx = getContext("2d"), u = root.u, ox = 158, oy = 56
                ctx.reset()
                ctx.clearRect(0, 0, width, height)
                // predicted centre line down the middle: dashes of equal length on the road (one
                // every 0.5 of depth, half of it painted), so they shorten and close up far away.
                // Each dash a whole-pixel rectangle of one width: a tapered dash whose width falls
                // between two pixel counts broke into a wide and a narrow half on the aliased panel.
                ctx.fillStyle = hud.colCentre
                // the nearest dash (z 1.0..1.25, y 254..314) is left out while the lead distance
                // stands there (3.5); with no lead the line is drawn whole (user, 2026-12-04)
                // up to z 8 (y 144): nearer the horizon the dashes would merge into a line
                for (var z0 = 1.0; z0 < Math.min(8, hud.zTop); z0 += 0.5) {
                    var z1 = Math.min(hud.zTop, z0 + 0.25)
                    var top = Math.round((hud.rz(z1) - oy) * u), bot = Math.round((hud.rz(z0) - oy) * u)
                    var w = Math.max(1, Math.round(3 / (z0 + 0.125) * u))   // 3 px near: 5 looked heavy
                    ctx.fillRect(Math.round((hud.roadX + hud.bx(z0 + 0.125) - ox) * u - w / 2), top, w, Math.max(1, bot - top))
                }
            }
        }

        // Lane lines: solid, constant 6 px wide (both edges on the same regular 1:4 staircase);
        // one Canvas for both sides. Aliased, in pure green: the blended edge shades of an
        // antialiased line smear on the TN panel (lane-line test on the real panel).
        Canvas {
            id: laneLines
            readonly property color cl: root.sideColor(root.leftLevel)
            readonly property color cr: root.sideColor(root.rightLevel)
            x: 158 * root.u; y: 56 * root.u; width: 164 * root.u; height: 262 * root.u
            antialiasing: false
            renderStrategy: Canvas.Immediate
            readonly property real bend: hud.bend
            onClChanged: requestPaint()
            onCrChanged: requestPaint()
            onBendChanged: requestPaint()
            onPaint: {
                var ctx = getContext("2d")
                ctx.reset()
                ctx.clearRect(0, 0, width, height)
                var u = root.u, ox = 158, oy = 56
                // one quad of a line between two depths, as wide as the paint on a real road: 14 units
                // near, shrinking as 1/z (5 units at the top)
                function quad(side, zn, zf) {
                    var yn = hud.rz(zn), yf = hud.rz(zf)
                    var xn = hud.roadX + hud.bx(zn) + side * hud.rhw(zn), xf = hud.roadX + hud.bx(zf) + side * hud.rhw(zf)
                    var wn = hud.laneHW(zn), wf = hud.laneHW(zf)
                    // bent: widen the piece by its extra slant so the line keeps the straight one's thickness
                    var s0 = side * (hud.rhw(zf) - hud.rhw(zn)) / (yf - yn), s1 = (xf - xn) / (yf - yn)
                    var kw = Math.sqrt((1 + s1 * s1) / (1 + s0 * s0))
                    wn *= kw; wf *= kw
                    ctx.beginPath()
                    ctx.moveTo((xn - wn - ox) * u, (yn - oy) * u); ctx.lineTo((xn + wn - ox) * u, (yn - oy) * u)
                    ctx.lineTo((xf + wf - ox) * u, (yf - oy) * u); ctx.lineTo((xf - wf - ox) * u, (yf - oy) * u)
                    ctx.closePath(); ctx.fill()
                }
                var zTop = (hud.roadY0 - hud.roadYh) / (hud.roadTop - hud.roadYh)
                // a drift / departure colours the whole line on that side
                // straight: one quad (the regular staircase); bent: 12 pieces, equal steps on screen
                var n = Math.abs(hud.bend) < 1e-5 ? 1 : 12
                for (var side = -1; side <= 1; side += 2) {
                    ctx.fillStyle = side < 0 ? cl : cr
                    for (var k = 0; k < n; ++k) {
                        var yA = hud.rz(1.0) + (hud.rz(zTop) - hud.rz(1.0)) * k / n
                        var yB = hud.rz(1.0) + (hud.rz(zTop) - hud.rz(1.0)) * (k + 1) / n
                        quad(side, (hud.roadY0 - hud.roadYh) / (yA - hud.roadYh), (hud.roadY0 - hud.roadYh) / (yB - hud.roadYh))
                    }
                }
            }
        }

        // Lead car: placed by the measured distance, scaled by its depth, so it grows and moves
        // down as it gets closer. Inside a bar's distance band it glides from that bar towards the
        // next one, reaching it as that bar lights: it never jumps from bar to bar (it did, by a
        // whole bar step, when it stood on the highest lit bar). Lead lost: it follows the bars
        // running down. No car ahead: a ghost car at the far end (5 bars).
        readonly property var barEdges: [0, 12, 25, 40, 60]       // targetBars thresholds, metres
        function leadZ(d) {
            for (var i = 0; i < 4; ++i)
                if (d < barEdges[i + 1]) return barZ(i + (d - barEdges[i]) / (barEdges[i + 1] - barEdges[i]))
            return barZ(4)
        }
        Item {
            id: leadCar
            property real zAnim: root.rawLead ? hud.leadZ(root.distance) : hud.barZ(root.gapBars > 0 ? root.gapBars - 1 : 4)
            // follows a target that moves every frame without restarting an easing curve each time
            Behavior on zAnim { SmoothedAnimation { duration: 200; velocity: -1 } }
            readonly property real s: 1.3 * root.u / zAnim                  // design units -> px at this depth
            // only while a car is detected (and while a lost one fades out): no ghost car on an empty road
            visible: root.bulbCheck ? root.bootLit(6) : root.hasLead
            width: Math.round(48 * s); height: Math.round(30 * s)
            // the item only ever sits on whole pixels; its bottom rests on the bar's top edge
            x: Math.round((hud.roadX + hud.bx(zAnim)) * root.u - width / 2)
            y: Math.round(hud.rz(zAnim) * root.u - 7 * s - height)
            readonly property color c: root.bulbCheck ? (root.bootLit(6) ? root.colPrimary : root.colIdle) : !root.hasLead ? root.colIdle
                                       : root.readoutColor
            // rear view in a 48 x 30 design box: body, cabin with sloped pillars and wheels, every
            // corner chamfered; antialiased like the lane lines
            Canvas {
                anchors.fill: parent
                antialiasing: true
                renderStrategy: Canvas.Immediate
                readonly property color c: leadCar.c
                onCChanged: requestPaint()
                onWidthChanged: requestPaint()
                onHeightChanged: requestPaint()
                onPaint: {
                    var ctx = getContext("2d")
                    ctx.reset()
                    ctx.clearRect(0, 0, width, height)
                    ctx.scale(width / 48, height / 30)
                    ctx.fillStyle = c
                    var shapes = [
                        [[4, 11], [44, 11], [48, 15], [48, 21], [44, 25], [4, 25], [0, 21], [0, 15]],     // body
                        [[13, 1], [35, 1], [37, 3], [41, 12], [7, 12], [11, 3]],                          // cabin
                        [[4, 24], [14, 24], [14, 29], [13, 30], [5, 30], [4, 29]],                        // left wheel
                        [[34, 24], [44, 24], [44, 29], [43, 30], [35, 30], [34, 29]]                      // right wheel
                    ]
                    for (var k = 0; k < shapes.length; ++k) {
                        var p = shapes[k]
                        ctx.beginPath(); ctx.moveTo(p[0][0], p[0][1])
                        for (var j = 1; j < p.length; ++j) ctx.lineTo(p[j][0], p[j][1])
                        ctx.closePath(); ctx.fill()
                    }
                }
            }
        }

        // ---------------------------------------------------------------------
        // 3.5 Lead vehicle distance: in the lane, at the bottom, centred on the road (x 360),
        // under the lead car (its bottom reaches y 240 when it is closest): the digits in the
        // speed's face, 70 px (51 tall), "m" under them with the range error small and dim
        // beside it. While it is shown the nearest centre dash is left out so nothing runs
        // through it; with no lead nothing is drawn here and the centre line is whole again
        // (user, 2026-12-04: the road complete, not a no-value bar). (Also that day: no gap
        // bars, the distance down in the lane, in the middle, bigger, the unit under it.)
        // ---------------------------------------------------------------------
        DialNumber {
            id: distDisp
            x: 349 * root.u; y: 88 * root.u; width: 104 * root.u
            px: 64; u: root.u; align: "center"; crisp: !root.smoothEdges
            text: root.bulbCheck ? (root.bootLit(1) ? "88" : "") : root.distText
            color: root.bulbCheck || root.hasLead ? root.readoutColor : root.colPrimary
        }
        Row {
            id: distUnitRow
            x: 401 * root.u - width / 2
            anchors.top: distDisp.bottom; anchors.topMargin: 3 * root.u
            spacing: 5 * root.u
            visible: distDisp.text !== ""
            Text {
                id: distUnit
                text: "m"; color: root.colPrimary                  // always white, like "km/h"
                font.pixelSize: 17 * root.u; font.bold: true
            }
            Text {
                anchors.baseline: distUnit.baseline
                text: root.bootLit(7) ? "±8" : root.bulbCheck ? "" : root.distErrText
                color: root.colSecondary                           // the error: small and dim
                font.pixelSize: 13 * root.u; font.bold: true
                visible: text !== ""
            }
        }

        // ---------------------------------------------------------------------
        // 3.6 FCW: whole-screen red frame flashes (peripheral-vision cue)
        // ---------------------------------------------------------------------
        PixRect {
            anchors.fill: parent
            borderColor: root.colDanger
            borderWidth: 5 * root.u
            radius: 6 * root.u
            visible: root.collision && root.blink
            z: 100
        }

        // ---------------------------------------------------------------------
        // 3.7 Setup pages (touch), before the ADAS screen: 1 mounting the camera, 2 the car's
        // dimensions (camera -> front bumper, body width). Shown at every start; a long press on the HUD while standing still (speed 0 or no
        // speed source), never under way, opens page 2 again. --setup: at start on a desk.
        // ---------------------------------------------------------------------
        MouseArea {
            anchors.fill: parent
            enabled: !setupPages.visible
            // The journal showed the pages reopening 2-3.5 s after every "Bắt đầu lái" (user,
            // 2026-12-05: "bấm bắt đầu lái mà nó toàn quay lại"): a press that began within 2 s
            // of closing them is the tail of that tap (or the panel's ghost), not a request.
            property double t0: 0
            onPressed: { t0 = Date.now(); console.log("[Touch] hud press at " + Math.round(mouse.x) + "," + Math.round(mouse.y) + ", " + Math.round(t0 - setupPages.closedAt) + " ms after setup") }
            onReleased: console.log("[Touch] hud release after " + Math.round(Date.now() - t0) + " ms")
            onPressAndHold: {
                if (t0 - setupPages.closedAt < 2000) { console.log("[Touch] hud hold ignored (too soon after setup)"); return }
                if (!root.bulbCheck && (!root.obdOk || root.speed === 0 || root.mock)) setupPages.open(1)
            }
        }
        SetupWizard {
            id: setupPages
            textCrisp: Qt.application.arguments.indexOf("--setup-smooth") < 0
            anchors.fill: parent
            u: root.u
            crisp: !root.smoothEdges
            colText: root.colPrimary; colDim: root.colSecondary; colLine: root.colHold; colBox: root.colIdle
            colOk: root.colSafe; colBad: root.colCaution
            // never in the way of a moving car; --setup-idle <ms> changes the no-touch limit (0 = off)
            moving: !root.mock && root.obdOk && root.speed > 0
            idleCloseMs: { var a = Qt.application.arguments, i = a.indexOf("--setup-idle"); return i >= 0 && i + 1 < a.length ? parseInt(a[i + 1]) : 30000 }
            // EVERY start: logo -> page 1 -> page 2 -> HMI (user, 2026-12-05; showing them only
            // until the first save was my shortcut and was rejected). Saved values are preloaded.
            // Desk runs without the backend (qmlrun --mock) show them only with --setup;
            // --no-setup skips them.
            function openAtStart() {
                var a = Qt.application.arguments
                if (a.indexOf("--no-setup") >= 0) return
                if (a.indexOf("--setup") >= 0 || hasWorker) open(a.indexOf("--setup-page2") >= 0 ? 1 : 0)
            }
            Component.onCompleted: if (!logoPage.visible) openAtStart()
        }
        // service: touch calibration targets (see TouchTargets.qml)
        TouchTargets { anchors.fill: parent; u: root.u; visible: Qt.application.arguments.indexOf("--touch-cal") >= 0 }
        // 3.8 Start sequence (user, 2026-12-05): logo -> setup pages (until saved once) -> HMI.
        // Not with --screenshot (the desk shots keep their timings) unless --logo; --no-logo skips it.
        LogoSplash {
            id: logoPage
            anchors.fill: parent
            u: root.u
            win: root
            crisp: !root.smoothEdges
            colText: root.colPrimary; colDim: root.colSecondary; colRing: root.colHold; colLane: root.colSafe
            visible: Qt.application.arguments.indexOf("--no-logo") < 0
                     && (root.shotPath === "" || Qt.application.arguments.indexOf("--logo") >= 0)
            onDone: setupPages.openAtStart()
        }
    }

    // =========================================================================
    // 4. DESK-TEST KEYS (only with --debug-keys, never active in the kiosk)
    // =========================================================================
    Item {
        anchors.fill: parent
        focus: root.debugKeys
        Keys.onPressed: {
            if (!root.debugKeys) return
            if (event.key === Qt.Key_R) { root.displayRotation = root.displayRotation === 0 ? 180 : 0; event.accepted = true }
            else if (event.key === Qt.Key_A || event.key === Qt.Key_Left)  { root.dbgTurnLeft = !root.dbgTurnLeft; event.accepted = true }
            else if (event.key === Qt.Key_D || event.key === Qt.Key_Right) { root.dbgTurnRight = !root.dbgTurnRight; event.accepted = true }
        }
    }
}