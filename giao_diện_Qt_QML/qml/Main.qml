import QtQuick 2.12
import QtQuick.Window 2.12
import "hud_draw.js" as Draw

// =============================================================================
// ADAS HMI — 3.5" 480x320. Redesigned 2026-12-08 (the segment-LCD cluster it replaces is
// ../Main.qml.before_redesign_20261208): top bar, speed ring, road card; see section 3.
// Backend interface, derived state, bulb check, setup pages and logo are unchanged.
// Canvas + Text only: renders on linuxfb + QT_QUICK_BACKEND=software.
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
    readonly property int    speed:       hasBackend ? adasBackend.speed : 0
    readonly property real   distance:    hasBackend ? adasBackend.leadDist : -1.0
    readonly property string laneStatus:  hasBackend ? adasBackend.laneStatus : "NORMAL"
    readonly property string laneOffset:  hasBackend ? adasBackend.laneOffset : "+0.00m"
    readonly property int    threat:      hasBackend ? adasBackend.threatLevel : 0
    readonly property string sourceState: (hasBackend && typeof adasBackend.sourceState !== "undefined") ? adasBackend.sourceState : "LIVE"
    readonly property bool   aiHealthy:   (hasBackend && typeof adasBackend.aiHealthy !== "undefined") ? adasBackend.aiHealthy : true
    // "off", "no_device", "no_elm", "no_car", "ok" (obd_reader.hpp); an older backend has no OBD: treat as ok
    // 1/m, + = the road ahead bends right: the lanes' curve, or the predicted path while turning
    readonly property real   roadBend:    hasBackend && typeof adasBackend.roadBend !== "undefined" ? adasBackend.roadBend : 0.0
    readonly property string obdState:    hasBackend && typeof adasBackend.obdState !== "undefined" ? adasBackend.obdState : "ok"
    // camera self-calibration 0..100, -1 = calibrated
    // Wi-Fi hotspot / Bluetooth really up (broadcasting or connected): white telltales, else dark
    readonly property bool   wifiOn:      hasBackend && typeof adasBackend.wifiOn !== "undefined" ? adasBackend.wifiOn : false
    readonly property bool   btOn:        hasBackend && typeof adasBackend.btOn !== "undefined" ? adasBackend.btOn : false
    readonly property bool   btConnected: hasBackend && typeof adasBackend.btConnected !== "undefined" ? adasBackend.btConnected : false
    readonly property int    calibProgress: hasBackend && typeof adasBackend.calibProgress !== "undefined" ? adasBackend.calibProgress : -1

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
    property bool dbgTurnLeft: false
    property bool dbgTurnRight: false
    readonly property bool turnLeftActive:  (hasBackend && adasBackend.turnLeft === true)  || dbgTurnLeft
    readonly property bool turnRightActive: (hasBackend && adasBackend.turnRight === true) || dbgTurnRight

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
    readonly property bool rawLead: distance > 0 && distance <= 90.0
    // Lead shown on the panel: also while a lost lead fades out (see shownBars), so a dropped
    // detection never makes the readout vanish at once
    readonly property bool hasLead: rawLead || shownBars > 0
    // last measurement, held while a lost lead fades out
    property real lastDist: 0
    property int lastThreat: 0
    // test the value itself: inside the handler rawLead may not be re-evaluated yet
    onDistanceChanged: if (distance > 0 && distance <= 90.0) lastDist = distance
    // Taken once both values have settled: when the lead vanishes the threat falls to 0 a
    // moment before the distance goes, and reading it at once made the held car and number
    // turn white for the fade-out right after being red (seen on the panel, 2026-12-08).
    function holdThreat() { if (distance > 0 && distance <= 90.0) lastThreat = threat }
    onThreatChanged: Qt.callLater(holdThreat)
    readonly property real leadDist: rawLead ? distance : lastDist
    readonly property int leadThreat: rawLead ? threat : lastThreat
    readonly property bool hasLane: laneStatus !== "NO_LANE"
    readonly property bool hasVideo: hasBackend && sourceState !== "NO_CAMERA" && sourceState !== "CAMERA_LOST"

    // Lane state per side: 0 = OK, 1 = drift (amber, steady), 2 = departure (red, blinking)
    // lane warning switched off on the settings page: the lines stay green, nothing flashes
    readonly property bool laneWarnOn: settingsPage.laneOn
    readonly property int leftLevel:  !laneWarnOn || turnLeftActive  ? 0 : laneStatus === "DEPARTURE_LEFT"  ? 2 : laneStatus === "DRIFT_LEFT"  ? 1 : 0
    readonly property int rightLevel: !laneWarnOn || turnRightActive ? 0 : laneStatus === "DEPARTURE_RIGHT" ? 2 : laneStatus === "DRIFT_RIGHT" ? 1 : 0
    readonly property int laneLevel: Math.max(leftLevel, rightLevel)

    readonly property bool collision: threat >= 2
    readonly property bool obdOk: obdState === "ok"
    readonly property color speedColor: colPrimary
    // The dial's own colours (user, 2026-12-04, after a red ring / blue ticks / green arc try
    // that "did not go together"): the frame neutral like a production cluster, colour only
    // where it means something. The ring as dim as an unlit telltale (user: "mờ giống các biểu
    // tượng ở thanh trên"); grey ticks; the fill arc in the lane lines' green.
    readonly property color colDialRing:  colIdle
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
        // 3.1-3.5 The display (redesign 2026-12-08, chosen by the user from HudConcepts.qml /
        // HudPro.qml): a top bar pill, the speed ring left, the road card right. One message,
        // one place:
        //   speed            the number in the ring; the arc on a fixed 0..160 scale
        //   car ahead        a car standing in the lane, nearer = larger, its distance below;
        //                    car and number turn amber, then red (with the card's red border)
        //   lane departure   that lane line thicker, amber (drift) or red flashing
        //   system           top bar: a dim mark while fine, its colour when not
        // Drawn by hud_draw.js into three canvases, each repainted only when its own inputs
        // change and at most every 80 ms (software rendering on the Pi).
        // ---------------------------------------------------------------------
        FontLoader { id: faceB; source: Qt.resolvedUrl("Ubuntu-B.ttf") }
        readonly property string face: faceB.status === FontLoader.Ready ? faceB.name : "DejaVu Sans"
        // greys: multiples of 8 (exact, neutral in RGB565)
        readonly property var pal: ({ white: "#FFFFFF", amber: "" + root.colCaution, red: "" + root.colDanger, card: "#101010", lane: "#181818",
                                      track: "#202020", off: "#303030", dim: "#505050",
                                      label: "#FFFFFF" })      // units white (user, 2026-12-08): the mid grey smeared on the panel
        readonly property color colOffIcon: "#303030"
        function lineColor(level) {
            if (root.bulbCheck) return root.bootLit(1) ? root.colSafe : "#303030"
            if (!root.hasLane || root.degraded) return "#505050"            // no lane / no camera / AI starting
            if (root.laneStatus === "HOLD") return "#404040"                // lines lost: held
            if (level === 2) return root.blink ? root.colDanger : "#400000"
            if (level === 1) return root.colCaution
            return root.colLane
        }
        Canvas {
            id: barCv
            x: 0; y: 0; width: root.width; height: Math.round(50 * root.u)
            antialiasing: root.smoothEdges; renderStrategy: Canvas.Immediate
            readonly property var st: ({
                wifi: "" + (root.bootLit(1) || (!root.bulbCheck && root.wifiOn) ? root.colPrimary : hud.colOffIcon),
                bt:   "" + (root.bootLit(2) ? root.colPrimary : root.bulbCheck || !root.btOn ? hud.colOffIcon : root.btConnected ? root.colBtLink : root.colPrimary),
                warn: "" + (root.bulbCheck ? (root.bootLit(3) ? root.colDanger : hud.colOffIcon)
                            : root.collision ? (root.blink ? root.colDanger : "#400000") : root.threat === 1 ? root.colCaution : hud.colOffIcon),
                ai:   "" + (root.bulbCheck ? (root.bootLit(4) ? root.colCaution : hud.colOffIcon)
                            : root.hasVideo && !root.aiHealthy ? (root.blinkSlow ? root.colCaution : hud.colOffIcon) : hud.colOffIcon),
                cam:  "" + (root.bulbCheck ? (root.bootLit(5) ? root.colCaution : hud.colOffIcon)
                            : root.sourceState === "CAMERA_LOST" ? root.colDanger : !root.hasVideo ? root.colCaution
                            : root.showCalib ? root.colCaution : hud.colOffIcon),
                calib: root.showCalib ? Math.max(0, Math.min(100, root.calibProgress)) + "%" : "",
                calibFrac: root.showCalib ? Math.max(0, Math.min(100, root.calibProgress)) / 100 : -1 })
            readonly property string key: JSON.stringify(st) + hud.face + width
            property bool dirty: false
            onKeyChanged: dirty = true
            Timer { interval: 80; repeat: true; running: barCv.dirty; triggeredOnStart: true; onTriggered: { barCv.dirty = false; barCv.requestPaint() } }
            onPaint: {
                var ctx = getContext("2d"); ctx.reset(); ctx.fillStyle = "#000000"; ctx.fillRect(0, 0, width, height)
                ctx.scale(root.u, root.u); Draw.topBar(ctx, hud.pal, hud.face, st)
            }
        }
        Canvas {
            id: gaugeCv
            x: 0; y: Math.round(50 * root.u); width: Math.round(240 * root.u); height: root.height - y
            antialiasing: root.smoothEdges; renderStrategy: Canvas.Immediate
            // no speed source: "OBD chưa kết nối" in the ring (a 0 would read as standing still)
            readonly property var st: root.bulbCheck ? ({ text: root.bootLit(1) ? "888" : "", frac: root.bootLevel / 7, noObd: false })
                                    : ({ text: root.obdOk ? root.speedText : "", frac: root.obdOk ? Math.min(1, root.speed / 160) : 0, noObd: !root.obdOk })
            readonly property string key: JSON.stringify(st) + hud.face + width
            property bool dirty: false
            onKeyChanged: dirty = true
            Timer { interval: 80; repeat: true; running: gaugeCv.dirty; triggeredOnStart: true; onTriggered: { gaugeCv.dirty = false; gaugeCv.requestPaint() } }
            onPaint: {
                var ctx = getContext("2d"); ctx.reset(); ctx.fillStyle = "#000000"; ctx.fillRect(0, 0, width, height)
                ctx.scale(root.u, root.u); ctx.translate(0, -50); Draw.gauge(ctx, hud.pal, hud.face, st)
            }
        }
        Canvas {
            id: roadCv
            x: Math.round(240 * root.u); y: Math.round(50 * root.u); width: root.width - x; height: root.height - y
            antialiasing: root.smoothEdges; renderStrategy: Canvas.Immediate
            readonly property var st: root.bulbCheck
                ? ({ surface: true, cl: "" + hud.lineColor(0), cr: "" + hud.lineColor(0), ll: 0, lr: 0, lead: root.bootLit(6), dist: 30,
                     distText: root.bootLit(1) ? "88" : "", col: "" + root.colPrimary, border: false })
                : ({ surface: root.hasLane && !root.degraded,
                     cl: "" + hud.lineColor(root.leftLevel), cr: "" + hud.lineColor(root.rightLevel), ll: root.leftLevel, lr: root.rightLevel,
                     // no camera / AI not running: whatever was measured is stale, show no car
                     lead: root.hasLead && !root.degraded, dist: Math.round(root.leadDist * 2) / 2, distText: root.degraded ? "" : root.distText,
                     col: "" + root.readoutColor, border: false })   // collision: the outer frame only (user, 2026-12-08)
            readonly property string key: JSON.stringify(st) + hud.face + width
            property bool dirty: false
            onKeyChanged: dirty = true
            Timer { interval: 80; repeat: true; running: roadCv.dirty; triggeredOnStart: true; onTriggered: { roadCv.dirty = false; roadCv.requestPaint() } }
            onPaint: {
                var ctx = getContext("2d"); ctx.reset(); ctx.fillStyle = "#000000"; ctx.fillRect(0, 0, width, height)
                ctx.scale(root.u, root.u); ctx.translate(-240, -50); Draw.road(ctx, hud.pal, hud.face, st)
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
            enabled: !setupPages.visible && !settingsPage.visible
            // The journal showed the pages reopening 2-3.5 s after every "Bắt đầu lái" (user,
            // 2026-12-05: "bấm bắt đầu lái mà nó toàn quay lại"): a press that began within 2 s
            // of closing them is the tail of that tap (or the panel's ghost), not a request.
            property double t0: 0
            onPressed: { t0 = Date.now(); console.log("[Touch] hud press at " + Math.round(mouse.x) + "," + Math.round(mouse.y) + ", " + Math.round(t0 - setupPages.closedAt) + " ms after setup") }
            onReleased: console.log("[Touch] hud release after " + Math.round(Date.now() - t0) + " ms")
            onPressAndHold: {
                if (t0 - setupPages.closedAt < 2000) { console.log("[Touch] hud hold ignored (too soon after setup)"); return }
                if (!root.bulbCheck && (!root.obdOk || root.speed === 0)) setupPages.open(1)
            }
        }
        // ---- letters and digits: SnapText (crisp), each repainted only when its own text changes
        // base(px): where SnapText puts the baseline inside its item
        function base(px) { return Math.round(px * 0.95) + 1 }
        SnapText {                                            // the speed
            readonly property real p: (text.length >= 3 ? 74 : 94) * root.u
            family: hud.face; crisp: !root.smoothEdges; halign: "center"; px: p
            x: 123 * root.u - width / 2; y: 211 * root.u - hud.base(p)
            text: gaugeCv.st.noObd ? "" : gaugeCv.st.text; color: root.colPrimary
        }
        SnapText {
            // its baseline on the row of the lane's near end in the other card (y 244; user, 2026-12-08),
            // which is also where the ring's arc ends: the unit sits in the ring's opening
            family: hud.face; crisp: !root.smoothEdges; halign: "center"; px: 26 * root.u
            x: 123 * root.u - width / 2; y: 244 * root.u - hud.base(px)
            text: "km/h"; color: root.colPrimary             // units white (user, 2026-12-08)
        }
        SnapText {                                            // no speed source
            visible: gaugeCv.st.noObd
            family: hud.face; crisp: !root.smoothEdges; halign: "center"; px: 44 * root.u
            x: 123 * root.u - width / 2; y: 190 * root.u - hud.base(px)
            text: "OBD"; color: root.colCaution
        }
        SnapText {
            visible: gaugeCv.st.noObd
            family: hud.face; crisp: !root.smoothEdges; halign: "center"; px: 22 * root.u
            x: 123 * root.u - width / 2; y: 216 * root.u - hud.base(px)
            text: "chưa kết nối"; color: root.colCaution
        }
        SnapText {                                            // the lead distance, its right edge fixed, "m" after it
            family: hud.face; crisp: !root.smoothEdges; halign: "right"; px: 50 * root.u
            x: (roadCv.st.distText.length >= 2 ? 372 : 358) * root.u - width; y: 299 * root.u - hud.base(px)
            text: roadCv.st.distText; color: roadCv.st.col
        }
        SnapText {
            visible: roadCv.st.distText !== ""
            family: hud.face; crisp: !root.smoothEdges; halign: "left"; px: 26 * root.u
            x: (roadCv.st.distText.length >= 2 ? 380 : 366) * root.u; y: 299 * root.u - hud.base(px)
            text: "m"; color: root.colPrimary
        }
        // Calibration hint (user, 2026-12-08): the first time the self-calibration is seen
        // running after the HUD opens, a line across the bottom for 8 s. The calibration only
        // collects above 30 km/h (calibration_manager.hpp, min_speed_kph).
        property bool calibHintShown: false
        Timer { id: calibHint; interval: 8000 }
        Connections {
            target: root
            onShowCalibChanged: if (root.showCalib && !hud.calibHintShown) { hud.calibHintShown = true; calibHint.restart() }
        }
        Item {
            visible: calibHint.running && root.showCalib && !root.bulbCheck      // gone at once when the calibration ends
            z: 50
            x: 12 * root.u; y: 262 * root.u; width: 456 * root.u; height: 48 * root.u
            // crisp parts (PixRect, SnapText): a Rectangle's radius and a Text are always smoothed here
            PixRect { anchors.fill: parent; radius: 16 * root.u; color: "#202020" }
            PixRect { anchors.fill: parent; radius: 16 * root.u; borderColor: root.colCaution; borderWidth: Math.max(1, Math.round(2 * root.u)) }
            SnapText {
                family: hud.face; crisp: !root.smoothEdges; halign: "center"
                x: parent.width / 2 - width / 2; y: 9 * root.u
                text: "Vui lòng chạy trên 30 km/h để hiệu chỉnh"; color: root.colPrimary; px: 22 * root.u
            }
        }
        // the gear at the right end of the top bar opens the settings page
        TapArea {
            x: 404 * root.u; y: 0; width: 76 * root.u; height: 50 * root.u
            enabled: !setupPages.visible && !settingsPage.visible && !root.bulbCheck
            name: "gear"
            onTapped: settingsPage.open()
        }
        SettingsPage {
            id: settingsPage
            anchors.fill: parent
            u: root.u; face: hud.face; crisp: !root.smoothEdges
            moving: root.obdOk && root.speed > 0
            onVehicleRequested: setupPages.open(1)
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
            moving: root.obdOk && root.speed > 0
            idleCloseMs: { var a = Qt.application.arguments, i = a.indexOf("--setup-idle"); return i >= 0 && i + 1 < a.length ? parseInt(a[i + 1]) : 30000 }
            // EVERY start: logo -> page 1 -> page 2 -> HMI (user, 2026-12-05; showing them only
            // until the first save was my shortcut and was rejected). Saved values are preloaded.
            // Desk runs without the backend (qmlrun) show them only with --setup;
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