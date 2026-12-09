import QtQuick 2.12
import QtQuick.Window 2.12

// =============================================================================
// HUD concepts for review on the desk (2026-12-08). NOT the panel's HUD (Main.qml).
//   qmlrun qml/HudConcepts.qml --concept A|B|C [--scene 0..8]     (no --scene: animated)
//   --screenshot <png>: save and quit
// Three complete layouts drawn from the same state, each in one Canvas, so they can be
// compared before one is built properly.
// =============================================================================
Window {
    id: root
    width: 480; height: 320; visible: true; color: "#000000"
    title: "ADAS HUD concept " + concept
    function arg(n, d) { var a = Qt.application.arguments, i = a.indexOf(n); return i >= 0 && i + 1 < a.length ? a[i + 1] : d }
    readonly property string concept: arg("--concept", "A")
    readonly property int scene: parseInt(arg("--scene", "-1"))
    readonly property string shotPath: arg("--screenshot", "")
    readonly property real u: Math.min(width / 480, height / 320)

    readonly property color cWhite: "#FFFFFF"
    readonly property color cGreen: "#00B000"
    readonly property color cAmber: "#FF7A00"
    readonly property color cRed:   "#FF0000"
    readonly property color cBlue:  "#0038FF"
    readonly property color cCard:  "#101010"
    readonly property color cTrack: "#282828"
    readonly property color cDim:   "#505050"
    readonly property color cLabel: "#B0B0B0"

    // state: speed, obd, dist (<0 none), threat 0..2, l / r lane level 0..2, lane (tracked), cam "ok|wait|lost", calib -1|0..100, ai, wifi, bt 0|1|2
    readonly property var scenes: [
        { speed: 72, obd: true, dist: 34, threat: 0, l: 0, r: 0, lane: true, cam: "ok", calib: -1, ai: true, wifi: true, bt: 2 },
        { speed: 54, obd: true, dist: -1, threat: 0, l: 0, r: 0, lane: true, cam: "ok", calib: -1, ai: true, wifi: true, bt: 2 },
        { speed: 32, obd: true, dist: 16, threat: 1, l: 0, r: 0, lane: true, cam: "ok", calib: -1, ai: true, wifi: true, bt: 2 },
        { speed: 78, obd: true, dist: 6,  threat: 2, l: 0, r: 0, lane: true, cam: "ok", calib: -1, ai: true, wifi: true, bt: 2 },
        { speed: 84, obd: true, dist: 28, threat: 0, l: 2, r: 0, lane: true, cam: "ok", calib: -1, ai: true, wifi: true, bt: 2 },
        { speed: 61, obd: true, dist: -1, threat: 0, l: 0, r: 1, lane: true, cam: "ok", calib: -1, ai: true, wifi: true, bt: 2 },
        { speed: 0,  obd: false, dist: 40, threat: 0, l: 0, r: 0, lane: false, cam: "ok", calib: -1, ai: true, wifi: true, bt: 1 },
        { speed: 108, obd: true, dist: -1, threat: 0, l: 0, r: 0, lane: false, cam: "lost", calib: -1, ai: true, wifi: false, bt: 2 },
        { speed: 47, obd: true, dist: 52, threat: 0, l: 0, r: 0, lane: true, cam: "ok", calib: 45, ai: true, wifi: true, bt: 2 } ]
    property real t: 0
    property bool blink: true
    function mockState(t) {
        var o = { speed: Math.max(0, Math.round(55 + 25 * Math.sin(t / 4) + 8 * Math.sin(t / 1.3))), obd: t % 47 < 42, dist: -1, threat: 0,
                  l: 0, r: 0, lane: true, cam: "ok", calib: -1, ai: true, wifi: t % 33 < 28, bt: t % 20 < 12 ? 2 : 1 }
        var lp = t % 13
        if (lp < 10) { o.dist = 70 - 64 * lp / 10; o.threat = o.dist < 12 ? 2 : o.dist < 22 ? 1 : 0 }
        var lanes = [0, 0, -1, -2, 0, 0, 1, 2, 0, 0], lk = lanes[Math.floor(t / 1.5) % lanes.length]
        o.l = lk < 0 ? -lk : 0; o.r = lk > 0 ? lk : 0
        var f = t % 60
        if (f >= 40 && f < 43) { o.cam = "lost"; o.lane = false; o.dist = -1; o.threat = 0 }
        else if (f >= 45 && f < 50) o.calib = Math.round((f - 45) / 5 * 100)
        return o
    }
    readonly property var s: scene >= 0 ? scenes[scene] : mockState(t)
    Timer { interval: 100; repeat: true; running: root.scene < 0; onTriggered: root.t += 0.1 }
    Timer { interval: 200; repeat: true; running: root.scene < 0; onTriggered: root.blink = !root.blink }
    Timer { interval: 1200; running: root.shotPath !== ""; onTriggered: cv.grabToImage(function(r) { r.saveToFile(root.shotPath); Qt.quit() }) }
    onSChanged: cv.requestPaint()
    onBlinkChanged: cv.requestPaint()

    Canvas {
        id: cv
        anchors.fill: parent
        antialiasing: true
        renderStrategy: Canvas.Immediate
        onWidthChanged: requestPaint()
        onHeightChanged: requestPaint()

        // ---------------------------------------------------------------- helpers
        function rr(ctx, x, y, w, h, r) {
            ctx.beginPath(); ctx.moveTo(x + r, y); ctx.lineTo(x + w - r, y); ctx.quadraticCurveTo(x + w, y, x + w, y + r)
            ctx.lineTo(x + w, y + h - r); ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h); ctx.lineTo(x + r, y + h)
            ctx.quadraticCurveTo(x, y + h, x, y + h - r); ctx.lineTo(x, y + r); ctx.quadraticCurveTo(x, y, x + r, y); ctx.closePath()
        }
        function txt(ctx, s, x, y, px, col, align) {
            ctx.font = "bold " + px + "px sans-serif"; ctx.fillStyle = col; ctx.textAlign = align || "center"; ctx.textBaseline = "alphabetic"
            ctx.fillText(s, x, y)
        }
        function tw(ctx, s, px) { ctx.font = "bold " + px + "px sans-serif"; return ctx.measureText(s).width }
        function threatCol(th) { return th >= 2 ? root.cRed : th === 1 ? root.cAmber : root.cWhite }
        function sideCol(level, lane) {
            if (!lane) return root.cDim
            return level === 2 ? (root.blink ? root.cRed : "#400000") : level === 1 ? root.cAmber : root.cGreen
        }
        // car from behind, w wide, standing on (cx, by)
        function carRear(ctx, cx, by, w, col) {
            var k = w / 48
            ctx.save(); ctx.translate(cx - w / 2, by - 30 * k); ctx.scale(k, k)
            ctx.fillStyle = col
            rr(ctx, 4, 22, 10, 8, 2); ctx.fill(); rr(ctx, 34, 22, 10, 8, 2); ctx.fill()
            rr(ctx, 0, 11, 48, 15, 4.5); ctx.fill()
            ctx.beginPath(); ctx.moveTo(7, 13); ctx.lineTo(11.5, 3); ctx.quadraticCurveTo(12.5, 1, 15, 1); ctx.lineTo(33, 1)
            ctx.quadraticCurveTo(35.5, 1, 36.5, 3); ctx.lineTo(41, 13); ctx.closePath(); ctx.fill()
            ctx.fillStyle = "#000000"
            ctx.beginPath(); ctx.moveTo(14.5, 4); ctx.lineTo(33.5, 4); ctx.lineTo(36.3, 10.5); ctx.lineTo(11.7, 10.5); ctx.closePath(); ctx.fill()
            rr(ctx, 3, 14.5, 9, 3.5, 1.5); ctx.fill(); rr(ctx, 36, 14.5, 9, 3.5, 1.5); ctx.fill()
            rr(ctx, 18.5, 18, 11, 4.5, 1); ctx.fill()
            ctx.restore()
        }
        // car from above (nose up), centred on (cx, cy)
        function carTop(ctx, cx, cy, w, col) {
            var h = w * 2
            ctx.fillStyle = col; rr(ctx, cx - w / 2, cy - h / 2, w, h, w * 0.3); ctx.fill()
            ctx.fillStyle = "#000000"
            rr(ctx, cx - w * 0.36, cy - h * 0.24, w * 0.72, h * 0.16, w * 0.1); ctx.fill()
            rr(ctx, cx - w * 0.34, cy + h * 0.2, w * 0.68, h * 0.1, w * 0.08); ctx.fill()
        }
        function icWifi(ctx, x, y, col) {          // 28 x 22 box at (x, y)
            ctx.fillStyle = col
            var r = [[6, 9], [11, 14], [16, 19]], a0 = -0.75 * Math.PI, a1 = -0.25 * Math.PI
            for (var k = 0; k < 3; ++k) { ctx.beginPath(); ctx.arc(x + 14, y + 21, r[k][1], a0, a1, false); ctx.arc(x + 14, y + 21, r[k][0], a1, a0, true); ctx.closePath(); ctx.fill() }
            ctx.beginPath(); ctx.arc(x + 14, y + 19.5, 2.5, 0, 2 * Math.PI); ctx.fill()
        }
        function icBt(ctx, x, y, col) {            // 14 x 24
            ctx.strokeStyle = col; ctx.lineWidth = 2.2; ctx.lineJoin = "miter"; ctx.beginPath()
            ctx.moveTo(x + 2, y + 7); ctx.lineTo(x + 12, y + 16.5); ctx.lineTo(x + 7, y + 21.5); ctx.lineTo(x + 7, y + 2.5); ctx.lineTo(x + 12, y + 7.5); ctx.lineTo(x + 2, y + 17); ctx.stroke()
        }
        function icCam(ctx, x, y, col) {           // 30 x 22
            ctx.fillStyle = col; rr(ctx, x, y + 4, 30, 18, 3); ctx.fill(); rr(ctx, x + 9, y, 12, 6, 2); ctx.fill()
            ctx.fillStyle = "#000000"; ctx.beginPath(); ctx.arc(x + 15, y + 13, 6, 0, 2 * Math.PI); ctx.fill()
            ctx.fillStyle = col; ctx.beginPath(); ctx.arc(x + 15, y + 13, 3, 0, 2 * Math.PI); ctx.fill()
        }
        function icWarn(ctx, cx, y, h, col) {      // triangle h tall, top at (cx, y)
            var w = h * 1.16
            ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(cx, y); ctx.lineTo(cx + w / 2, y + h); ctx.lineTo(cx - w / 2, y + h); ctx.closePath(); ctx.fill()
            ctx.fillStyle = "#000000"; ctx.fillRect(cx - h * 0.055, y + h * 0.36, h * 0.11, h * 0.34); ctx.fillRect(cx - h * 0.055, y + h * 0.78, h * 0.11, h * 0.11)
        }
        // status: only what has something to say is drawn (dark cockpit). Left: connectivity. Right: camera / AI faults.
        function status(ctx, s, xl, xr, y) {
            if (s.wifi) icWifi(ctx, xl, y + 1, root.cWhite)
            if (s.bt > 0) icBt(ctx, xl + 40, y, s.bt === 2 ? root.cBlue : root.cWhite)
            var cc = s.cam === "lost" ? root.cRed : s.cam === "wait" || s.calib >= 0 ? root.cAmber : ""
            if (cc !== "") {
                icCam(ctx, xr - 30, y + 1, cc)
                if (s.calib >= 0) txt(ctx, s.calib + "%", xr - 38, y + 21, 22, root.cAmber, "right")
            }
        }
        function icAi(ctx, x, y, col) {            // 26 x 26: a chip with "AI" cut out
            ctx.fillStyle = col; rr(ctx, x + 4, y + 4, 18, 18, 3); ctx.fill()
            for (var k = 0; k < 3; ++k) { ctx.fillRect(x, y + 7 + 5 * k, 4, 2); ctx.fillRect(x + 22, y + 7 + 5 * k, 4, 2); ctx.fillRect(x + 7 + 5 * k, y, 2, 4); ctx.fillRect(x + 7 + 5 * k, y + 22, 2, 4) }
            ctx.font = "bold 11px sans-serif"; ctx.fillStyle = "#000000"; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText("AI", x + 13, y + 13.5)
        }
        // Top bar (concept A): one pill the colour of the road card, every icon in its own fixed
        // place. Connectivity left, the warning in the middle, the ADAS system right. An icon
        // with nothing to report stays as a dim mark, so the bar never changes shape.
        function topBar(ctx, s) {
            var off = "#303030"
            ctx.fillStyle = root.cCard; rr(ctx, 12, 6, 456, 36, 18); ctx.fill()
            icWifi(ctx, 28, 12, s.wifi ? root.cWhite : off)
            icBt(ctx, 72, 12, s.bt === 2 ? root.cBlue : s.bt === 1 ? root.cWhite : off)
            ctx.fillStyle = root.cTrack; ctx.fillRect(100, 14, 2, 20); ctx.fillRect(378, 14, 2, 20)
            icWarn(ctx, 240, 11, 26, s.threat >= 2 ? (root.blink ? root.cRed : "#400000") : s.threat === 1 ? root.cAmber : off)
            icAi(ctx, 392, 11, s.ai ? off : root.cAmber)
            var cc = s.cam === "lost" ? root.cRed : s.cam === "wait" || s.calib >= 0 ? root.cAmber : off
            icCam(ctx, 426, 13, cc)
            if (s.calib >= 0) txt(ctx, s.calib + "%", 368, 32, 22, root.cAmber, "right")
        }
        function fcwFrame(ctx, s) {
            if (s.threat >= 2 && root.blink) { ctx.strokeStyle = root.cRed; ctx.lineWidth = 6; rr(ctx, 3, 3, 474, 314, 8); ctx.stroke() }
        }
        // one lane line in perspective: centre cx, horizon yh, bottom y0, from depth z0 to z1; hw0 lane half-width, lw0 line half-width (both at z 1)
        function laneLine(ctx, side, cx, yh, y0, hw0, lw0, z0, z1, col) {
            function Y(z) { return yh + (y0 - yh) / z }
            ctx.fillStyle = col; ctx.beginPath()
            ctx.moveTo(cx + side * hw0 / z0 - lw0 / z0, Y(z0)); ctx.lineTo(cx + side * hw0 / z0 + lw0 / z0, Y(z0))
            ctx.lineTo(cx + side * hw0 / z1 + Math.max(0.6, lw0 / z1), Y(z1)); ctx.lineTo(cx + side * hw0 / z1 - Math.max(0.6, lw0 / z1), Y(z1)); ctx.closePath(); ctx.fill()
        }

        // ---------------------------------------------------------------- A: big number + road card
        function paintA(ctx, s) {
            topBar(ctx, s)
            // speed: the ring of concept B (user, 2026-12-08), in the left half
            var gx = 124, gy = 186, gr = 104, a0 = 0.75 * Math.PI, sw = 1.5 * Math.PI
            ctx.lineCap = "round"; ctx.lineWidth = 12
            ctx.strokeStyle = root.cTrack; ctx.beginPath(); ctx.arc(gx, gy, gr, a0, a0 + sw, false); ctx.stroke()
            if (s.obd && s.speed > 0) { ctx.strokeStyle = root.cWhite; ctx.beginPath(); ctx.arc(gx, gy, gr, a0, a0 + sw * Math.min(1, s.speed / 160), false); ctx.stroke() }
            ctx.lineCap = "butt"
            if (s.obd) txt(ctx, "" + s.speed, gx, gy + 32, ("" + s.speed).length >= 3 ? 80 : 96, root.cWhite)
            else txt(ctx, "OBD", gx, gy + 20, 52, root.cAmber)
            txt(ctx, "km/h", gx, gy + 68, 24, root.cLabel)
            // road card
            ctx.fillStyle = root.cCard; rr(ctx, 248, 52, 220, 258, 16); ctx.fill()
            var cx = 358, yh = 66, y0 = 236, hw = 88
            for (var sd = -1; sd <= 1; sd += 2) {
                var lv = sd < 0 ? s.l : s.r
                laneLine(ctx, sd, cx, yh, y0, hw, lv ? 7 : 4.5, 1, 9, sideCol(lv, s.lane))
            }
            ctx.fillStyle = root.cTrack
            for (var z = 1.0; z < 6; z += 0.5) { var ya = yh + (y0 - yh) / z, yb = yh + (y0 - yh) / (z + 0.22); ctx.fillRect(cx - 1, yb, 2, ya - yb) }
            if (s.dist > 0) {
                var zc = 1.35 + Math.min(80, s.dist) / 80 * 3.4, col = threatCol(s.threat)
                carRear(ctx, cx, yh + (y0 - yh) / zc - 4 / zc, 96 / zc, col)
                var d = "" + Math.round(s.dist), w = tw(ctx, d, 52)
                txt(ctx, d, cx - 16, 296, 52, col); txt(ctx, "m", cx - 16 + w / 2 + 8, 296, 28, root.cLabel, "left")
            }
            ctx.fillStyle = root.cTrack; ctx.fillRect(264, 246, 188, 2)
            fcwFrame(ctx, s)
        }

        // ---------------------------------------------------------------- B: speed ring in the middle, two side cards
        function paintB(ctx, s) {
            status(ctx, s, 16, 464, 8)
            var cx = 240, cy = 178, r = 110, a0 = 0.75 * Math.PI, sw = 1.5 * Math.PI
            ctx.lineCap = "round"; ctx.lineWidth = 12
            ctx.strokeStyle = root.cTrack; ctx.beginPath(); ctx.arc(cx, cy, r, a0, a0 + sw, false); ctx.stroke()
            if (s.obd && s.speed > 0) { ctx.strokeStyle = root.cWhite; ctx.beginPath(); ctx.arc(cx, cy, r, a0, a0 + sw * Math.min(1, s.speed / 160), false); ctx.stroke() }
            ctx.lineCap = "butt"
            if (s.obd) txt(ctx, "" + s.speed, cx, cy + 32, ("" + s.speed).length >= 3 ? 84 : 100, root.cWhite)
            else txt(ctx, "OBD", cx, cy + 20, 52, root.cAmber)
            txt(ctx, "km/h", cx, cy + 70, 24, root.cLabel)
            if (s.threat > 0) icWarn(ctx, cx, cy + 84, 30, s.threat >= 2 ? (root.blink ? root.cRed : "#400000") : root.cAmber)
            // left card: the car ahead
            ctx.fillStyle = root.cCard; rr(ctx, 8, 52, 104, 260, 14); ctx.fill()
            var col = threatCol(s.threat)
            if (s.dist > 0) {
                carRear(ctx, 60, 138, 64, col)
                txt(ctx, "" + Math.round(s.dist), 60, 232, 64, col); txt(ctx, "m", 60, 270, 28, root.cLabel)
            } else carRear(ctx, 60, 138, 64, root.cTrack)
            // right card: the lane from above
            ctx.fillStyle = root.cCard; rr(ctx, 368, 52, 104, 260, 14); ctx.fill()
            var shift = s.l === 2 ? -12 : s.r === 2 ? 12 : s.l === 1 ? -6 : s.r === 1 ? 6 : 0
            for (var sd = -1; sd <= 1; sd += 2) {
                var lv = sd < 0 ? s.l : s.r
                ctx.fillStyle = sideCol(lv, s.lane); var lw = lv ? 9 : 6
                if (s.lane) { rr(ctx, 420 + sd * 34 - lw / 2, 72, lw, 220, 3); ctx.fill() }
                else for (var y = 72; y < 290; y += 34) { rr(ctx, 420 + sd * 34 - 3, y, 6, 20, 3); ctx.fill() }
            }
            carTop(ctx, 420 + shift, 196, 34, root.cWhite)
            fcwFrame(ctx, s)
        }

        // ---------------------------------------------------------------- C: the road fills the panel, speed over it
        function paintC(ctx, s) {
            var cx = 240, yh = 84, y0 = 320, hw = 168
            function Y(z) { return yh + (y0 - yh) / z }
            // own lane: a dark surface while it is tracked
            if (s.lane) {
                ctx.fillStyle = "#0C0C0C"; ctx.beginPath(); ctx.moveTo(cx - hw, y0); ctx.lineTo(cx + hw, y0); ctx.lineTo(cx + hw / 12, Y(12)); ctx.lineTo(cx - hw / 12, Y(12)); ctx.closePath(); ctx.fill()
            }
            for (var sd = -1; sd <= 1; sd += 2) {
                var lv = sd < 0 ? s.l : s.r
                laneLine(ctx, sd, cx, yh, y0, hw, lv ? 12 : 8, 1, 12, sideCol(lv, s.lane))
            }
            status(ctx, s, 370, 350, 10)
            if (s.threat > 0) icWarn(ctx, 240, 8, 32, s.threat >= 2 ? (root.blink ? root.cRed : "#400000") : root.cAmber)
            // speed, top left
            if (s.obd) {
                var str = "" + s.speed, w = tw(ctx, str, 84)
                txt(ctx, str, 14, 78, 84, root.cWhite, "left"); txt(ctx, "km/h", 14 + w + 8, 78, 24, root.cLabel, "left")
            } else { txt(ctx, "OBD", 14, 70, 52, root.cAmber, "left") }
            if (s.dist > 0) {
                var zc = 1.3 + Math.min(80, s.dist) / 80 * 3.0, col = threatCol(s.threat), cw = 150 / zc, by = Y(zc) - 6 / zc
                carRear(ctx, cx, by, cw, col)
                // the distance on the road under the car
                var d = "" + Math.round(s.dist), dw = tw(ctx, d, 56)
                txt(ctx, d, cx - 14, 304, 56, col); txt(ctx, "m", cx - 14 + dw / 2 + 8, 304, 28, root.cLabel, "left")
            }
            fcwFrame(ctx, s)
        }

        onPaint: {
            var ctx = getContext("2d")
            ctx.reset(); ctx.fillStyle = "#000000"; ctx.fillRect(0, 0, width, height)
            ctx.scale(root.u, root.u)
            if (root.concept === "B") paintB(ctx, root.s); else if (root.concept === "C") paintC(ctx, root.s); else paintA(ctx, root.s)
        }
    }
}
