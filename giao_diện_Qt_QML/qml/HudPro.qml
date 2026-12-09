import QtQuick 2.12
import QtQuick.Window 2.12

// =============================================================================
// HUD "concept A", worked out (2026-12-08). Desk review only; the panel still runs Main.qml.
//   qmlrun qml/HudPro.qml [--scene 0..8] [--screenshot <png>]      (no --scene: animated)
// Layout chosen by the user from HudConcepts.qml: top bar pill, speed ring left, road card
// right. Added here: scale ticks on the ring, a lit head on the arc, the lane as a surface
// with depth rungs, the gap to the lead tinted by the threat, the own-car marker, edge bars
// for lane departure, eased motion for the speed and the lead car.
// Flat colours only (no gradients: they band on the RGB565 panel).
// =============================================================================
Window {
    id: root
    width: 480; height: 320; visible: true; color: "#000000"
    title: "ADAS HUD"
    function arg(n, d) { var a = Qt.application.arguments, i = a.indexOf(n); return i >= 0 && i + 1 < a.length ? a[i + 1] : d }
    readonly property int scene: parseInt(arg("--scene", "-1"))
    readonly property string shotPath: arg("--screenshot", "")
    readonly property real u: Math.min(width / 480, height / 320)
    readonly property string face: "Ubuntu"             // not on the Pi image yet (DejaVu Sans there)

    readonly property color cWhite: "#FFFFFF"
    readonly property color cGreen: "#00B000"
    readonly property color cAmber: "#FF7A00"
    readonly property color cRed:   "#FF0000"
    readonly property color cBlue:  "#0038FF"
    readonly property color cCard:  "#101010"
    readonly property color cLaneS: "#181818"           // lane surface
    readonly property color cTrack: "#242424"
    readonly property color cOff:   "#303030"
    readonly property color cDim:   "#505050"
    readonly property color cLabel: "#A8A8A8"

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
    Timer { interval: 1500; running: root.shotPath !== ""; onTriggered: cv.grabToImage(function(r) { r.saveToFile(root.shotPath); Qt.quit() }) }

    // eased values: the arc and the lead car glide instead of stepping with the data
    property real aSpeed: s.speed
    Behavior on aSpeed { SmoothedAnimation { duration: 250; velocity: -1 } }
    property real aDist: s.dist > 0 ? s.dist : 80
    Behavior on aDist { enabled: root.s.dist > 0; SmoothedAnimation { duration: 250; velocity: -1 } }
    onSChanged: cv.requestPaint()
    onBlinkChanged: cv.requestPaint()
    onASpeedChanged: cv.requestPaint()
    onADistChanged: cv.requestPaint()

    Canvas {
        id: cv
        anchors.fill: parent
        antialiasing: true
        renderStrategy: Canvas.Immediate
        onWidthChanged: requestPaint()
        onHeightChanged: requestPaint()

        function rr(ctx, x, y, w, h, r) {
            ctx.beginPath(); ctx.moveTo(x + r, y); ctx.lineTo(x + w - r, y); ctx.quadraticCurveTo(x + w, y, x + w, y + r)
            ctx.lineTo(x + w, y + h - r); ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h); ctx.lineTo(x + r, y + h)
            ctx.quadraticCurveTo(x, y + h, x, y + h - r); ctx.lineTo(x, y + r); ctx.quadraticCurveTo(x, y, x + r, y); ctx.closePath()
        }
        function fnt(px, w) { return (w || "bold") + " " + px + "px '" + root.face + "'" }
        function txt(ctx, s, x, y, px, col, align, w) {
            ctx.font = fnt(px, w); ctx.fillStyle = col; ctx.textAlign = align || "center"; ctx.textBaseline = "alphabetic"
            ctx.fillText(s, x, y)
        }
        function tw(ctx, s, px, w) { ctx.font = fnt(px, w); return ctx.measureText(s).width }
        function threatCol(th) { return th >= 2 ? root.cRed : th === 1 ? root.cAmber : root.cWhite }
        function sideCol(level, lane) {
            if (!lane) return root.cDim
            return level === 2 ? (root.blink ? root.cRed : "#400000") : level === 1 ? root.cAmber : root.cGreen
        }
        function carRear(ctx, cx, by, w, col) {
            var k = w / 48
            ctx.save(); ctx.translate(cx - w / 2, by - 30 * k); ctx.scale(k, k)
            ctx.fillStyle = "#000000"; ctx.beginPath(); ctx.ellipse(1, 26, 46, 6); ctx.fill()      // ground shadow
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
        function icWifi(ctx, x, y, col) {
            ctx.fillStyle = col
            var r = [[6, 9], [11, 14], [16, 19]], a0 = -0.75 * Math.PI, a1 = -0.25 * Math.PI
            for (var k = 0; k < 3; ++k) { ctx.beginPath(); ctx.arc(x + 14, y + 21, r[k][1], a0, a1, false); ctx.arc(x + 14, y + 21, r[k][0], a1, a0, true); ctx.closePath(); ctx.fill() }
            ctx.beginPath(); ctx.arc(x + 14, y + 19.5, 2.5, 0, 2 * Math.PI); ctx.fill()
        }
        function icBt(ctx, x, y, col) {
            ctx.strokeStyle = col; ctx.lineWidth = 2.2; ctx.lineJoin = "round"; ctx.lineCap = "round"; ctx.beginPath()
            ctx.moveTo(x + 2, y + 7); ctx.lineTo(x + 12, y + 16.5); ctx.lineTo(x + 7, y + 21.5); ctx.lineTo(x + 7, y + 2.5); ctx.lineTo(x + 12, y + 7.5); ctx.lineTo(x + 2, y + 17); ctx.stroke()
            ctx.lineCap = "butt"
        }
        function icCam(ctx, x, y, col) {
            ctx.fillStyle = col; rr(ctx, x, y + 4, 30, 18, 4); ctx.fill(); rr(ctx, x + 9, y, 12, 6, 2); ctx.fill()
            ctx.fillStyle = root.cCard; ctx.beginPath(); ctx.arc(x + 15, y + 13, 6, 0, 2 * Math.PI); ctx.fill()
            ctx.fillStyle = col; ctx.beginPath(); ctx.arc(x + 15, y + 13, 3, 0, 2 * Math.PI); ctx.fill()
        }
        function icWarn(ctx, cx, y, h, col) {
            var w = h * 1.16
            ctx.fillStyle = col; ctx.strokeStyle = col; ctx.lineJoin = "round"; ctx.lineWidth = 3
            ctx.beginPath(); ctx.moveTo(cx, y + 2); ctx.lineTo(cx + w / 2 - 2, y + h - 1.5); ctx.lineTo(cx - w / 2 + 2, y + h - 1.5); ctx.closePath(); ctx.fill(); ctx.stroke()
            ctx.fillStyle = root.cCard; rr(ctx, cx - 1.6, y + h * 0.36, 3.2, h * 0.32, 1.5); ctx.fill()
            ctx.beginPath(); ctx.arc(cx, y + h * 0.82, 1.9, 0, 2 * Math.PI); ctx.fill()
        }
        function icAi(ctx, x, y, col) {
            ctx.fillStyle = col; rr(ctx, x + 4, y + 4, 18, 18, 3); ctx.fill()
            for (var k = 0; k < 3; ++k) { ctx.fillRect(x, y + 7 + 5 * k, 4, 2); ctx.fillRect(x + 22, y + 7 + 5 * k, 4, 2); ctx.fillRect(x + 7 + 5 * k, y, 2, 4); ctx.fillRect(x + 7 + 5 * k, y + 22, 2, 4) }
            ctx.font = fnt(11); ctx.fillStyle = root.cCard; ctx.textAlign = "center"; ctx.textBaseline = "middle"; ctx.fillText("AI", x + 13, y + 13.5)
        }

        function topBar(ctx, s) {
            ctx.fillStyle = root.cCard; rr(ctx, 12, 6, 456, 36, 18); ctx.fill()
            icWifi(ctx, 28, 12, s.wifi ? root.cWhite : root.cOff)
            icBt(ctx, 72, 12, s.bt === 2 ? root.cBlue : s.bt === 1 ? root.cWhite : root.cOff)
            ctx.fillStyle = root.cTrack; rr(ctx, 100, 15, 2, 18, 1); ctx.fill(); rr(ctx, 378, 15, 2, 18, 1); ctx.fill()
            icWarn(ctx, 240, 11, 26, s.threat >= 2 ? (root.blink ? root.cRed : "#400000") : s.threat === 1 ? root.cAmber : root.cOff)
            icAi(ctx, 392, 11, s.ai ? root.cOff : root.cAmber)
            icCam(ctx, 426, 13, s.cam === "lost" ? root.cRed : s.cam === "wait" || s.calib >= 0 ? root.cAmber : root.cOff)
            if (s.calib >= 0) txt(ctx, s.calib + "%", 368, 32, 22, root.cAmber, "right")
        }

        // ---------------------------------------------------------------- speed ring
        // One message: the speed. The number carries it; the arc shows where it sits on 0..160,
        // against a fixed scale (a tick every 20 km/h) that never changes colour.
        function gauge(ctx, s) {
            var gx = 124, gy = 186, gr = 104, a0 = 0.75 * Math.PI, sw = 1.5 * Math.PI
            var f = s.obd ? Math.min(1, root.aSpeed / 160) : 0
            ctx.lineCap = "round"; ctx.lineWidth = 2; ctx.strokeStyle = root.cDim
            for (var k = 0; k <= 8; ++k) {
                var a = a0 + sw * k / 8, r0 = gr - 12, r1 = r0 - 7
                ctx.beginPath(); ctx.moveTo(gx + r0 * Math.cos(a), gy + r0 * Math.sin(a)); ctx.lineTo(gx + r1 * Math.cos(a), gy + r1 * Math.sin(a)); ctx.stroke()
            }
            ctx.lineWidth = 10
            ctx.strokeStyle = root.cTrack; ctx.beginPath(); ctx.arc(gx, gy, gr, a0, a0 + sw, false); ctx.stroke()
            if (f > 0.004) { ctx.strokeStyle = root.cWhite; ctx.beginPath(); ctx.arc(gx, gy, gr, a0, a0 + sw * f, false); ctx.stroke() }
            ctx.lineCap = "butt"
            if (s.obd) txt(ctx, "" + s.speed, gx, gy + 30, ("" + s.speed).length >= 3 ? 84 : 104, root.cWhite)
            else {
                txt(ctx, "OBD", gx, gy + 12, 48, root.cAmber)
                txt(ctx, "chưa kết nối", gx, gy + 36, 22, root.cAmber)
            }
            txt(ctx, "km/h", gx, gy + 66, 24, root.cLabel)
        }

        // ---------------------------------------------------------------- road card
        // What the driver sees through the windscreen, reduced to what the system knows: the
        // own lane running to the horizon, the car ahead standing in it, its distance below.
        // A warning changes the colour of the thing it is about and nothing else: the car and
        // its distance (collision), the lane line being crossed (departure).
        function road(ctx, s) {
            var X = 248, Y0 = 52, W = 220, H = 258
            ctx.fillStyle = root.cCard; rr(ctx, X, Y0, W, H, 16); ctx.fill()
            var cx = 358, yh = 84, y0 = 244, hw = 98, zT = 40
            function Y(z) { return yh + (y0 - yh) / z }
            function quad(xl0, xr0, za, zb, col, minw) {
                var m = minw || 0
                ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(cx + xl0 / za, Y(za)); ctx.lineTo(cx + xr0 / za, Y(za))
                ctx.lineTo(cx + xr0 / zb + m, Y(zb)); ctx.lineTo(cx + xl0 / zb - m, Y(zb)); ctx.closePath(); ctx.fill()
            }
            // horizon, then the lane surface up to it
            ctx.fillStyle = root.cTrack; ctx.fillRect(X + 16, yh - 1, W - 32, 1.5)
            quad(-hw, hw, 1, zT, s.lane ? root.cLaneS : "#141414")
            for (var sd = -1; sd <= 1; sd += 2) {
                var lv = sd < 0 ? s.l : s.r, lw = lv === 2 ? 8 : lv === 1 ? 6.5 : 4.5
                quad(sd * hw - lw, sd * hw + lw, 1, zT, sideCol(lv, s.lane), 0.5)
            }
            var col = threatCol(s.threat)
            if (s.dist > 0) { var zc = 1.45 + Math.min(80, root.aDist) / 80 * 3.6; carRear(ctx, cx, Y(zc) - 2 / zc, 104 / zc, col) }
            // distance row
            ctx.fillStyle = root.cTrack; ctx.fillRect(X + 16, 252, W - 32, 1.5)
            if (s.dist > 0) {
                var d = "" + Math.round(s.dist), w = tw(ctx, d, 50), wm = tw(ctx, "m", 26), x0 = cx - (w + 8 + wm) / 2
                txt(ctx, d, x0, 299, 50, col, "left"); txt(ctx, "m", x0 + w + 8, 299, 26, root.cLabel, "left")
            } else {
                ctx.fillStyle = root.cOff; rr(ctx, cx - 30, 279, 22, 5, 2.5); ctx.fill(); rr(ctx, cx + 8, 279, 22, 5, 2.5); ctx.fill()
            }
            if (s.threat >= 2) { ctx.strokeStyle = root.cRed; ctx.lineWidth = 3; rr(ctx, X + 1.5, Y0 + 1.5, W - 3, H - 3, 15); ctx.stroke() }
        }

        onPaint: {
            var ctx = getContext("2d"), s = root.s
            ctx.reset(); ctx.fillStyle = "#000000"; ctx.fillRect(0, 0, width, height)
            ctx.scale(root.u, root.u)
            topBar(ctx, s); gauge(ctx, s); road(ctx, s)
            if (s.threat >= 2 && root.blink) { ctx.strokeStyle = root.cRed; ctx.lineWidth = 6; rr(ctx, 3, 3, 474, 314, 10); ctx.stroke() }
        }
    }
}
