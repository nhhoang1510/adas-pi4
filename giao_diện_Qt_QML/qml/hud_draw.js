.pragma library
// Drawing for the HUD (Main.qml): top bar, speed ring, road card. Shapes only: the canvases
// run with anti-aliasing off (crisp on the TN panel, where blended edge tones smear), and a
// canvas always smooths type, so every letter and digit is a SnapText item in Main.qml. Each painter gets the 2D
// context (already scaled to the 480 x 320 design grid), the palette P, the font family and a
// small state object. Flat colours only (gradients band on the RGB565 panel), every grey a
// multiple of 8 so it stays neutral there.

function rr(ctx, x, y, w, h, r) {
    ctx.beginPath(); ctx.moveTo(x + r, y); ctx.lineTo(x + w - r, y); ctx.quadraticCurveTo(x + w, y, x + w, y + r)
    ctx.lineTo(x + w, y + h - r); ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h); ctx.lineTo(x + r, y + h)
    ctx.quadraticCurveTo(x, y + h, x, y + h - r); ctx.lineTo(x, y + r); ctx.quadraticCurveTo(x, y, x + r, y); ctx.closePath()
}
function fnt(face, px) { return "bold " + px + "px '" + face + "'" }
function txt(ctx, face, s, x, y, px, col, align) {
    ctx.font = fnt(face, px); ctx.fillStyle = col; ctx.textAlign = align || "center"; ctx.textBaseline = "alphabetic"
    ctx.fillText(s, x, y)
}
function tw(ctx, face, s, px) { ctx.font = fnt(face, px); return ctx.measureText(s).width }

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
// ---- top bar icons: bold solid shapes on whole pixels, nothing finer than 2 px. The bar is
// snapped to its palette after drawing (Main.qml), so no blended edge reaches the TN panel.
function icWifi(ctx, x, y, col) {                  // 30 x 24
    ctx.fillStyle = col
    var r = [[7, 11], [14, 18], [21, 25]], a0 = -0.75 * Math.PI, a1 = -0.25 * Math.PI
    for (var k = 0; k < 3; ++k) { ctx.beginPath(); ctx.arc(x + 15, y + 23, r[k][1], a0, a1, false); ctx.arc(x + 15, y + 23, r[k][0], a1, a0, true); ctx.closePath(); ctx.fill() }
    ctx.beginPath(); ctx.arc(x + 15, y + 21, 3.5, 0, 2 * Math.PI); ctx.fill()
}
function icBt(ctx, x, y, col) {                    // 16 x 26
    ctx.strokeStyle = col; ctx.lineWidth = 3; ctx.lineJoin = "miter"; ctx.lineCap = "butt"; ctx.beginPath()
    ctx.moveTo(x + 2, y + 7); ctx.lineTo(x + 14, y + 19); ctx.lineTo(x + 8, y + 25); ctx.lineTo(x + 8, y + 1); ctx.lineTo(x + 14, y + 7); ctx.lineTo(x + 2, y + 19); ctx.stroke()
}
function icCam(ctx, P, x, y, col) {                // 34 x 26
    ctx.fillStyle = col; rr(ctx, x, y + 5, 34, 21, 4); ctx.fill(); ctx.fillRect(x + 10, y, 14, 6)
    ctx.fillStyle = P.card; ctx.beginPath(); ctx.arc(x + 17, y + 15, 7.5, 0, 2 * Math.PI); ctx.fill()
    ctx.fillStyle = col; ctx.beginPath(); ctx.arc(x + 17, y + 15, 4, 0, 2 * Math.PI); ctx.fill()
}
function icWarn(ctx, P, cx, y, h, col) {           // triangle h tall, top at (cx, y)
    var w = h * 1.16
    ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(cx, y); ctx.lineTo(cx + w / 2, y + h); ctx.lineTo(cx - w / 2, y + h); ctx.closePath(); ctx.fill()
    ctx.fillStyle = P.card; ctx.fillRect(cx - 2, y + Math.round(h * 0.36), 4, Math.round(h * 0.34)); ctx.fillRect(cx - 2, y + Math.round(h * 0.78), 4, 4)
}
function icAi(ctx, P, face, x, y, col) {           // 30 x 26: a solid plate, "AI" cut out (drawn, not type: stays crisp)
    ctx.fillStyle = col; rr(ctx, x, y, 30, 26, 5); ctx.fill()
    ctx.strokeStyle = P.card; ctx.lineWidth = 3; ctx.lineJoin = "miter"; ctx.lineCap = "butt"
    ctx.beginPath(); ctx.moveTo(x + 5.5, y + 20); ctx.lineTo(x + 11, y + 6); ctx.lineTo(x + 16.5, y + 20); ctx.stroke()
    ctx.fillStyle = P.card; ctx.fillRect(x + 8, y + 13, 6, 3); ctx.fillRect(x + 21, y + 6, 3, 14)
}
function icGear(ctx, P, cx, cy, col) {             // 28 px gear: eight teeth, a hole
    ctx.fillStyle = col
    for (var k = 0; k < 8; ++k) {
        ctx.save(); ctx.translate(cx, cy); ctx.rotate(k * Math.PI / 4); ctx.fillRect(-3.5, -14, 7, 8); ctx.restore()
    }
    ctx.beginPath(); ctx.arc(cx, cy, 10, 0, 2 * Math.PI); ctx.fill()
    ctx.fillStyle = P.card; ctx.beginPath(); ctx.arc(cx, cy, 4.5, 0, 2 * Math.PI); ctx.fill()
}

// s: { wifi, bt, warn, ai, cam: colours; calib: "45%" or ""; calibFrac: 0..1 or -1 (no bar) }
// Evenly spaced, in a fixed order: Wi-Fi, Bluetooth, warning, AI, camera, then the settings
// gear (a control: always white).
function topBar(ctx, P, face, s) {
    ctx.fillStyle = P.card; rr(ctx, 12, 4, 456, 38, 19); ctx.fill()
    // six icons, one pitch (79) from end to end: centres 45, 124, 203, 282, 361, 440
    icWifi(ctx, 30, 9, s.wifi)
    icBt(ctx, 116, 10, s.bt)
    icWarn(ctx, P, 203, 9, 28, s.warn)
    icAi(ctx, P, face, 267, 10, s.ai)
    icCam(ctx, P, 344, 10, s.cam)
    icGear(ctx, P, 440, 23, P.white)
    if (s.calibFrac >= 0) {                        // self-calibration: a progress line under the bar
        ctx.fillStyle = P.track; ctx.fillRect(30, 45, 420, 4)
        if (s.calibFrac > 0.01) { ctx.fillStyle = P.amber; ctx.fillRect(30, 45, Math.round(Math.max(4, 420 * Math.min(1, s.calibFrac))), 4) }
    }
}

// s: { text: "72" (empty: none), frac: 0..1 of the arc, noObd: bool }
function gauge(ctx, P, face, s) {
    // the same card as the road's, the same size: two equal halves under the bar
    ctx.fillStyle = P.card; rr(ctx, 12, 52, 222, 258, 16); ctx.fill()
    // the ring spans the same rows as the lane beside it: top 86, ends 246
    var gx = 123, gy = 179, gr = 88, a0 = 0.75 * Math.PI, sw = 1.5 * Math.PI
    ctx.lineCap = "round"; ctx.lineWidth = 2; ctx.strokeStyle = P.dim
    for (var k = 0; k <= 8; ++k) {                    // fixed scale: a tick every 20 km/h
        var a = a0 + sw * k / 8, r0 = gr - 11, r1 = r0 - 6
        ctx.beginPath(); ctx.moveTo(gx + r0 * Math.cos(a), gy + r0 * Math.sin(a)); ctx.lineTo(gx + r1 * Math.cos(a), gy + r1 * Math.sin(a)); ctx.stroke()
    }
    ctx.lineWidth = 10
    ctx.strokeStyle = P.track; ctx.beginPath(); ctx.arc(gx, gy, gr, a0, a0 + sw, false); ctx.stroke()
    if (s.frac > 0.004) { ctx.strokeStyle = P.white; ctx.beginPath(); ctx.arc(gx, gy, gr, a0, a0 + sw * Math.min(1, s.frac), false); ctx.stroke() }
    ctx.lineCap = "butt"
}

// s: { surface: bool, cl, cr: line colours, ll, lr: lane level 0..2 (line width), lead: bool,
//      dist: metres (car position), distText, col: car / number colour, border: bool }
function road(ctx, P, face, s) {
    var X = 246, Y0 = 52, W = 222, H = 258
    ctx.fillStyle = P.card; rr(ctx, X, Y0, W, H, 16); ctx.fill()
    var cx = 357, yh = 84, y0 = 244, hw = 98, zT = 40
    function Y(z) { return yh + (y0 - yh) / z }
    function quad(xl0, xr0, za, zb, col, minw) {
        var m = minw || 0
        ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(cx + xl0 / za, Y(za)); ctx.lineTo(cx + xr0 / za, Y(za))
        ctx.lineTo(cx + xr0 / zb + m, Y(zb)); ctx.lineTo(cx + xl0 / zb - m, Y(zb)); ctx.closePath(); ctx.fill()
    }
    if (s.surface) quad(-hw, hw, 1, zT, P.lane)
    var lv = [s.ll, s.lr], lc = [s.cl, s.cr]
    for (var i = 0; i < 2; ++i) {
        var sd = i === 0 ? -1 : 1, lw = lv[i] === 2 ? 8 : lv[i] === 1 ? 6.5 : 4.5
        quad(sd * hw - lw, sd * hw + lw, 1, zT, lc[i], 0.5)
    }
    if (s.lead) { var zc = 1.45 + Math.min(80, Math.max(0, s.dist)) / 80 * 3.6; carRear(ctx, cx, Y(zc) - 2 / zc, 104 / zc, s.col) }
    if (s.distText === "") {
        ctx.fillStyle = P.off; rr(ctx, cx - 30, 279, 22, 5, 2.5); ctx.fill(); rr(ctx, cx + 8, 279, 22, 5, 2.5); ctx.fill()
    }
    if (s.border) { ctx.strokeStyle = P.red; ctx.lineWidth = 3; rr(ctx, X + 1.5, Y0 + 1.5, W - 3, H - 3, 15); ctx.stroke() }
}

