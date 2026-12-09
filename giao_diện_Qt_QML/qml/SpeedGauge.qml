import QtQuick 2.12
import "palette_snap.js" as Snap

// =============================================================================
// SpeedGauge — the round speed scale of an aftermarket HUD (photo, 2026-12-04): a thin track
// ring round 290° of the dial, open at the bottom; ticks on
// its inside every 10 km/h (long every 20); a wide arc OUTSIDE the ring, filled from 0 up to
// the speed in the speed's colour, its whole path showing dim under it.
// The speed itself is the caller's DialNumber in the middle.
//
// Two canvases: the ring and the ticks are painted once, anti-aliased and snapped to the track
// colours (palette_snap.js); the fill arc and the pointer repaint with the speed, aliased, so a
// repaint costs next to nothing on the Pi. Geometry in design units (cx, cy, r relative to
// this item), drawn at u px per unit. r is the fill arc's outer radius, nothing reaches past it.
// =============================================================================
Item {
    id: g
    property real  u: 1
    property real  cx: 124
    property real  cy: 158
    property real  r: 111
    property real  fillFrac: 0       // 0..1 of the scale, filled from its start
    property color fillColor: "#FFFFFF"
    property color trackColor: "#7B797B"   // the ring
    property color tickColor: trackColor    // the ticks (the photographed HUD: red ring, cyan ticks)
    property color arcGhostColor: "#282828" // the fill arc's whole path, dim, under the fill (user, 2026-12-04)
    property int   ticks: 16         // tick gaps along the scale (160 km/h, one every 10)
    property bool  crisp: true       // snap the ring and ticks to their colours (TN panel); false keeps the anti-aliasing

    readonly property real a0: Math.PI * 125 / 180     // start: lower left (canvas angles, y down)
    readonly property real sweep: Math.PI * 290 / 180  // over the top to the lower right

    // --- ring + ticks: static ----------------------------------------------------------------
    Canvas {
        id: track
        anchors.fill: parent
        antialiasing: true
        renderStrategy: Canvas.Immediate
        readonly property color c: g.trackColor
        readonly property color ct: g.tickColor
        readonly property color cg: g.arcGhostColor
        onCChanged: requestPaint()
        onCtChanged: requestPaint()
        onCgChanged: requestPaint()
        readonly property bool crisp: g.crisp
        onCrispChanged: requestPaint()
        onWidthChanged: requestPaint()
        onHeightChanged: requestPaint()
        onPaint: {
            var ctx = getContext("2d")
            ctx.reset()
            ctx.clearRect(0, 0, width, height)
            ctx.scale(g.u, g.u)
            var col = "rgb(" + Math.round(c.r * 255) + "," + Math.round(c.g * 255) + "," + Math.round(c.b * 255) + ")"
            var colT = "rgb(" + Math.round(ct.r * 255) + "," + Math.round(ct.g * 255) + "," + Math.round(ct.b * 255) + ")"
            var colG = "rgb(" + Math.round(cg.r * 255) + "," + Math.round(cg.g * 255) + "," + Math.round(cg.b * 255) + ")"
            // the fill arc's path, dim, the whole scale long (the fill paints over it)
            ctx.fillStyle = colG
            ctx.beginPath()
            ctx.arc(g.cx, g.cy, g.r, g.a0, g.a0 + g.sweep, false)
            ctx.arc(g.cx, g.cy, g.r - 11, g.a0 + g.sweep, g.a0, true)
            ctx.closePath(); ctx.fill()
            // the ring: 3 units, just inside the fill arc
            ctx.fillStyle = col
            ctx.beginPath()
            ctx.arc(g.cx, g.cy, g.r - 11, g.a0, g.a0 + g.sweep, false)
            ctx.arc(g.cx, g.cy, g.r - 14, g.a0 + g.sweep, g.a0, true)
            ctx.closePath(); ctx.fill()
            // radial ticks inside the ring: every 10 km/h, long every 20
            ctx.strokeStyle = colT; ctx.lineCap = "butt"
            for (var k = 0; k <= g.ticks; ++k) {
                var a = g.a0 + g.sweep * k / g.ticks, major = k % 2 === 0
                var r1 = g.r - 18, r0 = r1 - (major ? 12 : 6)
                ctx.lineWidth = major ? 3 : 2
                ctx.beginPath()
                ctx.moveTo(g.cx + r0 * Math.cos(a), g.cy + r0 * Math.sin(a))
                ctx.lineTo(g.cx + r1 * Math.cos(a), g.cy + r1 * Math.sin(a))
                ctx.stroke()
            }
            if (crisp) Snap.snap(ctx, width, height, [c, ct, cg])
        }
    }

    // --- fill arc: follows the speed ------------------------------------------
    Canvas {
        id: fill
        anchors.fill: parent
        antialiasing: false
        renderStrategy: Canvas.Immediate
        readonly property real  f: Math.max(0, Math.min(1, g.fillFrac))
        readonly property color c: g.fillColor
        onFChanged: requestPaint()
        onCChanged: requestPaint()
        onWidthChanged: requestPaint()
        onHeightChanged: requestPaint()
        onPaint: {
            var ctx = getContext("2d")
            ctx.reset()
            ctx.clearRect(0, 0, width, height)
            ctx.scale(g.u, g.u)
            if (f > 0) {                                   // 11 units wide, outside the ring, touching it
                var a1 = g.a0 + g.sweep * f
                ctx.fillStyle = c
                ctx.beginPath()
                ctx.arc(g.cx, g.cy, g.r, g.a0, a1, false)
                ctx.arc(g.cx, g.cy, g.r - 11, a1, g.a0, true)
                ctx.closePath(); ctx.fill()
            }

        }
    }
}
