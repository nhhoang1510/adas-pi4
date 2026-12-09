import QtQuick 2.12
import "palette_snap.js" as Snap

// =============================================================================
// DialNumber — a readout in the face of the signs' numbers (DejaVu Sans Bold, the only face on
// the image): the digits all have the same advance, so a two-digit value stands still as it
// counts. Centred (or right- / left-aligned) in this item's width and squeezed to it when it is wider
// (three digits), drawn anti-aliased and snapped to its colour (palette_snap.js), like the
// sign. Height follows px: the digits are 0.729 px tall, with 2 units of room above and below.
// `unit`: a short word ("m") after the number on the same baseline, 0.36 of its size.
// `dash`: no value, one bar at mid height (OBD / lead missing), half the width.
// =============================================================================
Canvas {
    id: n
    property string text: ""
    property color  color: "#FFFFFF"
    property real   px: 98            // font size in design units
    property real   u: 1
    property bool   dash: false
    property string align: "center"   // or "right" / "left"
    property string unit: ""
    property bool   crisp: true       // snap the edges to the colour (TN panel); false keeps the anti-aliasing

    height: (0.729 * px + 4) * u
    renderStrategy: Canvas.Immediate
    antialiasing: true
    onTextChanged: requestPaint()
    onColorChanged: requestPaint()
    onDashChanged: requestPaint()
    onAlignChanged: requestPaint()
    onUnitChanged: requestPaint()
    onCrispChanged: requestPaint()
    onWidthChanged: requestPaint()
    onHeightChanged: requestPaint()

    onPaint: {
        var ctx = getContext("2d")
        ctx.reset()
        ctx.clearRect(0, 0, width, height)
        var col = "rgb(" + Math.round(color.r * 255) + "," + Math.round(color.g * 255) + "," + Math.round(color.b * 255) + ")"
        ctx.fillStyle = col
        var maxW = width - 4 * u, right = width - 2 * u
        if (dash) {
            var t = Math.max(2, Math.round(0.11 * px * u)), w0 = Math.round(0.5 * maxW)
            var x0 = align === "right" ? right - w0 : align === "left" ? Math.round(2 * u) : Math.round((width - w0) / 2)
            ctx.fillRect(x0, Math.round((height - t) / 2), w0, t)
            return                                     // whole pixels already: nothing to snap
        }
        if (text === "") return
        var fBig = "bold " + (px * u) + "px 'DejaVu Sans'", fSmall = "bold " + (0.36 * px * u) + "px 'DejaVu Sans'"
        ctx.textAlign = "left"; ctx.textBaseline = "alphabetic"
        ctx.font = fBig
        var wN = ctx.measureText(text).width, gap = unit !== "" ? 0.06 * px * u : 0, wU = 0
        if (unit !== "") { ctx.font = fSmall; wU = ctx.measureText(unit).width }
        var w = wN + gap + wU
        ctx.save()
        ctx.translate(align === "right" ? right - Math.min(w, maxW) : align === "left" ? 2 * u : (width - Math.min(w, maxW)) / 2, height - 2 * u)
        if (w > maxW) ctx.scale(maxW / w, 1)
        ctx.font = fBig; ctx.fillText(text, 0, 0)
        if (unit !== "") { ctx.font = fSmall; ctx.fillText(unit, wN + gap, 0) }
        ctx.restore()
        if (crisp) Snap.snap(ctx, width, height, [color])
    }
}
