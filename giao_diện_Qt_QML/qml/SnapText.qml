import QtQuick 2.12
import "palette_snap.js" as Snap

// =============================================================================
// SnapText — a line (or wrapped paragraph) of text for the TN panel: drawn smoothed on a
// Canvas, then every pixel snapped to the text colour or left clear (crisp). A plain Text is
// always anti-aliased by the software scene graph and its blended edge pixels show as
// coloured specks on the RGB565 TN panel (user, 2026-12-05). Same idea as DialNumber.
// =============================================================================
Canvas {
    id: t
    property string text: ""
    property color color: "#FFFFFF"
    property real px: 14                 // pixel size (already scaled)
    property bool bold: true
    property bool wrap: false            // wrap at `width` (set it), up to 4 lines
    property bool crisp: true
    readonly property real lineH: Math.ceil(px * 1.28)

    property string family: "DejaVu Sans"
    onFamilyChanged: requestPaint()
    TextMetrics { id: tm; font.family: t.family; font.pixelSize: Math.round(t.px); font.bold: t.bold; text: t.text }
    // The canvas' own font can be wider than TextMetrics says (on the Pi the last letters of a
    // line were cut off, 2026-12-05): the item is a quarter wider than measured and the line is
    // drawn at the left, the middle or the right of it (halign), so the spare width never shows.
    property string halign: "left"
    width: Math.ceil(tm.advanceWidth * 1.25) + 6
    height: lineH * (wrap ? 4 : 1) + 2
    antialiasing: true
    renderStrategy: Canvas.Immediate
    onTextChanged: requestPaint()
    onColorChanged: requestPaint()
    onPxChanged: requestPaint()
    onCrispChanged: requestPaint()
    onWidthChanged: requestPaint()

    onPaint: {
        var c = getContext("2d")
        c.reset(); c.clearRect(0, 0, width, height)
        if (text === "") return
        c.font = (bold ? "bold " : "") + Math.round(px) + "px '" + family + "'"
        c.fillStyle = color; c.textAlign = "left"; c.textBaseline = "alphabetic"
        var base = Math.round(px * 0.95) + 1
        if (!wrap) {
            c.textAlign = halign
            c.fillText(text, halign === "center" ? width / 2 : halign === "right" ? width - 1 : 1, base)
            c.textAlign = "left"
        }
        else {
            var words = text.split(" "), line = "", n = 0
            for (var i = 0; i < words.length; ++i) {
                var tryL = line === "" ? words[i] : line + " " + words[i]
                if (line !== "" && c.measureText(tryL).width > width - 2) { c.fillText(line, 1, base + n * lineH); ++n; line = words[i] }
                else line = tryL
            }
            if (line !== "") c.fillText(line, 1, base + n * lineH)
        }
        if (crisp) Snap.snap(c, width, height, [color])
    }
}
