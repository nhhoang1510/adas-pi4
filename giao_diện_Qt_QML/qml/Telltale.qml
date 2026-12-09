import QtQuick 2.12

// =============================================================================
// Telltale — one indicator symbol drawn as a filled vector shape.
// `draw(ctx)` builds the path in design units (design.width x design.height);
// the canvas scales it to the item size and fills it with `c`.
// Repaints only when the colour changes (blink edges), never per frame.
// =============================================================================
Canvas {
    id: tt
    property color c: "#070D10"
    property size  design: Qt.size(48, 34)
    property var   draw: null

    renderStrategy: Canvas.Immediate
    antialiasing: false     // aliased fill: no blended edge pixels (they show as a halo on the RGB565 TN panel)
    onCChanged: requestPaint()
    onWidthChanged: requestPaint()
    onHeightChanged: requestPaint()

    onPaint: {
        var ctx = getContext("2d")
        ctx.reset()
        ctx.clearRect(0, 0, width, height)
        ctx.scale(width / design.width, height / design.height)
        ctx.fillStyle = tt.c
        ctx.beginPath()
        if (tt.draw) tt.draw(ctx)
    }
}
