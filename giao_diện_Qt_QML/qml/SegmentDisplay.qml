import QtQuick 2.12

// =============================================================================
// SegmentDisplay — a fixed row of SevenSegmentDigit cells showing a string.
// "48.6" on 3 digits -> [4][8.][6]; "7" on 3 digits -> [ ][ ][7] (right aligned).
// The Repeater model is an int, so value changes only re-evaluate colours;
// no delegates are created or destroyed at 30 Hz.
// Compatible across Qt 5.12, 5.15, and Qt 6.
// =============================================================================
Item {
    id: disp

    property string text: ""
    property int    digits: 3
    property real   digitWidth: 30
    property real   digitHeight: 50
    property real   spacing: 6
    property color  onColor: "#00E5FF"
    property color  offColor: "#070D10"
    property bool   dots: true          // reserve dot space in every cell
    property real   skew: 0.20
    property bool   dash: false         // no value: one long dash across all cells (text is ignored)
    property real   dashY: digitHeight / 2  // the dash's centre line, from the top (default: mid height)
    property real   dashThick: 0.09     // dash thickness, fraction of the digit height (0.15 looked heavy)
    property real   dashLen: 0.65       // dash length, fraction of the cells' span, kept at its right end
                                        // (next to the unit) so the unit stays where it was
    property int    sweep: -1           // power-on sweep, see SevenSegmentDigit.sweep
    // The slant overhang (skew * height) is added to each cell and taken back out of the
    // spacing, so digitWidth is the upright glyph width and the slanted digits nest.
    readonly property real _over: skew * digitHeight

    // While a number is shown, every unlit segment (blank leading cells included) is black,
    // so only the number itself is visible; the ghost "8"s show only behind "--" / no value.
    readonly property bool showsNumber: !dash && (sweep >= 0 || /[0-9]/.test(text))

    width: digits * digitWidth + (digits - 1) * spacing + _over
    height: digitHeight

    readonly property var cells: {
        var out = []
        for (var i = 0; i < text.length; ++i) {
            var ch = text.charAt(i)
            if (ch === ".") {
                if (out.length > 0) out[out.length - 1].dot = true
                else out.push({ c: " ", dot: true })
            } else {
                out.push({ c: ch, dot: false })
            }
        }
        while (out.length < digits) out.unshift({ c: " ", dot: false })
        if (out.length > digits) out = out.slice(out.length - digits)
        return out
    }

    Row {
        spacing: disp.spacing - disp._over
        Repeater {
            model: disp.digits
            SevenSegmentDigit {
                width: disp.digitWidth + disp._over
                height: disp.digitHeight
                skew: disp.skew
                digit: disp.dash ? " " : disp.cells[index].c
                sweep: disp.sweep
                showDot: disp.dots
                dotOn: disp.cells[index].dot
                onColor: disp.onColor
                offColor: disp.showsNumber ? "#000000" : disp.offColor
            }
        }
    }

    // The no-value dash: a middle segment stretched from the first glyph to the last, drawn at
    // dashY where the slant has shifted the glyphs by skew * (h - dashY). Aliased like the digits.
    Canvas {
        anchors.fill: parent
        visible: disp.dash
        antialiasing: false
        renderStrategy: Canvas.Immediate
        readonly property color c: disp.onColor
        onCChanged: requestPaint()
        onVisibleChanged: requestPaint()
        onWidthChanged: requestPaint()
        readonly property real dy: disp.dashY
        onDyChanged: requestPaint()
        onPaint: {
            var ctx = getContext("2d")
            ctx.reset()
            ctx.clearRect(0, 0, width, height)
            var h = height, t = Math.max(2, Math.round(h * disp.dashThick)), m = Math.round(dy), sh = disp.skew * (h - m)
            var x1 = width - disp._over + sh - t * 0.3
            var x0 = x1 - (x1 - (sh + t * 0.3)) * disp.dashLen
            ctx.beginPath()
            ctx.moveTo(x0, m); ctx.lineTo(x0 + t / 2, m - t / 2); ctx.lineTo(x1 - t / 2, m - t / 2)
            ctx.lineTo(x1, m); ctx.lineTo(x1 - t / 2, m + t / 2); ctx.lineTo(x0 + t / 2, m + t / 2)
            ctx.closePath()
            ctx.fillStyle = c
            ctx.fill()
        }
    }
}
