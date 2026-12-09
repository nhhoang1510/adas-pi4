import QtQuick 2.12
import "palette_snap.js" as Snap

// =============================================================================
// LogoSplash — the first screen after boot (user, 2026-12-05): logo -> setup pages -> HMI.
// The user's own logo (shield + lane lines + sensor arc, cyan) and "ADAS" under it, nothing
// else: no progress bar (user, 2026-12-08). Static shapes, whole colours: nothing fades on the
// TN panel. A tap skips it. Also dumped as the boot splash (adas-splash.rgb565).
// =============================================================================
Item {
    id: logo
    property real u: 1
    property int  holdMs: 3000
    property var  win: null              // the Window: the hold starts at its first shown frame
    property color colText: "#FFFFFF"
    property color colDim: "#87919A"
    property color colRing: "#404040"
    property color colLane: "#00B000"
    property color colMark: "#00E3FF"      // the logo's cyan
    property color colTile: "#002936"
    property bool crisp: true            // TN panel: no blended edge pixels (see SnapText)
    signal done()
    z: 300

    // The hold counts from the first frames really shown, not from the creation of the page:
    // on the Pi the app needs seconds from loading the QML to its first picture, the 2.5 s
    // were over by then and the logo was never seen (user, 2026-12-05). `started` also comes
    // after 5 s whatever happens, so the start can never hang here.
    property bool started: false
    property int  frames: 0
    Connections { target: logo.win; ignoreUnknownSignals: true; onFrameSwapped: if (!logo.started && ++logo.frames >= 2) logo.started = true }
    Timer { interval: 5000; running: logo.visible && !logo.started; onTriggered: logo.started = true }
    Timer { interval: logo.holdMs; running: logo.visible && logo.started; onTriggered: logo.finish() }
    function finish() { if (visible) { visible = false; done() } }

    Rectangle { anchors.fill: parent; color: "#000000" }
    MouseArea { anchors.fill: parent; onClicked: logo.finish() }

    // The user's logo (2026-12-05, drawn after their screenshot): a shield holding two lane lines
    // that close on a point under a sensor arc, cyan strokes with round ends on a dark tile.
    Canvas {
        x: 176 * logo.u; y: 34 * logo.u; width: 128 * logo.u; height: 128 * logo.u
        antialiasing: true; renderStrategy: Canvas.Immediate
        onWidthChanged: requestPaint()
        onPaint: {
            var c = getContext("2d"), k = width / 128
            c.reset(); c.clearRect(0, 0, width, height); c.scale(k, k)
            c.fillStyle = logo.colTile
            c.beginPath(); c.roundedRect(0, 0, 128, 128, 28, 28); c.fill()
            c.translate(27, 25); c.scale(0.74, 0.78)                 // the mark in a 100 x 100 box
            c.strokeStyle = logo.colMark; c.lineWidth = 7; c.lineCap = "round"; c.lineJoin = "round"
            c.beginPath()                                            // shield
            c.moveTo(50, 4); c.lineTo(92, 22); c.lineTo(92, 46)
            c.bezierCurveTo(92, 74, 74, 92, 50, 100)
            c.bezierCurveTo(26, 92, 8, 74, 8, 46)
            c.lineTo(8, 22); c.closePath(); c.stroke()
            c.beginPath(); c.moveTo(35, 31); c.quadraticCurveTo(50, 17, 65, 31); c.stroke()   // sensor arc
            c.beginPath(); c.moveTo(46.5, 40); c.lineTo(34, 86); c.stroke()                    // lane lines
            c.beginPath(); c.moveTo(53.5, 40); c.lineTo(66, 86); c.stroke()
            if (logo.crisp) Snap.snap(c, width, height, [logo.colMark, logo.colTile])
        }
    }
    SnapText {
        crisp: logo.crisp; halign: "center"
        x: parent.width / 2 - width / 2; y: 178 * logo.u
        text: "A D A S"; color: logo.colText; px: 50 * logo.u
    }
}
