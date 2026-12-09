import QtQuick 2.12

// =============================================================================
// TouchTargets — service page for calibrating the touch panel (--touch-cal, set by
// adas-launch.sh while /opt/adas/touch_test exists). Four crosses at known pixels, one at a
// time; every touch moves on to the next. The raw coordinates are recorded on the Pi with
// evtest and the span "xmin,xmax,ymin,ymax" for /opt/adas/touch_cal is worked out from them.
// =============================================================================
Item {
    id: tt
    property real u: 1
    readonly property var pts: [[60, 60], [420, 60], [60, 260], [420, 260]]
    property int n: 0
    z: 400
    Rectangle { anchors.fill: parent; color: "#000000" }
    // a real tap only (>= 80 ms, not within 700 ms of the last one): on the first try after the
    // rotation the eight steps ran through by themselves within seconds (ghost touches)
    property double last: 0
    TapArea { anchors.fill: parent; name: "target " + (tt.n % 4); minMs: 80
        onTapped: { var t = Date.now(); if (tt.n < 8 && t - tt.last > 700) { tt.last = t; ++tt.n } } }
    Repeater {
        model: 4
        Item {
            visible: tt.n % 4 === index && tt.n < 8
            x: tt.pts[index][0] * tt.u; y: tt.pts[index][1] * tt.u
            Rectangle { x: -22 * tt.u; y: -1 * tt.u; width: 44 * tt.u; height: Math.max(2, Math.round(2 * tt.u)); color: "#FFFFFF" }
            Rectangle { x: -1 * tt.u; y: -22 * tt.u; width: Math.max(2, Math.round(2 * tt.u)); height: 44 * tt.u; color: "#FFFFFF" }
        }
    }
    SnapText {
        halign: "center"; x: parent.width / 2 - width / 2; y: 140 * tt.u; px: 18 * tt.u; color: "#FFFFFF"
        text: tt.n < 8 ? "Chạm đúng tâm dấu +  (" + (tt.n + 1) + "/8)" : "Xong"
    }
}
