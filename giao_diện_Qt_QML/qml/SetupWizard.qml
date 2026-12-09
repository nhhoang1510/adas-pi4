import QtQuick 2.12
import "palette_snap.js" as Snap

// =============================================================================
// SetupWizard — two pages shown before the ADAS screen (user, 2026-12-05):
//   page 0  where to mount the camera (text + windscreen sketch)
//   page 1  the car's dimensions: camera -> front bumper, body width (sliders + fine -/+)
// Shown at start until the dimensions have been saved once (adasWorker.vehicleConfigured()),
// and again on a long press on the HUD while standing still (Main.qml 3.7), then on page 1.
// "--setup" shows it at start on a desk without the backend.
// Layout after a phone app's onboarding the user photographed (text left, sketch right,
// step marks and buttons at the bottom); wording, sketches and palette are this HUD's own.
// Values go through adasWorker.setVehicle() -> /var/lib/adas/vehicle.json.
// =============================================================================
Item {
    id: wiz
    property real u: 1
    property color colText: "#FFFFFF"
    property color colDim: "#87919A"
    // Secondary TEXT is white too (user, 2026-12-05): the grey colDim comes out pale blue on the
    // panel and sank into its washed-out lower left corner. colDim is for outlines only now.
    property color colSub: "#FFFFFF"
    property color colLine: "#404040"
    property color colBox: "#181818"
    property color colOk: "#00B000"
    property color colBad: "#FF7A00"
    // TN panel (user, 2026-12-05: "trang 1 bị nhiễu màu"): blended edge pixels of smoothed text
    // and sketches, and the dark grey fills, came out as coloured specks. crisp = letters drawn
    // without smoothing, sketches snapped to their own colours, no grey areas (outlines only).
    property bool crisp: true
    // Letters and numbers are smoothed again (user, 2026-12-05, after seeing the snapped
    // letters on the panel: "làm mượt lại các con số và chữ"); sketches and outlines stay
    // snapped. textCrisp (--setup-crisp, /opt/adas/setup_crisp on the Pi) brings the snapped
    // letters back if the coloured specks return.
    property bool textCrisp: true     // back to the snapped letters (user, 2026-12-05: wanted the build before the smoothing)
    // a tap is ignored for this long after the previous accepted one: the two pages have
    // buttons at the same place and the panel bounces
    property double lastAct: 0
    property double closedAt: 0       // when 'Bắt đầu lái' closed the pages (the HUD's long press waits after it)
    // The pages must never keep the ADAS screen away from a driver who did not tap through
    // them (user, 2026-12-08): they close by themselves, WITHOUT saving (the stored dimensions
    // stay in use), as soon as the car moves (`moving`, from Main.qml: OBD speed > 0) or when
    // nobody has touched them for idleCloseMs.
    property bool moving: false
    property int idleCloseMs: 30000
    property double lastTouch: 0
    function touch() { lastTouch = Date.now() }
    function autoClose(why) {
        if (!visible) return
        console.log("[Setup] closed by itself (" + why + "), nothing saved")
        visible = false; closedAt = Date.now()
    }
    onMovingChanged: if (moving) autoClose("car moving")
    onPageChanged: touch()
    Timer {
        interval: 500; repeat: true; running: wiz.visible && wiz.idleCloseMs > 0
        onTriggered: if (wiz.moving) wiz.autoClose("car moving")
                     else if (Date.now() - wiz.lastTouch >= wiz.idleCloseMs) wiz.autoClose("no touch for " + Math.round(wiz.idleCloseMs / 1000) + " s")
    }
    function act() { touch(); var n = Date.now(); if (n - lastAct < 450) return false; lastAct = n; return true }

    readonly property bool hasWorker: typeof adasWorker !== "undefined"
    property int  page: 0
    property real front: 1.6          // m, camera -> front bumper
    property real carW: 1.84          // m
    property string note: ""
    visible: false
    z: 200

    function fmt(v) { return v.toFixed(2).replace(".", ",") + " m" }
    function open(p) {
        if (hasWorker) {
            carW = adasWorker.carWidth()
            // never set: start from a typical 1,60 m instead of 0
            front = adasWorker.vehicleConfigured() ? adasWorker.frontOffset() : 1.6
        }
        console.log("[Setup] open page " + p)
        page = p; note = ""; visible = true; lastAct = Date.now(); touch()
    }
    function setFront(v) { touch(); front = Math.max(0, Math.min(3.0, Math.round(v * 20) / 20)); note = "" }          // 0,05 m
    function setCarW(v)  { touch(); carW  = Math.max(1.4, Math.min(2.4, Math.round(v * 100) / 100)); note = "" }      // 0,01 m
    function finish() {
        console.log("[Setup] start: front " + front + " width " + carW)
        var ok = hasWorker ? adasWorker.setVehicle(front, carW) : true
        if (ok) { visible = false; closedAt = Date.now() }
        else note = "Không ghi được file cấu hình"
    }

    Rectangle { anchors.fill: parent; color: "#000000" }
    MouseArea { anchors.fill: parent; onPressed: wiz.touch() }   // nothing falls through to the HUD

    // ---------------------------------------------------------------- page 0: mounting
    Item {
        anchors.fill: parent
        visible: wiz.page === 0
        SnapText { crisp: wiz.textCrisp; x: 16 * wiz.u; y: 10 * wiz.u; text: "Lắp đặt  ·  1/2"; color: wiz.colSub; px: 14 * wiz.u }
        SnapText { crisp: wiz.textCrisp; x: 16 * wiz.u; y: 30 * wiz.u; text: "Gắn camera đúng chỗ"; color: wiz.colText; px: 23 * wiz.u }
        Column {
            x: 16 * wiz.u; y: 72 * wiz.u; spacing: 5 * wiz.u
            Repeater {
                model: ["Ở chính giữa xe", "Trên cao", "Sát kính lái"]
                SnapText { crisp: wiz.textCrisp; text: "•  " + modelData; color: wiz.colText; px: 17 * wiz.u }
            }
        }
        PixRect { x: 16 * wiz.u; y: 158 * wiz.u; width: 236 * wiz.u; height: 62 * wiz.u; radius: 10 * wiz.u; borderWidth: Math.max(1, Math.round(wiz.u)); borderColor: wiz.colLine }
        SnapText { crisp: wiz.textCrisp;
            // short: three lines at most whatever the font (four ran out of the box on the Pi)
            x: 26 * wiz.u; y: 168 * wiz.u; width: 218 * wiz.u
            text: "Ống kính nhìn thẳng phía trước, không bị che khuất."
            color: wiz.colOk; px: 13 * wiz.u; wrap: true
        }
        Canvas {
            x: 262 * wiz.u; y: 44 * wiz.u; width: 210 * wiz.u; height: 200 * wiz.u
            antialiasing: true; renderStrategy: Canvas.Immediate
            readonly property bool crisp: wiz.crisp
            onCrispChanged: requestPaint()
            onWidthChanged: requestPaint()
            onPaint: {
                var c = getContext("2d"), u = wiz.u
                c.reset(); c.clearRect(0, 0, width, height); c.scale(u, u)
                c.lineJoin = "round"
                // windscreen
                c.beginPath(); c.moveTo(42, 28); c.lineTo(168, 28); c.lineTo(204, 128); c.lineTo(6, 128); c.closePath()
                c.fillStyle = "#000000"; c.fill(); c.strokeStyle = wiz.colDim; c.lineWidth = 2; c.stroke()
                // centre line
                c.strokeStyle = wiz.colDim; c.lineWidth = 1.5
                for (var y = 18; y < 140; y += 9) { c.beginPath(); c.moveTo(105, y); c.lineTo(105, y + 5); c.stroke() }
                // dashboard and steering wheel
                c.lineWidth = 2
                c.beginPath(); c.moveTo(0, 150); c.quadraticCurveTo(105, 132, 210, 150); c.stroke()
                c.lineWidth = 3
                c.beginPath(); c.arc(52, 172, 20, Math.PI * 0.95, Math.PI * 2.05); c.stroke()
                // camera, centred, at the top of the glass
                c.fillStyle = "#000000"; c.strokeStyle = wiz.colText; c.lineWidth = 2.5
                c.beginPath(); c.rect(83, 36, 44, 24); c.fill(); c.stroke()
                c.strokeStyle = wiz.colOk; c.lineWidth = 3
                c.beginPath(); c.arc(105, 48, 7, 0, Math.PI * 2); c.stroke()
                c.fillStyle = wiz.colText; c.beginPath(); c.arc(105, 48, 2.5, 0, Math.PI * 2); c.fill()
                if (crisp) Snap.snap(c, width, height, [wiz.colDim, wiz.colText, wiz.colOk, Qt.rgba(0, 0, 0, 1)])
            }
        }
        SnapText { crisp: wiz.textCrisp; halign: "center"; x: 367 * wiz.u - width / 2; y: 44 * wiz.u; text: "Camera"; color: wiz.colOk; px: 13 * wiz.u }
    }

    // ---------------------------------------------------------------- page 1: dimensions
    Item {
        anchors.fill: parent
        visible: wiz.page === 1
        SnapText { crisp: wiz.textCrisp; x: 16 * wiz.u; y: 10 * wiz.u; text: "Lắp đặt  ·  2/2"; color: wiz.colSub; px: 14 * wiz.u }
        SnapText { crisp: wiz.textCrisp; x: 16 * wiz.u; y: 30 * wiz.u; text: "Thông số xe"; color: wiz.colText; px: 23 * wiz.u }

        Repeater {
            model: [ { t: "Camera \u2192 đầu xe", y: 64, lo: 0.0, hi: 3.0, st: 0.05 },
                     { t: "Bề rộng xe",           y: 140, lo: 1.4, hi: 2.4, st: 0.01 } ]
            Item {
                id: row
                readonly property int which: index
                readonly property real step: modelData.st     // the row's own step (row.parent is the page, not the Repeater)
                readonly property real val: which === 0 ? wiz.front : wiz.carW
                function set(v) { if (which === 0) wiz.setFront(v); else wiz.setCarW(v) }
                x: 16 * wiz.u; y: modelData.y * wiz.u; width: 236 * wiz.u; height: 74 * wiz.u
                SnapText { crisp: wiz.textCrisp; y: 3 * wiz.u; text: modelData.t; color: wiz.colSub; px: 14 * wiz.u }
                SnapText { crisp: wiz.textCrisp; halign: "right"; x: parent.width - width; y: -4 * wiz.u; text: wiz.fmt(row.val); color: wiz.colText; px: 23 * wiz.u }
                // fine steps at the ends, the slider between them
                Repeater {
                    model: [ { s: "−", d: -1, x: 0 }, { s: "+", d: 1, x: 190 } ]
                    Item {
                        x: modelData.x * wiz.u; y: 28 * wiz.u; width: 46 * wiz.u; height: 42 * wiz.u
                        PixRect { anchors.fill: parent; radius: 8 * wiz.u; borderWidth: Math.max(1, Math.round(2 * wiz.u)); borderColor: sm.pressed ? wiz.colText : wiz.colDim }
                        SnapText { crisp: wiz.textCrisp; halign: "center"; anchors.centerIn: parent; text: modelData.s; color: wiz.colText; px: 28 * wiz.u }
                        MouseArea { id: sm; anchors.fill: parent; onPressed: row.set(row.val + modelData.d * row.step) }
                        Timer {
                            property int n: 0
                            interval: n < 4 ? 250 : 70; repeat: true; running: sm.pressed
                            onRunningChanged: n = 0
                            onTriggered: { ++n; if (n > 1) row.set(row.val + modelData.d * row.step) }
                        }
                    }
                }
                Item {
                    id: track
                    readonly property real lo: modelData.lo
                    readonly property real hi: modelData.hi
                    readonly property real f: (row.val - lo) / (hi - lo)
                    x: 60 * wiz.u; y: 28 * wiz.u; width: 116 * wiz.u; height: 42 * wiz.u
                    Rectangle { x: 0; y: parent.height / 2 - height / 2; width: parent.width; height: Math.max(2, Math.round(4 * wiz.u)); color: wiz.colLine }
                    Rectangle { x: 0; y: parent.height / 2 - height / 2; width: parent.width * track.f; height: Math.max(2, Math.round(4 * wiz.u)); color: wiz.colText }
                    PixRect { x: parent.width * track.f - width / 2; y: parent.height / 2 - height / 2; width: 24 * wiz.u; height: 24 * wiz.u; radius: 12 * wiz.u; color: wiz.colText }
                    MouseArea {
                        anchors.fill: parent; anchors.margins: -6 * wiz.u
                        function at(mx) { row.set(track.lo + Math.max(0, Math.min(1, (mx - 6 * wiz.u) / track.width)) * (track.hi - track.lo)) }
                        onPressed: at(mouse.x)
                        onPositionChanged: if (pressed) at(mouse.x)
                    }
                }
            }
        }
        SnapText { crisp: wiz.textCrisp;
            x: 16 * wiz.u; y: 218 * wiz.u; width: 236 * wiz.u
            text: wiz.note !== "" ? wiz.note : "Ước lượng bằng mắt là đủ."
            color: wiz.note !== "" ? wiz.colBad : wiz.colSub; px: 14 * wiz.u; wrap: true
        }
        // side view: camera -> front bumper; front view: body width
        Canvas {
            id: sketch
            x: 262 * wiz.u; y: 40 * wiz.u; width: 210 * wiz.u; height: 206 * wiz.u
            antialiasing: true; renderStrategy: Canvas.Immediate
            readonly property bool crisp: wiz.crisp
            onCrispChanged: requestPaint()
            readonly property string a: wiz.fmt(wiz.front)
            readonly property string b: wiz.fmt(wiz.carW)
            onAChanged: requestPaint()
            onBChanged: requestPaint()
            onWidthChanged: requestPaint()
            function arrow(c, x0, x1, y) {
                c.beginPath(); c.moveTo(x0, y); c.lineTo(x1, y)
                c.moveTo(x0 + 6, y - 4); c.lineTo(x0, y); c.lineTo(x0 + 6, y + 4)
                c.moveTo(x1 - 6, y - 4); c.lineTo(x1, y); c.lineTo(x1 - 6, y + 4); c.stroke()
            }
            onPaint: {
                var c = getContext("2d"), u = wiz.u
                c.reset(); c.clearRect(0, 0, width, height); c.scale(u, u)
                c.lineJoin = "round"; c.textAlign = "center"
                // --- side view, front to the right
                c.translate(8, 22)
                c.beginPath(); c.moveTo(10, 66); c.lineTo(10, 44); c.lineTo(42, 40); c.lineTo(64, 18); c.lineTo(112, 16)
                c.lineTo(130, 40); c.lineTo(176, 44); c.lineTo(180, 66); c.closePath()
                c.fillStyle = "#000000"; c.fill(); c.strokeStyle = wiz.colDim; c.lineWidth = 2; c.stroke()
                var wx = [44, 148]
                for (var i = 0; i < 2; ++i) {
                    c.beginPath(); c.arc(wx[i], 66, 13, 0, Math.PI * 2); c.fillStyle = "#000000"; c.fill(); c.stroke()
                    c.beginPath(); c.arc(wx[i], 66, 4, 0, Math.PI * 2); c.stroke()
                }
                c.beginPath(); c.moveTo(-8, 80); c.lineTo(200, 80); c.lineWidth = 1; c.strokeStyle = wiz.colLine; c.stroke()
                c.fillStyle = "#000000"; c.strokeStyle = wiz.colText; c.lineWidth = 2
                c.beginPath(); c.rect(104, 20, 18, 14); c.fill(); c.stroke()
                c.fillStyle = wiz.colOk; c.beginPath(); c.arc(113, 27, 3.5, 0, Math.PI * 2); c.fill()
                c.strokeStyle = wiz.colOk; c.lineWidth = 1
                for (var y = -2; y < 18; y += 6) { c.beginPath(); c.moveTo(113, y); c.lineTo(113, y + 3); c.stroke() }
                for (y = -2; y < 42; y += 6) { c.beginPath(); c.moveTo(180, y); c.lineTo(180, y + 3); c.stroke() }
                c.lineWidth = 1.5; arrow(c, 113, 180, -4)
                c.fillStyle = wiz.colOk; c.font = "bold 13px sans-serif"; c.fillText(a, 146, -9)
                // --- front view
                c.translate(0, 98)
                c.strokeStyle = wiz.colDim; c.lineWidth = 2; c.fillStyle = "#000000"
                c.beginPath(); c.moveTo(72, 0); c.lineTo(120, 0); c.lineTo(132, 20); c.lineTo(140, 22); c.lineTo(140, 46)
                c.lineTo(52, 46); c.lineTo(52, 22); c.lineTo(60, 20); c.closePath(); c.fill(); c.stroke()
                c.fillStyle = "#000000"
                c.beginPath(); c.rect(54, 46, 16, 10); c.fill(); c.stroke()
                c.beginPath(); c.rect(122, 46, 16, 10); c.fill(); c.stroke()
                c.strokeStyle = wiz.colOk; c.lineWidth = 1.5; arrow(c, 52, 140, 62)
                c.fillStyle = wiz.colOk; c.fillText(b, 96, 78)
                if (crisp) Snap.snap(c, width, height, [wiz.colDim, wiz.colText, wiz.colOk, wiz.colLine, Qt.rgba(0, 0, 0, 1)])
            }
        }
    }

    // ---------------------------------------------------------------- step marks and buttons
    // Step marks, on both pages at the same place beside the step header (user, 2026-12-05:
    // page 2/2 had none - there the buttons take the bottom row where they used to be).
    Repeater {
        model: 2
        Rectangle {
            x: (140 + index * 22) * wiz.u; y: 17 * wiz.u
            width: 16 * wiz.u; height: Math.max(2, Math.round(3 * wiz.u))
            color: index === wiz.page ? wiz.colText : wiz.colDim
        }
    }
    Item {                                                   // back (page 1 only)
        visible: wiz.page === 1
        x: 16 * wiz.u; y: 258 * wiz.u; width: 216 * wiz.u; height: 54 * wiz.u
        PixRect { anchors.fill: parent; radius: 27 * wiz.u; borderWidth: Math.max(1, Math.round(2 * wiz.u)); borderColor: wiz.colDim }
        SnapText { crisp: wiz.textCrisp; halign: "center"; anchors.centerIn: parent; text: "Quay lại"; color: wiz.colText; px: 19 * wiz.u }
        TapArea { anchors.fill: parent; name: "back"; onTapped: if (wiz.act()) wiz.page = 0 }
    }
    Item {                                                   // next / start
        x: (wiz.page === 0 ? 300 : 248) * wiz.u; y: 258 * wiz.u; width: (wiz.page === 0 ? 164 : 216) * wiz.u; height: 54 * wiz.u
        PixRect { anchors.fill: parent; radius: 27 * wiz.u; color: wiz.colText }
        SnapText { crisp: wiz.textCrisp; halign: "center"; anchors.centerIn: parent; text: wiz.page === 0 ? "Tiếp tục" : "Bắt đầu lái"; color: "#000000"; px: 19 * wiz.u }
        TapArea { anchors.fill: parent; name: wiz.page === 0 ? "next" : "start"; onTapped: if (wiz.act()) { if (wiz.page === 0) wiz.page = 1; else wiz.finish() } }
    }
}
