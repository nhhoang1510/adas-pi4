import QtQuick 2.12

// =============================================================================
// SettingsPage — opened by the gear in the HUD's top bar (user, 2026-12-08).
//   Âm cảnh báo            warning tones on / off            adasWorker.setSoundOn()
//   Cảnh báo lệch làn      lane departure warning on / off   adasWorker.setLaneWarnOn()
//   Thông số xe            the car's dimensions (SetupWizard page 2)
//   Hiệu chỉnh lại camera  start the self-calibration again (second tap confirms)
// Saved with the vehicle file. Like the setup pages it never keeps the HUD away: it closes
// by itself when the car moves or after idleCloseMs without a touch.
// =============================================================================
Item {
    id: pg
    property real u: 1
    property string face: "DejaVu Sans"
    // true (the panel): letters snapped to their colour, corners drawn without anti-aliasing
    // (PixRect, SnapText): blended edges smear on the TN panel
    property bool crisp: true
    property bool soundOn: true
    property bool laneOn: true
    property bool moving: false
    property int idleCloseMs: 30000
    property double lastTouch: 0
    property double lastAct: 0
    property bool recalArmed: false
    property bool recalDone: false
    signal vehicleRequested()
    readonly property bool hasWorker: typeof adasWorker !== "undefined"
    visible: false
    z: 190

    function touch() { lastTouch = Date.now() }
    function act() { touch(); var n = Date.now(); if (n - lastAct < 450) return false; lastAct = n; return true }
    function load() { if (hasWorker) { soundOn = adasWorker.soundOn(); laneOn = adasWorker.laneWarnOn() } }
    function open() { load(); recalArmed = false; recalDone = false; visible = true; touch(); console.log("[Settings] open") }
    function close(why) { if (!visible) return; visible = false; console.log("[Settings] closed (" + why + ")") }
    function activate(i) {
        if (i !== 3) recalArmed = false
        if (i === 0) { soundOn = !soundOn; if (hasWorker) adasWorker.setSoundOn(soundOn) }
        else if (i === 1) { laneOn = !laneOn; if (hasWorker) adasWorker.setLaneWarnOn(laneOn) }
        else if (i === 2) { close("vehicle"); vehicleRequested() }
        else if (i === 3) {
            if (recalDone) return
            if (!recalArmed) { recalArmed = true; disarm.restart(); return }
            recalArmed = false; recalDone = true
            if (hasWorker) adasWorker.recalibrate()
            console.log("[Settings] recalibrate")
        }
    }
    Component.onCompleted: { load(); if (Qt.application.arguments.indexOf("--settings") >= 0) open() }
    onMovingChanged: if (moving) close("car moving")
    Timer { id: disarm; interval: 4000; onTriggered: pg.recalArmed = false }
    Timer {
        interval: 500; repeat: true; running: pg.visible && pg.idleCloseMs > 0
        onTriggered: if (pg.moving) pg.close("car moving"); else if (Date.now() - pg.lastTouch >= pg.idleCloseMs) pg.close("no touch")
    }

    Rectangle { anchors.fill: parent; color: "#000000" }
    MouseArea { anchors.fill: parent; onPressed: pg.touch() }

    SnapText { family: pg.face; crisp: pg.crisp; x: 20 * pg.u; y: 6 * pg.u; text: "Cài đặt"; color: "#FFFFFF"; px: 26 * pg.u }
    Repeater {
        model: 4
        Item {
            id: row
            readonly property bool isSwitch: index < 2
            readonly property bool on: index === 0 ? pg.soundOn : pg.laneOn
            x: 12 * pg.u; y: (46 + index * 52) * pg.u; width: 456 * pg.u; height: 46 * pg.u
            PixRect { anchors.fill: parent; radius: 14 * pg.u; color: tap.pressed ? "#202020" : "#101010" }
            SnapText {
                family: pg.face; crisp: pg.crisp
                x: 18 * pg.u; y: 9 * pg.u; px: 22 * pg.u
                text: index === 0 ? "Âm cảnh báo" : index === 1 ? "Cảnh báo lệch làn" : index === 2 ? "Thông số xe"
                      : pg.recalDone ? "Đã bắt đầu hiệu chỉnh lại" : pg.recalArmed ? "Nhấn lần nữa để xác nhận" : "Hiệu chỉnh lại camera"
                color: index === 3 && pg.recalArmed ? "#FF7A00" : index === 3 && pg.recalDone ? "#00B000" : "#FFFFFF"
            }
            // switch: green pill with the knob right = on, grey pill with the knob left = off
            Item {
                visible: row.isSwitch
                x: parent.width - width - 16 * pg.u; y: 8 * pg.u; width: 58 * pg.u; height: 30 * pg.u
                PixRect { anchors.fill: parent; radius: height / 2; color: row.on ? "#00B000" : "#303030" }
                PixRect { width: 24 * pg.u; height: 24 * pg.u; radius: height / 2; color: "#FFFFFF"
                          y: 3 * pg.u; x: row.on ? parent.width - width - 3 * pg.u : 3 * pg.u }
            }
            SnapText { visible: index === 2; family: pg.face; crisp: pg.crisp; x: parent.width - 40 * pg.u; y: 4 * pg.u; text: "›"; color: "#FFFFFF"; px: 30 * pg.u }
            TapArea { id: tap; anchors.fill: parent; name: "setting" + index; onTapped: if (pg.act()) pg.activate(index) }
        }
    }
    Item {
        x: 248 * pg.u; y: 258 * pg.u; width: 220 * pg.u; height: 54 * pg.u
        PixRect { anchors.fill: parent; radius: height / 2; color: "#FFFFFF" }
        SnapText { family: pg.face; crisp: pg.crisp; halign: "center"; x: parent.width / 2 - width / 2; y: 13 * pg.u; text: "Xong"; color: "#000000"; px: 22 * pg.u }
        TapArea { anchors.fill: parent; name: "settings-done"; onTapped: if (pg.act()) pg.close("done") }
    }
}
