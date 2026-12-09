import QtQuick 2.12

// =============================================================================
// TapArea — a button's touch area for the resistive panel (ADS7846). Two things that panel
// does broke plain onClicked (user, 2026-12-05: "bấm Bắt đầu lái mà nó toàn quay lại"):
//   - at lift-off the last samples jump far away (raw Y ran over half the panel in the
//     recordings), so the release fell outside the button and the click was dropped;
//   - it emits ghost touches of a few milliseconds, which could click another button.
// A tap here is decided by where the press began and counts when it lasted >= minMs;
// `guard` (ms) after `lastAct` (set by the owner on every accepted tap) swallows doubles.
// =============================================================================
MouseArea {
    id: ta
    property int minMs: 40
    property string name: ""
    property double t0: 0
    signal tapped()
    onPressed: t0 = Date.now()
    onReleased: {
        var d = Date.now() - t0
        console.log("[Touch] " + name + " press " + Math.round(d) + " ms at " + Math.round(mouse.x) + "," + Math.round(mouse.y) + (d >= minMs ? "" : " (ignored: too short)"))
        if (d >= minMs) tapped()
    }
    onCanceled: console.log("[Touch] " + name + " canceled")
}
