import QtQuick 2.12
import QtQuick.Shapes 1.12

// =============================================================================
// SEVEN-SEGMENT DIGIT - CHUẨN XÁC THEO MẪU ĐỒNG HỒ ĐIỆN TỬ Ô TÔ / XE MÁY
// Khớp 100% hình học: Vát chéo 45 độ, thanh ngang giữa hình lục giác nhọn,
// khe hở nhỏ 2px sắc nét và các thanh chưa sáng hiện màu xám than âm bản.
// =============================================================================
Item {
    id: rootSeg
    property string digit: " "         // "0"-"9", "-", " "
    property color onColor: "#00E5FF"
    property color offColor: "transparent" // Triệt tiêu hoàn toàn bóng mờ đèn nền LCD
    property bool showDot: false
    property color dotColor: onColor

    width: 32
    height: 50

    readonly property var segMap: ({
        "0": [1, 1, 1, 1, 1, 1, 0],
        "1": [0, 1, 1, 0, 0, 0, 0],
        "2": [1, 1, 0, 1, 1, 0, 1],
        "3": [1, 1, 1, 1, 0, 0, 1],
        "4": [0, 1, 1, 0, 0, 1, 1],
        "5": [1, 0, 1, 1, 0, 1, 1],
        "6": [1, 0, 1, 1, 1, 1, 1],
        "7": [1, 1, 1, 0, 0, 0, 0],
        "8": [1, 1, 1, 1, 1, 1, 1],
        "9": [1, 1, 1, 1, 0, 1, 1],
        "-": [0, 0, 0, 0, 0, 0, 1]
    })

    readonly property var active: segMap[digit] || [0, 0, 0, 0, 0, 0, 0]

    Item {
        width: 126
        height: 180
        scale: Math.min(rootSeg.width / 126, rootSeg.height / 180)
        anchors.centerIn: parent

        Shape {
            anchors.fill: parent
            antialiasing: true
            smooth: true
            layer.enabled: true
            layer.smooth: true

            // Segment a (Thanh ngang đỉnh - Vát chéo 45 độ hai đầu)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.active[0] ? rootSeg.onColor : rootSeg.offColor
                startX: 29.2; startY: 0
                PathLine { x: 121.2; y: 0 }
                PathLine { x: 102.7; y: 18 }
                PathLine { x: 42.7; y: 18 }
                PathLine { x: 29.2; y: 0 }
                Behavior on fillColor { ColorAnimation { duration: 60 } }
            }

            // Segment b (Thanh dọc trên phải - Khớp khít góc trên và giữa)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.active[1] ? rootSeg.onColor : rootSeg.offColor
                startX: 124.6; startY: 4
                PathLine { x: 112.9; y: 88 }
                PathLine { x: 96.1; y: 79.0 }
                PathLine { x: 104.4; y: 20 }
                PathLine { x: 124.6; y: 4 }
                Behavior on fillColor { ColorAnimation { duration: 60 } }
            }

            // Segment c (Thanh dọc dưới phải - Khớp khít góc giữa và đáy)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.active[2] ? rootSeg.onColor : rootSeg.offColor
                startX: 112.3; startY: 92
                PathLine { x: 100.6; y: 176 }
                PathLine { x: 84.8; y: 160 }
                PathLine { x: 93.1; y: 101.0 }
                PathLine { x: 112.3; y: 92 }
                Behavior on fillColor { ColorAnimation { duration: 60 } }
            }

            // Segment d (Thanh ngang đáy - Vát chéo 45 độ hai đầu)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.active[3] ? rootSeg.onColor : rootSeg.offColor
                startX: 22.5; startY: 162
                PathLine { x: 82.5; y: 162 }
                PathLine { x: 96.0; y: 180 }
                PathLine { x: 4.0; y: 180 }
                PathLine { x: 22.5; y: 162 }
                Behavior on fillColor { ColorAnimation { duration: 60 } }
            }

            // Segment e (Thanh dọc dưới trái)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.active[4] ? rootSeg.onColor : rootSeg.offColor
                startX: 29.1; startY: 101.0
                PathLine { x: 20.8; y: 160 }
                PathLine { x: 0.6; y: 176 }
                PathLine { x: 12.3; y: 92 }
                PathLine { x: 29.1; y: 101.0 }
                Behavior on fillColor { ColorAnimation { duration: 60 } }
            }

            // Segment f (Thanh dọc trên trái)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.active[5] ? rootSeg.onColor : rootSeg.offColor
                startX: 24.6; startY: 4
                PathLine { x: 40.4; y: 20 }
                PathLine { x: 32.1; y: 79.0 }
                PathLine { x: 12.9; y: 88 }
                PathLine { x: 24.6; y: 4 }
                Behavior on fillColor { ColorAnimation { duration: 60 } }
            }

            // Segment g (Thanh ngang giữa - Hình lục giác nhọn hai đầu <=====>)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.active[6] ? rootSeg.onColor : rootSeg.offColor
                startX: 16.6; startY: 90
                PathLine { x: 33.9; y: 81.0 }
                PathLine { x: 93.9; y: 81.0 }
                PathLine { x: 108.6; y: 90 }
                PathLine { x: 91.3; y: 99.0 }
                PathLine { x: 31.3; y: 99.0 }
                PathLine { x: 16.6; y: 90 }
                Behavior on fillColor { ColorAnimation { duration: 60 } }
            }

            // Dấu chấm số thập phân hình thoi nghiêng (Slanted Diamond Dot)
            ShapePath {
                strokeColor: "transparent"
                strokeWidth: 0
                fillColor: rootSeg.showDot ? rootSeg.dotColor : "transparent"
                startX: 106.9; startY: 166
                PathLine { x: 120.9; y: 166 }
                PathLine { x: 119.0; y: 180 }
                PathLine { x: 105.0; y: 180 }
                PathLine { x: 106.9; y: 166 }
            }
        }
    }
}

