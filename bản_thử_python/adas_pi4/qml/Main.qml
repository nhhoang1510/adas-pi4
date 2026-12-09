import QtQuick 2.12
import QtQuick.Window 2.12
import QtQuick.Shapes 1.12

// =============================================================================
// ADAS CLUSTER HMI - 3.5" 480x320 LANDSCAPE (CLEAN PURE HUD DISPLAY)
// ISO 2575 / SAE J2802: Xanh = An toàn, Vàng = Chú ý, Đỏ = Nguy hiểm
// Target: Raspberry Pi 4 (linuxfb / eglfs), Qt 5.12 / Qt 5.15
// Tối ưu 100% bằng QtQuick.Shapes SceneGraph, triệt tiêu hở sáng LCD ban đêm
// =============================================================================
Window {
    id: root
    width: 480
    height: 320
    visible: true
    color: "#000000"            // Đen tuyền tuyệt đối, chống hở sáng LCD SPI
    title: "ADAS Cockpit Cluster"

    // =========================================================================
    // 1. BACKEND PROPERTY INTERFACE (KẾT NỐI TRỰC TIẾP BACKEND THẬT C++)
    // =========================================================================
    property int  speed: (typeof adasBackend !== "undefined") ? adasBackend.speed : 0
    property real distance: (typeof adasBackend !== "undefined") ? adasBackend.leadDist : -1.0
    property bool laneDepartureLeft: (typeof adasBackend !== "undefined") ? (adasBackend.laneStatus === "DEPARTURE_LEFT" || adasBackend.laneStatus === "DRIFT_LEFT") && !turnLeftActive : false
    property bool laneDepartureRight: (typeof adasBackend !== "undefined") ? (adasBackend.laneStatus === "DEPARTURE_RIGHT" || adasBackend.laneStatus === "DRIFT_RIGHT") && !turnRightActive : false
    property bool fcwActive: (typeof adasBackend !== "undefined") ? (adasBackend.threatLevel >= 2) : false
    property bool cameraOk: (typeof adasBackend !== "undefined") ? (adasBackend.fps > 0) : true
    property bool canConnected: true           // CAN / OBD-II
    property bool adasActive: true             // ADAS đang chạy
    property bool demoMode: false              // Kết nối backend thật

    // Xi-nhan: CHỈ hoạt động khi nhận được tín hiệu từ OBD-II / CAN bus qua adasBackend (hoặc phím A/D khi test)
    property bool turnLeftActive: (typeof adasBackend !== "undefined" && typeof adasBackend.turnLeft !== "undefined")
                                  ? adasBackend.turnLeft : false
    property bool turnRightActive: (typeof adasBackend !== "undefined" && typeof adasBackend.turnRight !== "undefined")
                                   ? adasBackend.turnRight : false

    // Quay màn hình (0 độ: Laptop/chuẩn, 180 độ: LCD SPI lắp ngược)
    property int displayRotation: 0

    // =========================================================================
    // 2. DESIGN TOKENS & AUTOMOTIVE COLOR SYSTEM
    // =========================================================================
    readonly property real u: Math.min(width / 480, height / 320)

    readonly property color colSafe:    "#00E676"
    readonly property color colCaution: "#FFB300"
    readonly property color colDanger:  "#FF3B30"
    readonly property color colCyan:    "#00E5FF"
    readonly property color colText:    "#F1F5F9"
    readonly property color colTextSub: "#94A3B8"
    readonly property color colTextDim: "#475569"
    readonly property color colOff:     "#1E293B"

    readonly property real distMaxDetect: 80.0
    readonly property real distCaution: 25.0
    readonly property real distDanger: 12.0

    readonly property bool hasLeadVehicle: distance > 0 && distance <= distMaxDetect
    readonly property bool isCollisionRisk: fcwActive || (hasLeadVehicle && distance < distDanger)
    readonly property bool laneWarning: laneDepartureLeft || laneDepartureRight

    readonly property color leadCarColor: {
        if (!hasLeadVehicle) return "transparent"
        if (distance < distDanger) return colDanger
        if (distance < distCaution) return colCaution
        return colSafe
    }

    readonly property color distTextColor: {
        if (!hasLeadVehicle) return colTextDim
        if (distance < distDanger) return colDanger
        if (distance < distCaution) return colCaution
        return colText
    }

    // Nhịp nháy cảnh báo 2.5 Hz (chu kỳ 400 ms) theo chuẩn an toàn ô tô
    property bool blinkState: false
    Timer {
        interval: 200
        repeat: true
        running: true
        onTriggered: root.blinkState = !root.blinkState
    }

    function rgba(c, a) { return Qt.rgba(c.r, c.g, c.b, a) }

    // =========================================================================
    // 3. ĐƯỜNG & VẠCH LÀN PERSPECTIVE 3D
    // =========================================================================
    readonly property real vpX: width * 0.5
    readonly property real vpY: 76 * u
    readonly property real roadBottomY: 316 * u

    readonly property color laneColLeft: laneDepartureLeft
                                         ? (blinkState ? colDanger : colCaution) : colSafe
    readonly property color laneColRight: laneDepartureRight
                                          ? (blinkState ? colDanger : colCaution) : colSafe

    // =========================================================================
    // 3. KHUNG HIỂN THỊ HMI (XOAY THEO DISPLAYROTATION)
    // =========================================================================
    Item {
        id: displayRoot
        anchors.fill: parent
        rotation: root.displayRotation
        transformOrigin: Item.Center
        antialiasing: true
        smooth: true
        layer.enabled: true
        layer.smooth: true

        // 3.1 Vạch phân làn giữa (Đường kẻ đứt quãng neon sắc nét, bo tròn mượt góc)
        Repeater {
            model: 3
            Rectangle {
                readonly property real t1: (index + 0.30) / 4.2
                readonly property real t2: (index + 0.72) / 4.2
                readonly property real y1: root.vpY + t1 * t1 * (root.roadBottomY - root.vpY)
                readonly property real y2: root.vpY + t2 * t2 * (root.roadBottomY - root.vpY)
                width: Math.max(2, (1.2 + t2 * t2 * 3.5) * root.u)
                height: Math.max(2, y2 - y1)
                radius: width / 2
                antialiasing: true
                smooth: true
                x: root.vpX - width / 2
                y: y1
                color: root.colCyan
            }
        }

        // 3.2 Hai vạch biên làn (Kích hoạt khử răng cưa và bo tròn góc mượt mà)
        Shape {
            id: laneLeft
            anchors.fill: parent
            antialiasing: true
            smooth: true
            layer.enabled: true
            layer.smooth: true
            ShapePath {
                strokeColor: root.laneColLeft
                strokeWidth: 2.5 * root.u
                fillColor: root.laneColLeft
                capStyle: ShapePath.RoundCap
                joinStyle: ShapePath.RoundJoin
                startX: root.vpX - 17 * root.u; startY: root.vpY
                PathLine { x: root.vpX - 12 * root.u;  y: root.vpY }
                PathLine { x: root.vpX - 146 * root.u; y: root.roadBottomY }
                PathLine { x: root.vpX - 168 * root.u; y: root.roadBottomY }
                PathLine { x: root.vpX - 17 * root.u;  y: root.vpY }
            }
        }

        Shape {
            id: laneRight
            anchors.fill: parent
            antialiasing: true
            smooth: true
            layer.enabled: true
            layer.smooth: true
            ShapePath {
                strokeColor: root.laneColRight
                strokeWidth: 2.5 * root.u
                fillColor: root.laneColRight
                capStyle: ShapePath.RoundCap
                joinStyle: ShapePath.RoundJoin
                startX: root.vpX + 12 * root.u; startY: root.vpY
                PathLine { x: root.vpX + 17 * root.u;  y: root.vpY }
                PathLine { x: root.vpX + 168 * root.u; y: root.roadBottomY }
                PathLine { x: root.vpX + 146 * root.u; y: root.roadBottomY }
                PathLine { x: root.vpX + 12 * root.u;  y: root.vpY }
            }
        }

        // =========================================================================
        // 4. XE PHÍA TRƯỚC (WIREFRAME NHÌN TỪ SAU)
        // =========================================================================
        Item {
            id: leadCarItem
            visible: opacity > 0.01
            antialiasing: true
            smooth: true
            layer.enabled: true
            layer.smooth: true

            readonly property real distNorm: Math.max(0.0, Math.min(1.0, (root.distance - 2.0) / 48.0))
            readonly property real perspectiveScale: 1.15 - distNorm * 0.65

            width: 100 * root.u * perspectiveScale
            height: 70 * root.u * perspectiveScale
            x: root.vpX - width / 2
            y: root.vpY + (1.0 - distNorm) * 58 * root.u + 6 * root.u

            Behavior on y      { NumberAnimation { duration: 150; easing.type: Easing.OutQuad } }
            Behavior on width  { NumberAnimation { duration: 150; easing.type: Easing.OutQuad } }
            Behavior on height { NumberAnimation { duration: 150; easing.type: Easing.OutQuad } }

            opacity: root.hasLeadVehicle ? 1.0 : 0.0
            Behavior on opacity { NumberAnimation { duration: 250; easing.type: Easing.OutCubic } }

            // 1. Bóng gầm xe tiếp xúc mặt đường (Ground shadow phối cảnh)
            Rectangle {
                width: parent.width * 0.85
                height: Math.max(3, parent.height * 0.10)
                radius: height / 2
                anchors.horizontalCenter: parent.horizontalCenter
                anchors.bottom: parent.bottom
                anchors.bottomMargin: -parent.height * 0.02
                color: root.rgba(root.leadCarColor, 0.22)
            }

            Shape {
                width: 100
                height: 70
                scale: parent.width / 100
                transformOrigin: Item.TopLeft

                // 2. Hai bánh xe sau (Rear Rubber Tires bám đường)
                ShapePath {
                    strokeColor: "#3A404D"
                    strokeWidth: 1.0
                    fillColor: "#181B22"
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: "M 10 44 L 17 44 Q 18 44 18 45 L 18 63 Q 18 64 17 64 L 10 64 Q 9 64 9 63 L 9 45 Q 9 44 10 44 Z " +
                              "M 83 44 L 90 44 Q 91 44 91 45 L 91 63 Q 91 64 90 64 L 83 64 Q 82 64 82 63 L 82 45 Q 82 44 83 44 Z"
                    }
                }

                // 3. Khung thân xe nhìn từ sau (Mui cong mượt, vai nở rộng, hốc bánh xe bo tròn)
                ShapePath {
                    strokeColor: root.leadCarColor
                    strokeWidth: 2.0
                    fillColor: root.rgba(root.leadCarColor, 0.08)
                    capStyle: ShapePath.RoundCap
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: "M 34 10 " +
                              "Q 50 9 66 10 " +
                              "C 72 10 77 20 80 27 " +
                              "C 82 30 87 33 90 38 " +
                              "C 93 44 93 52 91 58 " +
                              "Q 90 62 85 62 " +
                              "L 76 62 L 72 59 L 28 59 L 24 62 L 15 62 " +
                              "Q 10 62 9 58 " +
                              "C 7 52 7 44 10 38 " +
                              "C 13 33 18 30 20 27 " +
                              "C 23 20 28 10 34 10 Z"
                    }
                }

                // 4. Kính chắn gió phía sau (Rear Windshield vát mép bo cong)
                ShapePath {
                    strokeColor: root.rgba(root.leadCarColor, 0.65)
                    strokeWidth: 1.2
                    fillColor: root.rgba(root.leadCarColor, 0.22)
                    capStyle: ShapePath.RoundCap
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: "M 36 12 " +
                              "Q 50 11 64 12 " +
                              "C 69 13 73 20 76 26 " +
                              "Q 50 27 24 26 " +
                              "C 27 20 31 13 36 12 Z"
                    }
                }

                // 5. Vạch sưởi kính hậu & Gờ nắp cốp sau
                ShapePath {
                    strokeColor: root.rgba(root.leadCarColor, 0.35)
                    strokeWidth: 0.8
                    fillColor: "transparent"
                    PathSvg {
                        path: "M 30 17 L 70 17 M 27 21 L 73 21 M 22 32 L 78 32"
                    }
                }

                // 6. Đèn phanh thứ ba trên nóc kính sau (Third Brake Light / CHMSL)
                ShapePath {
                    strokeColor: "transparent"
                    fillColor: root.isCollisionRisk ? "#FF1744" : "#FF334B"
                    PathSvg {
                        path: "M 44 12.5 L 56 12.5 L 56 14.3 L 44 14.3 Z"
                    }
                }

                // 7. Gương chiếu hậu khí động học 2 bên
                ShapePath {
                    strokeColor: root.leadCarColor
                    strokeWidth: 1.2
                    fillColor: root.rgba(root.leadCarColor, 0.15)
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: "M 16 27 L 21 27 Q 22 27 22 28 L 22 30 Q 22 31 21 31 L 16 31 Q 15 31 15 30 L 15 28 Q 15 27 16 27 Z " +
                              "M 79 27 L 84 27 Q 85 27 85 28 L 85 30 Q 85 31 84 31 L 79 31 Q 78 31 78 30 L 78 28 Q 78 27 79 27 Z"
                    }
                }

                // 8. Cụm đèn hậu thể thao 2 bên (Sculpted L-shape Taillights)
                ShapePath {
                    strokeColor: root.isCollisionRisk ? "#FF1744" : "#FF3B56"
                    strokeWidth: 1.2
                    fillColor: root.isCollisionRisk ? "#FF1744" : "#FF223A"
                    capStyle: ShapePath.RoundCap
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: "M 12 37 L 34 38 Q 35 43 31 44 L 15 43 Q 12 41 12 37 Z " +
                              "M 88 37 L 66 38 Q 65 43 69 44 L 85 43 Q 88 41 88 37 Z"
                    }
                }

                // 9. Dải LED định vị ngang nối liền 2 đèn hậu (Horizon LED Lightbar)
                ShapePath {
                    strokeColor: root.isCollisionRisk ? "#FF1744" : "#FF334B"
                    strokeWidth: root.isCollisionRisk ? 2.2 : 1.4
                    fillColor: "transparent"
                    capStyle: ShapePath.RoundCap
                    PathSvg { path: "M 34 39 L 66 39" }
                }

                // 10. Biển số xe trung tâm
                ShapePath {
                    strokeColor: root.rgba(root.leadCarColor, 0.50)
                    strokeWidth: 1.0
                    fillColor: "#0E1116"
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: "M 42 46 L 58 46 Q 59 46 59 47 L 59 53 Q 59 54 58 54 L 42 54 Q 41 54 41 53 L 41 47 Q 41 46 42 46 Z " +
                              "M 44 50 L 56 50"
                    }
                }

                // 11. Đèn phản quang an toàn cản sau
                ShapePath {
                    strokeColor: root.isCollisionRisk ? "#FF1744" : "#FF334B"
                    strokeWidth: 2.0
                    fillColor: "transparent"
                    capStyle: ShapePath.RoundCap
                    PathSvg { path: "M 16 54 L 23 54 M 77 54 L 84 54" }
                }

                // 12. Cặp ống xả thể thao dưới cản sau (Dual Oval Exhaust Tips)
                ShapePath {
                    strokeColor: "#707888"
                    strokeWidth: 1.0
                    fillColor: "#1A1D24"
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: "M 23 57 L 27 57 Q 28 57 28 58.5 L 28 58.5 Q 28 60 27 60 L 23 60 Q 22 60 22 58.5 L 22 58.5 Q 22 57 23 57 Z " +
                              "M 73 57 L 77 57 Q 78 57 78 58.5 L 78 58.5 Q 78 60 77 60 L 73 60 Q 72 60 72 58.5 L 72 58.5 Q 72 57 73 57 Z"
                    }
                }
            } // Hết Shape
        } // Hết leadCarItem

        // =========================================================================
        // 5. KHOẢNG CÁCH XE TRƯỚC (CHÍNH GIỮA ĐÁY - CÂN ĐỐI VỚI VẬN TỐC Ở ĐỈNH)
        // =========================================================================
        Item {
            id: distanceCluster
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 10 * root.u
            width: 130 * root.u
            height: 46 * root.u

            Row {
                anchors.centerIn: parent
                spacing: 4 * root.u

                // Hàng số 7-Segment cho cự ly xe (SH350i Negative LCD style: XX.X m hoặc --.- m)
                Row {
                    id: distRow
                    spacing: 3 * root.u
                    anchors.verticalCenter: parent.verticalCenter

                    readonly property string distStr: root.hasLeadVehicle ? root.distance.toFixed(1) : "--.-"
                    readonly property var parts: distStr.split('.')
                    readonly property string intPart: parts[0] || "--"
                    readonly property string decPart: parts[1] || "-"

                    SevenSegmentDigit {
                        digit: distRow.intPart.length >= 2 ? distRow.intPart[0] : " "
                        onColor: root.hasLeadVehicle ? root.distTextColor : root.colTextDim
                        width: 20 * root.u
                        height: 32 * root.u
                    }

                    SevenSegmentDigit {
                        digit: distRow.intPart.length >= 2 ? distRow.intPart[1] : (distRow.intPart.length === 1 ? distRow.intPart[0] : "-")
                        showDot: true
                        dotColor: root.hasLeadVehicle ? root.distTextColor : root.colTextDim
                        onColor: root.hasLeadVehicle ? root.distTextColor : root.colTextDim
                        width: 20 * root.u
                        height: 32 * root.u
                    }

                    SevenSegmentDigit {
                        digit: distRow.decPart.length >= 1 ? distRow.decPart[0] : "-"
                        onColor: root.hasLeadVehicle ? root.distTextColor : root.colTextDim
                        width: 20 * root.u
                        height: 32 * root.u
                    }
                }

                Text {
                    text: "M"
                    color: root.hasLeadVehicle ? "#FFFFFF" : root.colTextDim
                    font.pixelSize: 16 * root.u
                    font.bold: true
                    font.letterSpacing: 1.5
                    font.family: "Ubuntu, DejaVu Sans, sans-serif"
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 5 * root.u
                }
            }
        }

        // =========================================================================
        // 6. XI-NHAN TRÁI (CHỈ XUẤT HIỆN & NHẤP NHÁY KHI CÓ TÍN HIỆU TỪ OBD-II / CAN)
        // =========================================================================
        Item {
            id: turnSignalLeft
            width: 48 * root.u
            height: 40 * root.u
            anchors.left: parent.left
            anchors.leftMargin: 20 * root.u
            anchors.top: parent.top
            anchors.topMargin: 16 * root.u

            // CHỈ hiển thị khi có tín hiệu từ OBD-II, bình thường ẩn 100% không để lại bóng mờ
            visible: active
            readonly property bool active: root.turnLeftActive
            readonly property bool lit: active ? root.blinkState : false

            Shape {
                anchors.centerIn: parent
                width: 36 * root.u
                height: 26 * root.u

                ShapePath {
                    strokeColor: turnSignalLeft.lit ? root.colSafe : "transparent"
                    strokeWidth: 2.5 * root.u
                    fillColor: turnSignalLeft.lit ? root.colSafe : "transparent"
                    joinStyle: ShapePath.RoundJoin
                    capStyle: ShapePath.RoundCap

                    // Mũi tên xi-nhan chỉ sang trái: ◄===
                    startX: 13 * root.u; startY: 3 * root.u
                    PathLine { x: 2 * root.u;  y: 13 * root.u }
                    PathLine { x: 13 * root.u; y: 23 * root.u }
                    PathLine { x: 13 * root.u; y: 17 * root.u }
                    PathLine { x: 34 * root.u; y: 17 * root.u }
                    PathLine { x: 34 * root.u; y: 9 * root.u }
                    PathLine { x: 13 * root.u; y: 9 * root.u }
                    PathLine { x: 13 * root.u; y: 3 * root.u }
                }
            }
        }

        // =========================================================================
        // 7. XI-NHAN PHẢI (CHỈ XUẤT HIỆN & NHẤP NHÁY KHI CÓ TÍN HIỆU TỪ OBD-II / CAN)
        // =========================================================================
        Item {
            id: turnSignalRight
            width: 48 * root.u
            height: 40 * root.u
            anchors.right: parent.right
            anchors.rightMargin: 20 * root.u
            anchors.top: parent.top
            anchors.topMargin: 16 * root.u

            // CHỈ hiển thị khi có tín hiệu từ OBD-II, bình thường ẩn 100% không để lại bóng mờ
            visible: active
            readonly property bool active: root.turnRightActive
            readonly property bool lit: active ? root.blinkState : false

            Shape {
                anchors.centerIn: parent
                width: 36 * root.u
                height: 26 * root.u

                ShapePath {
                    strokeColor: turnSignalRight.lit ? root.colSafe : "transparent"
                    strokeWidth: 2.5 * root.u
                    fillColor: turnSignalRight.lit ? root.colSafe : "transparent"
                    joinStyle: ShapePath.RoundJoin
                    capStyle: ShapePath.RoundCap

                    // Mũi tên xi-nhan chỉ sang phải: ===►
                    startX: 23 * root.u; startY: 3 * root.u
                    PathLine { x: 34 * root.u; y: 13 * root.u }
                    PathLine { x: 23 * root.u; y: 23 * root.u }
                    PathLine { x: 23 * root.u; y: 17 * root.u }
                    PathLine { x: 2 * root.u;  y: 17 * root.u }
                    PathLine { x: 2 * root.u;  y: 9 * root.u }
                    PathLine { x: 23 * root.u; y: 9 * root.u }
                    PathLine { x: 23 * root.u; y: 3 * root.u }
                }
            }
        }

        // =========================================================================
        // 8. ĐỒNG HỒ TỐC ĐỘ (CHÍNH GIỮA TRÊN - CENTER COCKPIT)
        // =========================================================================
        Item {
            id: speedCluster
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.top: parent.top
            anchors.topMargin: 8 * root.u
            width: 140 * root.u
            height: 60 * root.u

            Row {
                anchors.centerIn: parent
                spacing: 5 * root.u

                // Hàng số 7-Segment tốc độ (phong cách mặt đồng hồ xe máy Honda SH350i)
                Row {
                    spacing: 4 * root.u
                    anchors.verticalCenter: parent.verticalCenter

                    SevenSegmentDigit {
                        visible: root.speed >= 100
                        digit: root.speed >= 100 ? Math.floor(root.speed / 100).toString() : " "
                        onColor: "#00E5FF"
                        width: 30 * root.u
                        height: 48 * root.u
                    }

                    SevenSegmentDigit {
                        digit: root.speed >= 10 ? (Math.floor((root.speed % 100) / 10)).toString() : (root.speed >= 100 ? "0" : " ")
                        onColor: "#00E5FF"
                        width: 30 * root.u
                        height: 48 * root.u
                    }

                    SevenSegmentDigit {
                        digit: (root.speed % 10).toString()
                        onColor: "#00E5FF"
                        width: 30 * root.u
                        height: 48 * root.u
                    }
                }

                Text {
                    id: unitText
                    text: "KM/H"
                    color: "#FFFFFF"
                    font.pixelSize: 18 * root.u
                    font.bold: true
                    font.letterSpacing: 2.0
                    font.family: "Ubuntu, DejaVu Sans, sans-serif"
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 8 * root.u
                }
            }
        }

        // =========================================================================
        // =========================================================================
        // 9. BIỂU TƯỢNG CẢNH BÁO LỆCH LÀN & ĐIỀU HƯỚNG VỀ LÀN (LDW GUIDANCE ICON)
        // Khi lệch làn trái -> Hiện vạch trái cảnh báo + 3 mũi tên chỉ sang PHẢI (đánh lái về phải)
        // Khi lệch làn phải -> Hiện vạch phải cảnh báo + 3 mũi tên chỉ sang TRÁI (đánh lái về trái)
        // =========================================================================
        Item {
            id: ldwAlertTag
            visible: root.laneWarning && !root.isCollisionRisk
            width: 100 * root.u
            height: 28 * root.u
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.bottom: distanceCluster.top
            anchors.bottomMargin: 5 * root.u
            z: 40
            antialiasing: true
            smooth: true
            layer.enabled: true
            layer.smooth: true

            // Khung Badge nền tối bo tròn viền cảnh báo
            Rectangle {
                anchors.fill: parent
                radius: height / 2
                color: root.rgba("#0E1116", 0.85)
                border.color: root.blinkState ? root.colDanger : root.colCaution
                border.width: 1.2 * root.u
            }

            Shape {
                width: 100
                height: 28
                scale: root.u
                transformOrigin: Item.Center
                anchors.centerIn: parent

                // Vạch làn bên TRÁI (Nghiêng / )
                ShapePath {
                    strokeColor: root.laneDepartureLeft ? (root.blinkState ? root.colDanger : root.colCaution) : "#3E4450"
                    strokeWidth: root.laneDepartureLeft ? 3.0 : 1.8
                    fillColor: "transparent"
                    capStyle: ShapePath.RoundCap
                    startX: 18; startY: 21
                    PathLine { x: 25; y: 7 }
                }

                // Vạch làn bên PHẢI (Nghiêng \ )
                ShapePath {
                    strokeColor: root.laneDepartureRight ? (root.blinkState ? root.colDanger : root.colCaution) : "#3E4450"
                    strokeWidth: root.laneDepartureRight ? 3.0 : 1.8
                    fillColor: "transparent"
                    capStyle: ShapePath.RoundCap
                    startX: 82; startY: 21
                    PathLine { x: 75; y: 7 }
                }

                // Cụm 3 mũi tên Chevrons chỉ hướng cần đánh lái để trở về làn an toàn
                ShapePath {
                    strokeColor: root.blinkState ? root.colDanger : root.colCaution
                    strokeWidth: 2.6
                    fillColor: "transparent"
                    capStyle: ShapePath.RoundCap
                    joinStyle: ShapePath.RoundJoin
                    PathSvg {
                        path: root.laneDepartureLeft
                            ? "M 36 8 L 43 14 L 36 20 M 47 8 L 54 14 L 47 20 M 58 8 L 65 14 L 58 20"
                            : "M 64 8 L 57 14 L 64 20 M 53 8 L 46 14 L 53 20 M 42 8 L 35 14 L 42 20"
                    }
                }
            }
        }

    } // Hết displayRoot

    // =========================================================================
    // 10. PHÍM TẮT & TEST TƯƠNG TÁC
    // =========================================================================
    Item {
        anchors.fill: parent
        focus: true
        Keys.onPressed: {
            // Phím R / Space: Đảo 0 <-> 180 độ
            if (event.key === Qt.Key_R || event.key === Qt.Key_Space) {
                root.displayRotation = (root.displayRotation === 0 ? 180 : 0);
                event.accepted = true;
            }
            // Phím A hoặc Mũi tên trái: Bật/Tắt xi-nhan trái
            else if (event.key === Qt.Key_A || event.key === Qt.Key_Left) {
                root.turnLeftActive = !root.turnLeftActive;
                event.accepted = true;
            }
            // Phím D hoặc Mũi tên phải: Bật/Tắt xi-nhan phải
            else if (event.key === Qt.Key_D || event.key === Qt.Key_Right) {
                root.turnRightActive = !root.turnRightActive;
                event.accepted = true;
            }
        }
        MouseArea {
            anchors.fill: parent
            onDoubleClicked: {
                root.displayRotation = (root.displayRotation === 0 ? 180 : 0);
            }
        }
    }
}

