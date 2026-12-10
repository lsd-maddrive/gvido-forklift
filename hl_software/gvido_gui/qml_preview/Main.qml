import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

ApplicationWindow {
    id: screen
    width: 1120
    height: 720
    minimumWidth: 970
    minimumHeight: 690
    visible: true
    title: "Gvido · Панель штабеллера"
    color: "#101419"
    palette.highlight: accent

    readonly property color ink: "#eef1f5"
    readonly property color muted: "#a5b0bf"
    readonly property color panel: "#1a222b"
    readonly property color border: "#2b3642"
    readonly property color accent: "#ff944e"
    readonly property color green: "#79dbaf"
    property var bridge: null
    readonly property bool live: bridge !== null
    readonly property var feedback: live ? bridge.state : ({})
    readonly property bool ready: !live || feedback.ready
    readonly property bool plcOnline: live && ready && (feedback.faultsValid || feedback.wheelsValid)
    readonly property int heightMax: live ? (ready ? feedback.heightMax : -1) : 100
    readonly property int acceptedHeight: live
        ? (ready && feedback.heightValid ? feedback.height : -1) : targetHeight
    readonly property bool resetActive: live ? ready && feedback.resetting : resetting
    property int targetHeight: 35
    property bool leftRun: true
    property bool previewLiftRun: false
    readonly property bool liftRun: live ? ready && feedback.liftRun : previewLiftRun
    property bool rightRun: true
    property bool resetting: false

    function submitHeight() {
        if (!heightInput.acceptableInput || !ready || heightMax < 0)
            return
        const height = Number(heightInput.text)
        if (live) bridge.setHeight(height)
        else targetHeight = height
    }

    component Caption: Label {
        color: screen.muted
        font.pixelSize: 13
    }

    component Heading: Label {
        color: screen.ink
        font.pixelSize: 20
        font.weight: Font.DemiBold
    }

    component Card: Rectangle {
        color: screen.panel
        radius: 16
        border.color: screen.border
    }

    component Action: Button {
        id: button
        property color tint: "#2b3642"
        property color labelColor: screen.ink
        implicitHeight: 44
        horizontalPadding: 13
        contentItem: Label {
            text: button.text
            color: button.enabled ? button.labelColor : screen.muted
            font.pixelSize: 13
            font.weight: Font.DemiBold
            horizontalAlignment: Text.AlignHCenter
            verticalAlignment: Text.AlignVCenter
        }
        background: Rectangle {
            radius: 9
            color: button.enabled && button.hovered ? Qt.lighter(button.tint, 1.17) : button.tint
            opacity: button.enabled ? 1 : 0.55
            border.color: button.activeFocus ? screen.accent : "transparent"
            Behavior on color { ColorAnimation { duration: 110 } }
        }
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 26
        spacing: 18

        RowLayout {
            Layout.fillWidth: true
            ColumnLayout {
                spacing: 4
                Heading { text: "GVIDO"; color: screen.accent; font.pixelSize: 32 }
                Caption { text: "Учебный стенд · штабеллер" }
            }
            Item { Layout.fillWidth: true }
            Rectangle {
                implicitWidth: demo.implicitWidth + 26
                implicitHeight: 33
                radius: 16
                color: "#30251f"
                Label {
                    id: demo
                    anchors.centerIn: parent
                    text: !screen.live ? "Демонстрационные данные"
                          : screen.plcOnline ? "ПЛК · Данные поступают"
                          : screen.ready ? "ПЛК · Нет свежих данных"
                                         : "Нет связи со шлюзом"
                    color: screen.plcOnline ? screen.green : "#ffba88"
                    font.pixelSize: 13
                }
            }
        }

        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 16

            ColumnLayout {
                Layout.preferredWidth: 326
                Layout.minimumWidth: 300
                Layout.fillHeight: true
                spacing: 14

                Card {
                    Layout.fillWidth: true
                    implicitHeight: 258
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 18
                        spacing: 8
                        Heading { text: "Высота вил" }
                        RowLayout {
                            Layout.fillWidth: true
                            spacing: 15
                            ColumnLayout {
                                spacing: 0
                                RowLayout {
                                    spacing: 6
                                    Label {
                                        text: screen.acceptedHeight < 0 ? "—" : screen.acceptedHeight
                                        color: screen.ink
                                        font.pixelSize: 50
                                        font.weight: Font.DemiBold
                                    }
                                    Caption { text: "см"; Layout.alignment: Qt.AlignBottom; Layout.bottomMargin: 9 }
                                }
                                Caption {
                                    text: screen.acceptedHeight >= 0 ? "Принятая цель"
                                          : screen.ready && screen.heightMax < 0 ? "Задание отключено"
                                                                                : "Цель недоступна"
                                }
                            }
                            Item { Layout.fillWidth: true }
                            ColumnLayout {
                                visible: screen.heightMax > 0
                                Layout.preferredWidth: 105
                                spacing: 9
                                Caption {
                                    text: "0–" + screen.heightMax + " см"
                                    Layout.alignment: Qt.AlignRight
                                }
                                Rectangle {
                                    Layout.fillWidth: true
                                    height: 7
                                    radius: 4
                                    color: screen.border
                                    Rectangle {
                                        width: screen.heightMax > 0
                                               ? parent.width * Math.max(0, Math.min(1, screen.acceptedHeight / screen.heightMax))
                                               : 0
                                        height: parent.height
                                        radius: parent.radius
                                        color: screen.accent
                                        Behavior on width { NumberAnimation { duration: 180 } }
                                    }
                                }
                            }
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            spacing: 8
                            TextField {
                                id: heightInput
                                objectName: "heightInput"
                                Accessible.name: "Новая высота вил в сантиметрах"
                                Layout.fillWidth: true
                                text: screen.live ? "" : "35"
                                color: screen.ink
                                selectByMouse: true
                                inputMethodHints: Qt.ImhDigitsOnly
                                enabled: screen.ready && screen.heightMax >= 0
                                placeholderText: screen.live && screen.heightMax < 0 ? "Высота недоступна" : ""
                                validator: IntValidator { bottom: 0; top: Math.max(0, screen.heightMax) }
                                padding: 11
                                background: Rectangle {
                                    color: screen.color
                                    radius: 9
                                    border.color: heightInput.activeFocus ? screen.accent : screen.border
                                }
                                onAccepted: screen.submitHeight()
                            }
                            Action {
                                text: "Задать"
                                objectName: "applyHeight"
                                tint: screen.accent
                                labelColor: "#18100a"
                                enabled: screen.ready && screen.heightMax >= 0 && heightInput.acceptableInput
                                onClicked: screen.submitHeight()
                            }
                        }
                        Action {
                            objectName: "liftRunButton"
                            Layout.fillWidth: true
                            enabled: screen.ready
                            text: !screen.ready ? "Разрешение вил · нет данных"
                                  : screen.liftRun ? "Вилы разрешены · выключить"
                                                   : "Вилы отключены · разрешить"
                            onClicked: {
                                if (screen.live) screen.bridge.setLiftRun(!screen.liftRun)
                                else screen.previewLiftRun = !screen.liftRun
                            }
                        }
                    }
                }

                Card {
                    Layout.fillWidth: true
                    implicitHeight: 170
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 18
                        spacing: 7
                        Heading { text: "Разрешение привода" }
                        RowLayout {
                            Layout.fillWidth: true
                            spacing: 8
                            Repeater {
                                model: ["Левый Run", "Правый Run"]
                                delegate: Button {
                                    id: runTile
                                    required property int index
                                    required property string modelData
                                    readonly property bool activeRun: screen.live
                                        ? screen.ready && (index === 0 ? screen.feedback.leftRun : screen.feedback.rightRun)
                                        : index === 0 ? screen.leftRun : screen.rightRun
                                    objectName: index === 0 ? "leftRunTile" : "rightRunTile"
                                    Accessible.name: modelData + (activeRun ? ", включён" : ", выключен")
                                    Layout.fillWidth: true
                                    Layout.preferredWidth: 1
                                    implicitHeight: 75
                                    enabled: screen.ready && !screen.resetActive
                                    padding: 10
                                    background: Rectangle {
                                        radius: 12
                                        color: runTile.activeRun ? "#20342e" : "#182029"
                                        border.color: runTile.activeFocus || runTile.hovered ? screen.accent
                                                      : runTile.activeRun ? "#3d6658" : screen.border
                                        Behavior on color { ColorAnimation { duration: 140 } }
                                    }
                                    contentItem: ColumnLayout {
                                        spacing: 6
                                        Caption { text: runTile.modelData; color: screen.ink }
                                        RowLayout {
                                            spacing: 5
                                            Rectangle {
                                                width: 7; height: 7; radius: 4
                                                color: runTile.activeRun ? screen.green : screen.muted
                                            }
                                            Caption {
                                                text: !screen.ready ? "Нет данных"
                                                      : runTile.activeRun ? "Включён" : "Выключен"
                                                color: runTile.activeRun ? screen.green : screen.muted
                                            }
                                        }
                                    }
                                    onClicked: {
                                        if (screen.live) screen.bridge.setRun(index, !activeRun)
                                        else if (index === 0) screen.leftRun = !activeRun
                                        else screen.rightRun = !activeRun
                                    }
                                }
                            }
                        }
                    }
                }

                Card {
                    Layout.fillWidth: true
                    implicitHeight: 140
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 18
                        spacing: 7
                        Heading { text: "Сброс ошибки" }
                        Caption { text: (screen.live ? screen.ready && screen.feedback.resetting : screen.resetting)
                                              ? "Reset подан" : "Подача Reset выключает оба Run" }
                        RowLayout {
                            Action {
                                text: "Подать Reset"
                                objectName: "assertReset"
                                tint: "#532e35"
                                labelColor: "#ffdbe1"
                                enabled: screen.ready && !(screen.live ? screen.feedback.resetting : screen.resetting)
                                onClicked: {
                                    if (screen.live) screen.bridge.assertReset()
                                    else {
                                        screen.leftRun = false
                                        screen.rightRun = false
                                        screen.resetting = true
                                    }
                                }
                            }
                            Action {
                                text: "Снять Reset"
                                objectName: "clearReset"
                                enabled: screen.ready && (screen.live ? screen.feedback.resetting : screen.resetting)
                                onClicked: {
                                    if (screen.live) screen.bridge.clearReset()
                                    else screen.resetting = false
                                }
                            }
                        }
                    }
                }
                Item { Layout.fillHeight: true }
            }

            Card {
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.minimumWidth: 285
                color: "#141b23"
                clip: true
                ColumnLayout {
                    anchors.fill: parent
                    anchors.margins: 18
                    Heading { text: "Штабеллер" }
                    Canvas {
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        onWidthChanged: requestPaint()
                        onHeightChanged: requestPaint()
                        onPaint: {
                            const c = getContext("2d")
                            c.reset()
                            const scale = Math.min(width / 300, height / 420)
                            c.translate((width - 300 * scale) / 2, (height - 420 * scale) / 2)
                            c.scale(scale, scale)
                            function line(points, color, weight) {
                                c.beginPath()
                                c.moveTo(points[0], points[1])
                                for (let i = 2; i < points.length; i += 2)
                                    c.lineTo(points[i], points[i + 1])
                                c.strokeStyle = color
                                c.lineWidth = weight
                                c.stroke()
                            }
                            function shape(points, color) {
                                c.beginPath()
                                c.moveTo(points[0], points[1])
                                for (let i = 2; i < points.length; i += 2)
                                    c.lineTo(points[i], points[i + 1])
                                c.closePath()
                                c.fillStyle = color
                                c.fill()
                            }
                            for (let x = 10; x < 300; x += 20) line([x, 12, x, 402], "#1d2732", 1)
                            for (let y = 12; y < 407; y += 20) line([10, y, 290, y], "#1d2732", 1)
                            line([38, 383, 260, 383], "#3b4a58", 2)
                            for (const x of [137, 232]) {
                                c.beginPath()
                                c.arc(x, 351, 17, 0, Math.PI * 2)
                                c.fillStyle = "#0e1218"
                                c.fill()
                                c.beginPath()
                                c.arc(x, 351, 8, 0, Math.PI * 2)
                                c.fillStyle = "#87929d"
                                c.fill()
                            }
                            shape([125,332,236,338,246,355,125,351], "#b75124")
                            line([133,52,133,343,236,347,236,77,133,52], "#d9642a", 14)
                            line([137,57,137,337], "#ffad75", 3)
                            line([232,81,232,339], "#ffad75", 3)
                            line([182,64,182,339], "#8494a2", 4)
                            shape([134,215,164,221,174,234,216,243,235,236,236,281,134,258],
                                  "#d9652b")
                            shape([176,238,197,243,186,255], "#141b23")
                            for (const fork of [[150,250], [204,264], [150,340], [204,349]]) {
                                const x = fork[0], y = fork[1]
                                shape([x,y,x+16,y+5,x-68,y+43,x-87,y+37], "#ff944e")
                                line([x-87,y+38,x-68,y+44], "#c66b3e", 4)
                            }
                        }
                    }
                }
            }

            ColumnLayout {
                Layout.preferredWidth: 248
                Layout.minimumWidth: 233
                Layout.fillHeight: true
                spacing: 14

                Card {
                    Layout.fillWidth: true
                    implicitHeight: 228
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 18
                        spacing: 12
                        Heading { text: "Диагностика" }
                        Repeater {
                            model: ["Двигатель", "Аварийная цепь", "Датчики", "Базирование"]
                            delegate: RowLayout {
                                required property int index
                                required property string modelData
                                readonly property bool valid: !screen.live || (screen.ready && screen.feedback.faultsValid)
                                readonly property bool fault: screen.live && valid && screen.feedback.faults[index]
                                readonly property color stateColor: !valid ? screen.muted : fault ? "#ff8e9b" : screen.green
                                Layout.fillWidth: true
                                Caption { text: modelData; color: screen.ink }
                                Item { Layout.fillWidth: true }
                                Rectangle { width: 7; height: 7; radius: 4; color: parent.stateColor }
                                Caption {
                                    text: !parent.valid ? "—" : parent.fault ? "Ошибка" : "В норме"
                                    color: parent.stateColor
                                }
                            }
                        }
                    }
                }
                Card {
                    Layout.fillWidth: true
                    implicitHeight: 171
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 18
                        spacing: 7
                        Heading { text: "Колёса" }
                        Caption { text: "Обратная связь · WORD" }
                        RowLayout {
                            Layout.fillWidth: true
                            Repeater {
                                model: ["0x0015", "0x0016"]
                                delegate: ColumnLayout {
                                    required property int index
                                    required property string modelData
                                    Layout.fillWidth: true
                                    Label {
                                        text: !screen.live ? "0"
                                              : screen.ready && screen.feedback.wheelsValid
                                                ? screen.feedback.wheelWords[index] : "—"
                                        font.pixelSize: 28
                                        color: screen.ink
                                    }
                                    Caption { text: modelData }
                                }
                            }
                        }

                    }
                }
                Card {
                    Layout.fillWidth: true
                    implicitHeight: 116
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 16
                        spacing: 6
                        Heading { text: "Лимит скорости" }
                        RowLayout {
                            Layout.fillWidth: true
                            Label {
                                objectName: "speedLimitPercent"
                                text: !screen.live ? "0%" : screen.ready
                                      ? screen.feedback.rpmPercent + "%" : "—"
                                color: screen.ink
                                font.pixelSize: 24
                            }
                            Item { Layout.fillWidth: true }
                            Caption {
                                objectName: "speedLimitRpm"
                                text: !screen.live ? "0 об/мин" : screen.ready
                                      ? screen.feedback.rpmLimit + " об/мин" : "Нет данных"
                            }
                        }
                        Rectangle {
                            Layout.fillWidth: true
                            implicitHeight: 7
                            radius: 4
                            color: screen.border
                            Rectangle {
                                width: parent.width * (screen.live && screen.ready
                                       ? Math.max(0, Math.min(1, screen.feedback.rpmPercent / 100)) : 0)
                                height: parent.height
                                radius: parent.radius
                                color: screen.accent
                            }
                        }
                    }
                }
                Item { Layout.fillHeight: true }
            }
        }

        Caption {
            visible: screen.live && screen.bridge.status.length > 0
            Layout.fillWidth: true
            text: screen.live ? screen.bridge.status : ""
        }
    }
}
