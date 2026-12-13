import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import Vedder.vesc.vescinterface 1.0

Rectangle {
    id: root
    property string tabTitle: "Keel"
    readonly property var commands: VescIf.commands()
    property bool connected: VescIf.isPortConnected()
    property bool live: false
    property bool dirty: false
    property bool pending: false
    property var readings: []
    property var applied: []
    property double lastTick: -1
    property string status: "Looking for Keel"
    property string notice: ""
    readonly property color ink: "#f1f5ed"
    readonly property color muted: "#afc4c3"
    readonly property color mint: "#7be5bf"
    readonly property color amber: "#ffd08a"
    readonly property var fields: [
        ["Loaded radius", "mm", 30, 500],
        ["Motor pole pairs", "pairs", 1, 128],
        ["Torque constant", "mN·m/A", 1, 5000],
        ["Level deck pitch", "°", -30, 30]
    ]
    color: "#0b1d23"

    function disconnectPanel(message) {
        watchdog.stop()
        live = false
        pending = false
        dirty = false
        lastTick = -1
        readings = []
        applied = []
        status = message
        notice = ""
        resetFields()
    }

    function resetFields() {
        for (var i = 0; i < inputs.count; ++i)
            inputs.itemAt(i).value = applied.length ? String(applied[i] / (i === 3 ? 10 : 1)) : ""
        dirty = false
    }

    function draft() {
        var values = []
        for (var i = 0; i < fields.length; ++i) {
            var row = inputs.itemAt(i)
            if (!row || !(i === 3 ? /^-?\d+(\.\d)?$/ : /^\d+$/).test(row.value))
                return []
            var number = Number(row.value)
            if (number < fields[i][2] || number > fields[i][3])
                return []
            values.push(Math.round(number * (i === 3 ? 10 : 1)))
        }
        return values
    }

    function send(write) {
        if (!connected || pending || (write && (!live || !dirty)))
            return
        var bytes = new Uint8Array(write ? 14 : 6)
        bytes.set([75, 69, 69, 76, 1, write ? 1 : 0])
        if (write) {
            var values = draft()
            if (!values.length)
                return
            var view = new DataView(bytes.buffer)
            for (var i = 0; i < 3; ++i)
                view.setUint16(6 + 2 * i, values[i], true)
            view.setInt16(12, values[3], true)
            pending = true
            notice = "Waiting for confirmation…"
        }
        commands.sendCustomAppData(bytes.buffer)
    }

    function receive(data) {
        if (!connected || data.byteLength !== 44)
            return
        var view = new DataView(data)
        if (view.getUint32(0) !== 0x4b45454c || view.getUint8(4) !== 1)
            return
        var kind = view.getUint8(5)
        var state = view.getUint8(6)
        if (state > 4 || (kind !== 128 && kind !== 129 && kind !== 130))
            return
        if (pending ? kind === 128 : kind !== 128)
            return
        var tick = view.getUint32(16, true)
        if (live && kind === 128 && ((tick - lastTick) >>> 0) >= 0x80000000)
            return
        if (live && kind === 128 && tick === lastTick)
            return
        var values = []
        var count = state === 2 ? 6 : state === 1 ? 3 : 0
        for (var i = 0; i < count; ++i) {
            var value = view.getFloat32(20 + 4 * i, true)
            if (!isFinite(value))
                return
            values.push(value)
        }
        var settings = [view.getUint16(8,true), view.getUint16(10,true),
                        view.getUint16(12,true), view.getInt16(14,true)]
        var configured = settings[0] !== 0
        if ((state === 2 && !configured) || (state === 1 && configured))
            return
        if (configured) {
            for (var j = 0; j < fields.length; ++j) {
                var setting = settings[j] / (j === 3 ? 10 : 1)
                if (setting < fields[j][2] || setting > fields[j][3])
                    return
            }
        }
        live = true
        lastTick = tick
        watchdog.restart()
        readings = values
        status = ["Waiting for IMU", "Raw readings", "Calibrated",
                  "Firmware fault " + (view.getUint8(7) || "unknown"), "Sample unavailable"][state]
        applied = configured ? settings : []
        if (pending) {
            pending = false
            if (kind === 129 && settings.join() === draft().join()) {
                dirty = false
                notice = "Applied for this session"
            } else {
                notice = "Keel did not confirm these settings."
            }
        }
        if (!dirty)
            resetFields()
    }

    Connections {
        target: root.commands
        function onCustomAppDataReceived(data) { root.receive(data) }
    }
    Connections {
        target: VescIf
        function onPortConnectedChanged() {
            root.connected = VescIf.isPortConnected()
            root.disconnectPanel(root.connected ? "Looking for Keel" : "Disconnected")
        }
    }
    Timer {
        interval: 250
        repeat: true
        triggeredOnStart: true
        running: root.connected && root.visible
        onTriggered: root.send(false)
    }
    Timer {
        id: watchdog
        interval: 1500
        onTriggered: root.disconnectPanel("No recent data")
    }

    Flickable {
        anchors.fill: parent
        contentHeight: body.height + 40
        boundsBehavior: Flickable.StopAtBounds
        clip: true
        ScrollBar.vertical: ScrollBar {}
        ColumnLayout {
            id: body
            y: 20
            anchors.horizontalCenter: parent.horizontalCenter
            width: Math.min(parent.width - 32, 580)
            spacing: 12
            RowLayout {
                Layout.fillWidth: true
                Text { text: "Keel"; color: root.ink; font.pixelSize: 30; font.bold: true }
                Item { Layout.fillWidth: true }
                Text {
                    text: root.connected ? root.status : "Disconnected"
                    color: root.readings.length ? root.mint : root.amber
                    font.pixelSize: 14
                    wrapMode: Text.Wrap
                    Layout.maximumWidth: body.width * 0.65
                }
            }
            Text {
                text: "Bench diagnostics only. No balance control."
                color: root.amber
                font.pixelSize: 14
                wrapMode: Text.Wrap
                Layout.fillWidth: true
            }
            GridLayout {
                columns: body.width >= 420 ? 3 : 2
                columnSpacing: 6
                rowSpacing: 6
                Layout.fillWidth: true
                Repeater {
                    model: [["Electrical speed","rpm",0], ["Iq","A",2], ["IMU pitch","°",1],
                            ["Wheel speed","m/s",2], ["Rim force","N",1], ["Deck pitch","°",1]]
                    Rectangle {
                        Layout.fillWidth: true
                        Layout.preferredWidth: 1
                        implicitHeight: 72
                        color: "#163039"
                        radius: 8
                        Column {
                            anchors.verticalCenter: parent.verticalCenter
                            x: 12
                            width: parent.width - 24
                            spacing: 4
                            Text { text: modelData[0]; color: root.muted; font.pixelSize: 13 }
                            Text {
                                width: parent.width
                                text: (index < root.readings.length ? root.readings[index].toFixed(modelData[2]) : "—") + " " + modelData[1]
                                color: index < 3 ? root.ink : root.mint
                                font.pixelSize: 20
                                minimumPixelSize: 12
                                fontSizeMode: Text.HorizontalFit
                            }
                        }
                    }
                }
            }
            Text {
                Layout.topMargin: 6
                text: "Board calibration"
                font.bold: true
                font.pixelSize: 20
                color: root.ink
            }
            Text {
                Layout.fillWidth: true
                text: "Use the torque constant per amp of Iq. Settings clear when Keel unloads."
                color: root.muted
                font.pixelSize: 14
                wrapMode: Text.Wrap
            }
            Repeater {
                id: inputs
                model: root.fields
                RowLayout {
                    property alias value: editor.text
                    Layout.fillWidth: true
                    Text {
                        text: modelData[0] + " (" + modelData[1] + ")"
                        color: root.ink
                        font.pixelSize: 14
                        Layout.fillWidth: true
                        wrapMode: Text.Wrap
                    }
                    TextField {
                        id: editor
                        objectName: "field" + index
                        enabled: root.live && !root.pending
                        Layout.preferredWidth: 108
                        implicitHeight: 42
                        horizontalAlignment: TextInput.AlignRight
                        placeholderText: modelData[2] + "…" + modelData[3]
                        placeholderTextColor: root.muted
                        color: root.ink
                        font.pixelSize: 15
                        maximumLength: 6
                        inputMethodHints: index === 3 ? Qt.ImhFormattedNumbersOnly : Qt.ImhDigitsOnly
                        onTextEdited: { root.dirty = true; root.notice = "" }
                        background: Rectangle {
                            color: "#163039"
                            radius: 6
                            border.color: editor.activeFocus ? root.mint : "#3c565e"
                        }
                    }
                }
            }
            RowLayout {
                Layout.fillWidth: true
                Button {
                    objectName: "apply"
                    enabled: root.live && root.dirty && !root.pending && root.draft().length === 4
                    Layout.fillWidth: true
                    implicitHeight: 46
                    onClicked: root.send(true)
                    contentItem: Text {
                        text: "Apply for session"
                        color: parent.enabled ? "#0b1d23" : root.muted
                        horizontalAlignment: Text.AlignHCenter
                        verticalAlignment: Text.AlignVCenter
                        font.bold: true
                        font.pixelSize: 15
                    }
                    background: Rectangle { radius: 8; color: parent.enabled ? (parent.down ? "#62bf9d" : root.mint) : "#203c44" }
                }
                Button {
                    enabled: root.dirty && !root.pending
                    text: "Discard"
                    flat: true
                    palette.buttonText: root.ink
                    onClicked: { root.resetFields(); root.notice = "" }
                }
            }
            Text {
                Layout.fillWidth: true
                color: root.muted
                font.pixelSize: 14
                wrapMode: Text.Wrap
                text: root.dirty && !root.draft().length ? "Enter all four values in range. Pitch accepts one decimal place." : root.notice
            }
        }
    }
}
