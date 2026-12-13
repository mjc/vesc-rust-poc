import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import Vedder.vesc.vescinterface 1.0

Rectangle {
    id: root
    property string tabTitle: "Keel Balance"
    readonly property var commands: VescIf.commands()
    property bool connected: VescIf.isPortConnected()
    property bool live: false
    property bool pending: false
    property int mode: 0
    property int stage: 0
    property double tick: 0
    property double sampleUs: 0
    readonly property double sampleAgeUs: (tick - sampleUs) >>> 0
    property double count: 0
    property var values: []
    property string notice: ""
    readonly property color ink: "#f1f5ed"
    readonly property color mint: "#7be5bf"
    readonly property color amber: "#ffd08a"
    readonly property bool selectable: live && !pending && mode === 0 && sampleAgeUs <= 3000 &&
        values[0] <= 0.6 && values[1] <= 0.6
    readonly property var states: ["Disarmed","Waiting for level and clear pads","Ready for both pads",
        "Checking contact","Balancing","Timing fault","Check sensors","Electrical or motion limit",
        "Footpad released","Tilt limit","Speed limit","Output fault","Session ended"]
    color: "#0b1d23"

    function clear() {
        live = false
        pending = false
        values = []
        tick = 0
        sampleUs = 0
        count = 0
        notice = ""
        expiry.stop()
    }
    function send(op) {
        if (!connected || ((op === 1 || op === 2) && !selectable))
            return
        var data = new Uint8Array(op === 1 || op === 2 ? 10 : 6)
        data.set([75,69,69,76,2,op])
        if (data.length === 10)
            new DataView(data.buffer).setUint32(6, tick, true)
        if (op !== 0) {
            pending = true
            notice = "Waiting for the board…"
        }
        commands.sendCustomAppData(data.buffer)
    }
    function receive(data) {
        if (!connected || data.byteLength !== 64)
            return
        var v = new DataView(data)
        if (v.getUint32(0) !== 0x4b45454c || v.getUint8(4) !== 2 ||
            v.getUint8(5) > 1 || v.getUint8(6) > 2 || v.getUint8(7) >= states.length)
            return
        var next = v.getUint32(8,true)
        if (live && ((next - tick) >>> 0) >= 0x80000000)
            return
        var readings = []
        for (var i=24; i<60; i+=4) {
            var value = v.getFloat32(i,true)
            if (!isFinite(value))
                return
            readings.push(value)
        }
        var samples = v.getUint32(12,true)
        if (samples === 0 || (live && samples === count))
            return
        tick = next
        sampleUs = v.getUint32(60,true)
        count = samples
        mode = v.getUint8(6)
        stage = v.getUint8(7)
        // Display roll beside pitch. Omit the solver preview from the command readout.
        values = [readings[0], readings[1], readings[2], readings[8],
                  readings[3], readings[4], readings[5], readings[6]]
        if (pending)
            notice = v.getUint8(5) ? "" : "Board declined the change. Check both pads, motion and limits."
        pending = false
        live = true
        expiry.restart()
    }

    Connections {
        target: root.commands
        function onCustomAppDataReceived(data) { root.receive(data) }
    }
    Connections {
        target: VescIf
        function onPortConnectedChanged() {
            root.connected = VescIf.isPortConnected()
            root.clear()
        }
    }
    Timer {
        interval: 200
        repeat: true
        triggeredOnStart: true
        running: root.connected && root.visible
        onTriggered: root.send(0)
    }
    Timer { id: expiry; interval: 900; onTriggered: root.clear() }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 16
        spacing: 12
        Text { text: "Keel Balance"; font.pixelSize: 26; font.bold: true; color: root.ink }
        Text {
            Layout.fillWidth: true
            text: !root.live ? "Board status unknown" :
                (root.mode === 1 ? "Handtest  ·  " : root.mode === 2 ? "Balance  ·  " : "") + root.states[root.stage]
            color: root.live && root.mode === 0 && root.stage === 0 ? root.mint : root.amber
            font.pixelSize: 19; font.bold: true; wrapMode: Text.Wrap
        }
        Button {
            objectName: "stop"
            Layout.fillWidth: true
            Layout.preferredHeight: 54
            text: "Disarm"
            enabled: root.connected
            contentItem: Text {
                text: parent.text; color: "#ffffff"; font.bold: true; font.pixelSize: 18
                horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter
            }
            background: Rectangle { color: parent.down ? "#832a2b" : "#b53838"; radius: 8 }
            onClicked: root.send(3)
        }
        Flickable {
            Layout.fillWidth: true
            Layout.fillHeight: true
            clip: true
            contentHeight: body.implicitHeight
            boundsBehavior: Flickable.StopAtBounds
            ColumnLayout {
                id: body
                width: parent.width
                spacing: 12
                Text {
                    Layout.fillWidth: true
                    text: "Bench only. Do not ride. Both footpad zones must engage together. Releasing either zone stops output. Each session ends after 30 seconds."
                    color: root.amber; font.pixelSize: 15; wrapMode: Text.Wrap
                }
                Repeater {
                    model: ["ADC 1", "ADC 2", "Pitch", "Roll", "Wheel", "Measured Iq", "Command", "Battery"]
                    RowLayout {
                        Layout.fillWidth: true
                        Text { text: modelData; color: root.ink; font.pixelSize: 16; Layout.fillWidth: true }
                        Text {
                            objectName: modelData.toLowerCase()
                            text: root.live ? root.values[index].toFixed(index === 4 ? 0 : 2) +
                                [" V"," V","°","°"," ERPM"," A"," A"," V"][index] : "—"
                            color: index < 2 && root.live && root.values[index] >= 1.5 ? root.mint : root.ink
                            font.pixelSize: 16; font.bold: true
                        }
                    }
                }
                Text {
                    Layout.fillWidth: true
                    text: root.live ? "Sample at " + (root.sampleUs / 1000000).toFixed(4) +
                        " s on board clock  ·  " + (root.sampleAgeUs / 1000).toFixed(1) + " ms before reply" : ""
                    color: root.sampleAgeUs <= 3000 ? root.ink : root.amber
                    font.pixelSize: 13; wrapMode: Text.Wrap
                }
                Button {
                    objectName: "handtest"; text: "Select handtest  ·  2 A"
                    Layout.fillWidth: true; Layout.preferredHeight: 48
                    enabled: root.selectable
                    onClicked: root.send(1)
                }
                Button {
                    objectName: "balance"; text: "Select bench balance  ·  6 A"
                    Layout.fillWidth: true; Layout.preferredHeight: 48
                    enabled: root.selectable
                    onClicked: root.send(2)
                }
                Text {
                    Layout.fillWidth: true
                    text: root.notice || "Select a mode with the pads clear. Closing this panel does not disarm the board."
                    color: root.ink; font.pixelSize: 15; wrapMode: Text.Wrap
                }
            }
        }
    }
}
