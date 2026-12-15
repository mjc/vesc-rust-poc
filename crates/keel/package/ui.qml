import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
import Vedder.vesc.vescinterface 1.0

Rectangle {
    id: root
    anchors.fill: parent
    property string tabTitle: "Keel"
    readonly property var commands: VescIf.commands()
    property bool connected: VescIf.isPortConnected()
    property bool live: false
    property bool pending: false
    property int pendingTargetMode: -1
    property int pendingReplies: 0
    property double diagTick: 0
    property int diagMode: -1
    property int mode: 0
    property int stage: 0
    property double tick: 0
    property double sampleTick: 0
    readonly property double sampleAgeTicks: (tick - sampleTick) >>> 0
    property double count: 0
    property var values: []
    property string notice: ""
    property var rideValues: []
    property int pollCount: 0
    readonly property color ink: "#f1f5ed"
    readonly property color mint: "#7be5bf"
    readonly property color amber: "#ffd08a"
    readonly property bool disarmed: live && !pending && mode === 0
    readonly property bool selectable: disarmed && sampleAgeTicks <= 30 && values.length >= 2 &&
        values[0] <= 0.6 && values[1] <= 0.6 && Math.abs(values[3]) <= 70
    readonly property var states: ["Disarmed","Waiting for level and clear pads","Ready for both pads",
        "Checking contact","Balancing","Timing fault","Check sensors","Electrical or motion limit",
        "Footpad released","Tilt limit","Speed limit","Output fault","Session ended","Braking after dismount"]
    color: "#0b1d23"

    function clear() {
        live = false
        pending = false
        values = []
        tick = 0
        sampleTick = 0
        count = 0
        notice = ""
        rideValues = []
        diagMode = -1
        diagTick = 0
        pendingTargetMode = -1
        expiry.stop()
    }
    function send(op) {
        if (!connected || ((op === 4 || op === 9) && !selectable))
            return
        var data = new Uint8Array((op === 4 || op === 9) ? 10 : 6)
        data.set([75,69,69,76,2,op])
        if (data.length === 10)
            new DataView(data.buffer).setUint32(6, tick, true)
        if (op !== 0 && op !== 12) {
            pending = true
            pendingTargetMode = op === 3 ? 0 : op === 4 ? 1 : 2
            pendingReplies = 0
            notice = "Waiting for the board…"
        }
        commands.sendCustomAppData(data.buffer)
    }
    function receive(data) {
        if (!connected || data.byteLength !== 64)
            return
        var v = new DataView(data)
        if (v.getUint32(0) === 0x4b45454c && v.getUint8(4) === 2 && v.getUint8(5) === 12) {
            var dm = v.getUint8(6), dt = v.getUint32(8,true), margin = v.getFloat32(28,true)
            if (dm > 2 || dm !== root.mode || !isFinite(margin) || margin < 0 || margin > 1 ||
                (diagMode === dm && diagTick !== 0 && (((dt-diagTick)>>>0) >= 0x80000000))) return
            var d=[]
            for (var j=12;j<48;j+=4) { var n=v.getFloat32(j,true); if (!isFinite(n)) return; d.push(n) }
            rideValues=d
            diagMode=dm; diagTick=dt; diagExpiry.restart()
            return
        }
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
        if (samples === 0 || (live && samples === count && !pending))
            return
        var replyMode = v.getUint8(6), accepted = v.getUint8(5) !== 0
        if (pending) {
            pendingReplies++
            if (!accepted) notice = "Board declined the change. Check both pads, motion and limits."
            else if (replyMode === pendingTargetMode) notice = ""
            else if (pendingReplies < 5) { tick=v.getUint32(8,true); return }
            else notice = "No confirmation received. Check board readiness."
        }
        if (replyMode !== mode) { rideValues=[]; diagMode=-1; diagExpiry.stop() }
        tick = next
        sampleTick = v.getUint32(60,true)
        count = samples
        mode = v.getUint8(6)
        stage = v.getUint8(7)
        // Display roll beside pitch. Omit the solver preview from the command readout.
        values = [readings[0], readings[1], readings[2], readings[8],
                  readings[3], readings[4], readings[5], readings[6]]
        if (pending && (!accepted || replyMode === pendingTargetMode || pendingReplies >= 5)) {
            pending = false; pendingTargetMode = -1
        }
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
        onTriggered: { root.pollCount++; root.send(root.pollCount % 5 === 0 && root.mode === 2 ? 12 : 0) }
    }
    Timer { id: expiry; interval: 900; onTriggered: root.clear() }
    Timer { id: diagExpiry; interval: 1800; onTriggered: { root.rideValues=[]; root.diagMode=-1 } }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 16
        spacing: 12
        Text { text: root.mode === 1 ? "Keel Balance  ·  ±7 A" : root.mode === 2 ? "Keel Balance  ·  Ride" : "Keel Balance"; font.pixelSize: 24; font.bold: true; color: root.ink }
        Text {
            Layout.fillWidth: true
            text: !root.live ? "Board status unknown" : root.pending ? root.notice :
                (root.mode === 0 ? "Disarmed" : root.mode === 1 ? "Handtest  ·  ±7 A" : "Ride  ·  Rolling") +
                "  ·  " + root.states[root.stage]
            color: root.disarmed && root.stage === 0 ? root.mint : root.amber
            font.pixelSize: 19; font.bold: true; wrapMode: Text.Wrap
        }
        RowLayout {
        visible: root.disarmed
        Layout.fillWidth: true
        spacing: 8
        Button {
            objectName: "handtest"
            visible: root.disarmed
            enabled: root.selectable
            Layout.fillWidth: true
            Layout.preferredHeight: 54
            text: "Arm handtest  ·  ±7 A"
            contentItem: Text {
                text: parent.text; color: root.color; font.bold: true; font.pixelSize: 18
                horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter
            }
            background: Rectangle {
                color: !parent.enabled ? "#879da0" : parent.down ? "#46c39c" : root.mint
                radius: 8
            }
            onClicked: root.send(4)
        }
        Button {
            objectName: "ride"
            visible: root.disarmed
            enabled: root.selectable
            Layout.fillWidth: true
            Layout.preferredHeight: 54
            text: "Arm Ride  ·  rolling mount"
            contentItem: Text {
                text: parent.text; color: root.color; font.bold: true; font.pixelSize: 18
                horizontalAlignment: Text.AlignHCenter; verticalAlignment: Text.AlignVCenter
            }
            background: Rectangle {
                color: !parent.enabled ? "#879da0" : parent.down ? "#d49a50" : root.amber
                radius: 8
            }
            onClicked: root.send(9)
        }
        }
        Button {
            objectName: "stop"
            visible: !root.disarmed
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
            objectName: "telemetry"
            Layout.fillWidth: true
            Layout.fillHeight: true
            clip: true
            contentWidth: width
            contentHeight: body.implicitHeight
            boundsBehavior: Flickable.StopAtBounds
            ColumnLayout {
                id: body
                width: parent.width
                spacing: 12
                Text {
                    Layout.fillWidth: true
                    text: root.mode === 2 ? "Ride mode: rolling mount, carve, dismount, pushback + haptic warnings." : root.mode === 0 ? "Handtest (Ride controller capped at ±7 A) or Ride (rolling mount, carve, dismount)." : "Handtest is the Ride controller capped at ±7 A."
                    color: root.amber; font.pixelSize: 15; wrapMode: Text.Wrap
                }
                Text {
                    Layout.fillWidth: true
                    text: root.notice || (!root.disarmed ? "Closing this panel does not disarm the board." :
                        root.sampleAgeTicks > 30 ? "Waiting for a fresh sample (3 ms limit)." : root.values.length < 2 ? "Waiting for pad voltage readings." : root.values[0] > 0.6 || root.values[1] > 0.6 ? "Clear both pads (each must be at or below 0.6 V)." : Math.abs(root.values[3]) > 70 ? "Wheel moving: |ERPM| must be at or below 70." : "Both pads clear; board is ready to select a mode.")
                    color: root.ink; font.pixelSize: 15; wrapMode: Text.Wrap
                }
                Repeater {
                    model: ["ADC 1", "ADC 2", "Pitch", "Roll", "Wheel", "Measured Iq", "Command", "Battery"]
                    RowLayout {
                        Layout.fillWidth: true
                        Text { text: modelData; color: root.ink; font.pixelSize: 16; Layout.fillWidth: true }
                        Text {
                            objectName: modelData.toLowerCase()
                            text: root.live && index === 6 && root.stage === 13 ? "Brake 6 A" :
                                root.live ? root.values[index].toFixed(index === 4 ? 0 : 2) +
                                [" V"," V","°","°"," ERPM"," A"," A"," V"][index] : "—"
                            color: index < 2 && root.live && root.values[index] >= 1.5 ? root.mint : root.ink
                            font.pixelSize: 16; font.bold: true
                        }
                    }
                }
                Text {
                    objectName: "rideDiagnostics"
                    Layout.fillWidth: true
                    visible: root.mode === 2 && root.rideValues.length === 9
                    text: root.rideValues.length === 9 ? "Equilibrium " + root.rideValues[1].toFixed(1) + " A  ·  Pushback " + root.rideValues[3].toFixed(1) + "°  ·  Margin " + (root.rideValues[4]*100).toFixed(0) + "%" + (root.rideValues[4] <= 0.0 ? "  ·  WARNING" : "") : ""
                    color: root.rideValues.length === 9 && (root.rideValues[4] <= 0.05 || Math.abs(root.rideValues[3]) >= 0.2) ? root.amber : root.ink
                    font.pixelSize: 15; wrapMode: Text.Wrap
                }
                Text {
                    Layout.fillWidth: true
                    text: root.live ? "Sample at " + (root.sampleTick / 10000).toFixed(4) +
                        " s on board clock  ·  " + (root.sampleAgeTicks / 10).toFixed(1) + " ms before reply" : ""
                    color: root.sampleAgeTicks <= 30 ? root.ink : root.amber
                    font.pixelSize: 13; wrapMode: Text.Wrap
                }
            }
        }
    }
}
