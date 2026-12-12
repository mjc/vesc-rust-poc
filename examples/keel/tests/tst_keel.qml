import QtQuick 2.15
import QtTest 1.2
import Vedder.vesc.vescinterface 1.0

TestCase {
    name: "Keel"
    when: windowShown
    width: 360
    height: 780
    visible: true
    property var panel
    property int tick: 0

    function init() {
        VescIf.portConnected = true
        VescIf.writes = []
        VescIf.polls = 0
        var component = Qt.createComponent("../package/ui.qml")
        compare(component.status, Component.Ready, component.errorString())
        panel = createTemporaryObject(component, this, {width: width, height: height})
        verify(panel !== null)
    }

    function packet(kind, calibrated) {
        var data = new Uint8Array(44)
        data.set([75,69,69,76,1,kind,calibrated ? 2 : 1,0])
        if (calibrated)
            data.set([150,0,10,0,44,1,241,255],8)
        var view = new DataView(data.buffer)
        view.setUint32(16, ++tick, true)
        view.setFloat32(24, 2.5, true)
        if (calibrated) {
            view.setFloat32(36, 5.0, true)
            view.setFloat32(40, 1.5, true)
        }
        return data.buffer
    }

    function test_live_timeout_and_reconnect() {
        tryVerify(function() { return VescIf.polls > 0 })
        var wrong = new Uint8Array(packet(128,false))
        wrong[4] = 2
        VescIf.customAppDataReceived(wrong.buffer)
        verify(!panel.live)
        VescIf.customAppDataReceived(packet(128,true))
        verify(panel.live)
        compare(panel.readings[4], 5)
        compare(findChild(panel,"field3").text, "-1.5")
        tryCompare(panel, "live", false, 2500)
        compare(panel.readings.length, 0)
        VescIf.customAppDataReceived(packet(128,false))
        verify(panel.live)
        compare(findChild(panel,"field0").text, "")
        VescIf.portConnected = false
        verify(!panel.live)
        compare(VescIf.writes.length, 0)
    }

    function test_stale_frames_and_firmware_fault() {
        var valid = packet(128,true)
        var view = new DataView(valid)
        view.setUint32(16, 0xffffffff, true)
        VescIf.customAppDataReceived(valid)
        verify(panel.live)
        var fault = packet(128,false)
        new Uint8Array(fault).set([3,12], 6)
        VescIf.customAppDataReceived(fault)
        compare(panel.status, "Firmware fault 12")
        compare(panel.readings.length, 0)
        VescIf.customAppDataReceived(valid)
        compare(panel.readings.length, 0)
        var invalid = packet(128,true)
        new DataView(invalid).setFloat32(24, NaN, true)
        VescIf.customAppDataReceived(invalid)
        compare(panel.readings.length, 0)
        VescIf.customAppDataReceived(packet(128,true))
        compare(panel.readings.length, 6)
    }

    function test_invalid_draft_and_missing_ack() {
        VescIf.customAppDataReceived(packet(128,true))
        var apply = findChild(panel, "apply")
        var field = findChild(panel, "field3")
        for (var value of ["", "31", "-30.1", "1.55", "1e1"]) {
            field.text = value
            field.textEdited()
            verify(!apply.enabled)
        }
        field.text = "0"
        field.textEdited()
        verify(apply.enabled)
        apply.clicked()
        verify(panel.pending)
        VescIf.customAppDataReceived(packet(128,true))
        verify(panel.pending)
        tryCompare(panel, "live", false, 2500)
        verify(!panel.pending)
        verify(!apply.enabled)
        compare(VescIf.writes.length, 1)
    }

    function test_apply_requires_valid_draft_and_ack() {
        var apply = findChild(panel, "apply")
        verify(!apply.enabled)
        VescIf.customAppDataReceived(packet(128,false))
        var values = ["150","10","300","-1.5"]
        for (var i = 0; i < values.length; ++i) {
            var field = findChild(panel, "field" + i)
            field.text = values[i]
            field.textEdited()
        }
        VescIf.customAppDataReceived(packet(128,false))
        compare(findChild(panel, "field0").text, "150")
        verify(apply.enabled)
        apply.clicked()
        compare(VescIf.writes[0], [75,69,69,76,1,1,150,0,10,0,44,1,241,255])
        verify(!apply.enabled)
        VescIf.customAppDataReceived(packet(130,false))
        verify(apply.enabled)
        apply.clicked()
        VescIf.customAppDataReceived(packet(129,true))
        verify(!panel.pending)
        verify(!panel.dirty)
        compare(panel.readings[5], 1.5)
        compare(VescIf.writes.length, 2)
    }
}
