import QtQuick 2.15
import QtTest 1.2
import Vedder.vesc.vescinterface 1.0

TestCase {
    name: "Balance"
    when: windowShown
    width: 360
    height: 740
    visible: true
    property var panel

    function init() {
        VescIf.portConnected = true
        VescIf.writes = []
        var component = Qt.createComponent("../package/ui.qml")
        compare(component.status, Component.Ready, component.errorString())
        panel = createTemporaryObject(component, this, {width: width, height: height})
        verify(panel !== null)
    }

    function respond(mode, stage, tick, age = 500) {
        var data = new Uint8Array(64)
        data.set([75,69,69,76,2,1,mode,stage])
        var v = new DataView(data.buffer)
        v.setUint32(8,tick,true)
        v.setUint32(12,tick,true)
        v.setFloat32(32,0.5,true)
        v.setFloat32(48,59.8,true)
        v.setFloat32(56,-1.25,true)
        v.setUint32(60,(tick-age)>>>0,true)
        VescIf.customAppDataReceived(data.buffer)
        return data.buffer
    }

    function test_paired_angles_and_age() {
        var reply = respond(0,0,321)
        compare(findChild(panel,"pitch").text,"0.50°")
        compare(findChild(panel,"roll").text,"-1.25°")
        compare(panel.sampleAgeUs,500)
        verify(panel.selectable)
        respond(0,0,5000,3100)
        verify(!panel.selectable)
        panel.clear()
        VescIf.customAppDataReceived(reply.slice(0,56))
        verify(!panel.live)
    }

    function test_select_does_not_claim_engagement() {
        var hand = findChild(panel,"handtest")
        verify(!hand.enabled)
        compare(hand.text,"Arm handtest  ·  ±7 A")
        verify(!findChild(panel,"balance"))
        respond(0,0,321)
        tryVerify(function(){return hand.enabled && hand.width > 0})
        waitForRendering(panel)
        mouseClick(hand)
        compare(VescIf.writes.length,1)
        compare(VescIf.writes[0].join(), "75,69,69,76,2,4,65,1,0,0")
        verify(!hand.enabled)
        respond(1,2,400)
        compare(panel.mode,1)
        verify(!findChild(panel,"handtest").enabled)
        compare(panel.stage,2)
        respond(1,4,490)
        respond(0,0,440)
        compare(panel.stage,4)
        mouseClick(findChild(panel,"stop"))
        compare(VescIf.writes[1].join(),"75,69,69,76,2,3")
    }

    function test_disconnect_and_timeout_inhibit_selection() {
        respond(0,0,700)
        tryVerify(function(){return !panel.live},2000)
        verify(!findChild(panel,"handtest").enabled)
        respond(0,0,900)
        VescIf.portConnected = false
        verify(!panel.live)
        verify(!findChild(panel,"handtest").enabled)
        compare(VescIf.writes.length,0)
    }
}
