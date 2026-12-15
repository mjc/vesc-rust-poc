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
    Item { id: host }

    function init() {
        VescIf.portConnected = true
        VescIf.writes = []
        var component = Qt.createComponent("../package/ui.qml")
        compare(component.status, Component.Ready, component.errorString())
        // VESC Tool sizes the parent Item and leaves sizing to the loaded QML.
        host.width = width
        host.height = height
        panel = createTemporaryObject(component, host, {})
        verify(panel !== null)
    }

    function test_mobile_host_sizes_the_panel_and_telemetry() {
        respond(0,0,321)
        for (var size of [[427, 767], [320, 320], [740, 300]]) {
            host.width = size[0]
            host.height = size[1]
            waitForRendering(panel)
            compare(panel.width,host.width)
            compare(panel.height,host.height)
            var telemetry = findChild(panel,"telemetry")
            verify(telemetry.width > 0 && telemetry.height > 0)
            var pitch = findChild(panel,"pitch")
            verify(pitch.mapToItem(telemetry,0,pitch.height).y <= telemetry.contentHeight)
        }
    }

    function respond(mode, stage, tick, age = 5) {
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

    function rideDiagnostics(invalid = false) {
        var data = new Uint8Array(64)
        data.set([75,69,69,76,2,12,2,0])
        var view = new DataView(data.buffer)
        for (var i = 0; i < 9; i++)
            view.setFloat32(12 + i * 4, i + 0.25, true)
        view.setFloat32(28, 0.42, true)
        if (invalid)
            view.setFloat32(20, NaN, true)
        VescIf.customAppDataReceived(data.buffer)
        return data.buffer
    }

    function test_braking_is_distinct_from_signed_drive() {
        respond(2,13,321)
        compare(panel.stage,13)
        compare(findChild(panel,"command").text,"Brake 6 A")
        respond(2,8,341)
        compare(findChild(panel,"command").text,"0.00 A")
    }

    function test_paired_angles_and_age() {
        var reply = respond(0,0,321)
        compare(findChild(panel,"pitch").text,"0.50°")
        compare(findChild(panel,"roll").text,"-1.25°")
        compare(panel.sampleAgeTicks,5)
        verify(panel.selectable)
        respond(0,0,5000,31)
        verify(!panel.selectable)
        panel.clear()
        VescIf.customAppDataReceived(reply.slice(0,56))
        verify(!panel.live)
    }

    function test_action_is_visible_without_scrolling() {
        host.width = 320
        host.height = 320
        var arm = findChild(panel,"handtest")
        var ride = findChild(panel,"ride")
        var stop = findChild(panel,"stop")
        respond(0,0,321)
        waitForRendering(panel)
        verify(arm.visible && arm.enabled)
        verify(arm.mapToItem(panel,0,arm.height).y <= panel.height, "Arm is below the viewport")
        verify(ride.visible && ride.enabled)
        verify(ride.mapToItem(panel,0,ride.height).y <= panel.height, "Ride is below the viewport")
        verify(!stop.visible)
        mouseClick(arm)
        compare(VescIf.writes.length,1)
        verify(stop.visible && stop.enabled)
        respond(1,1,600)
        waitForRendering(panel)
        verify(!arm.visible)
        verify(stop.visible && stop.enabled)
        verify(stop.mapToItem(panel,0,stop.height).y <= panel.height)
        mouseClick(stop)
        compare(VescIf.writes[1].join(),"75,69,69,76,2,3")
        respond(0,0,800)
        verify(arm.visible && !stop.visible)
        compare(VescIf.writes.length,2)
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
        var stop = findChild(panel,"stop")
        waitForRendering(panel)
        verify(stop.visible && stop.enabled)
        mouseClick(stop)
        compare(VescIf.writes[1].join(),"75,69,69,76,2,3")
    }

    function test_ride_mode_and_invalid_mode_replies() {
        var ride = findChild(panel,"ride")
        respond(0,0,321)
        waitForRendering(panel)
        verify(ride.visible && ride.enabled)
        mouseClick(ride)
        compare(VescIf.writes[0].join(),"75,69,69,76,2,9,65,1,0,0")
        respond(2,2,400)
        compare(panel.mode,2)
        var stop = findChild(panel,"stop")
        waitForRendering(panel)
        verify(stop.visible && stop.enabled)
        var diagnostics = findChild(panel,"rideDiagnostics")
        rideDiagnostics()
        waitForRendering(panel)
        compare(diagnostics.text, "Equilibrium 1.3 A  ·  Pushback 3.3°  ·  Margin 42%")
        var zeroMargin = rideDiagnostics()
        new DataView(zeroMargin).setFloat32(28, 0.0, true)
        panel.receive(zeroMargin)
        verify(diagnostics.text.indexOf("WARNING") >= 0)
        var safeMargin = rideDiagnostics()
        new DataView(safeMargin).setFloat32(28, 0.5, true)
        panel.receive(safeMargin)
        verify(diagnostics.text.indexOf("WARNING") < 0)
        rideDiagnostics()
        var previousDiagnostics = diagnostics.text
        panel.receive(rideDiagnostics(true))
        compare(diagnostics.text, previousDiagnostics)
        var badMargin = rideDiagnostics()
        new DataView(badMargin).setFloat32(28, 1.5, true)
        panel.receive(badMargin)
        compare(diagnostics.text, previousDiagnostics)
        var wrongMode = rideDiagnostics()
        new DataView(wrongMode).setUint8(6, 1)
        panel.receive(wrongMode)
        compare(diagnostics.text, previousDiagnostics)
        wait(1850)
        verify(!diagnostics.visible)
        mouseClick(stop)
        var previous=panel.mode
        var bad=respond(3,0,500)
        compare(panel.mode,previous)
        panel.receive(bad)
        compare(panel.mode,previous)
    }

    function test_connecting_to_ride_armed_at_boot() {
        respond(2,1,321)
        compare(panel.mode,2)
        verify(panel.live)
        var stop = findChild(panel,"stop")
        waitForRendering(panel)
        verify(stop.visible && stop.enabled)
        rideDiagnostics()
        waitForRendering(panel)
        compare(findChild(panel,"rideDiagnostics").text,
                "Equilibrium 1.3 A  ·  Pushback 3.3°  ·  Margin 42%")
        wait(1250)
        verify(VescIf.writes.some(function (write) { return write.length === 6 && write[5] === 12 }))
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

    function test_pending_requires_matching_ack_and_accepts_same_sample_count() {
        respond(0,0,321)
        var ride = findChild(panel,"ride")
        mouseClick(ride)
        verify(panel.pending)
        var unrelated = respond(0,0,400)
        verify(panel.pending)
        var ack = respond(2,1,400)
        new DataView(ack).setUint32(12, panel.count, true)
        panel.receive(ack)
        verify(!panel.pending)
        compare(panel.mode,2)
    }
}
