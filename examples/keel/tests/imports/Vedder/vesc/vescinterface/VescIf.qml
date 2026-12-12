pragma Singleton
import QtQuick 2.15

QtObject {
    id: port
    property bool portConnected: true
    property int polls: 0
    property var writes: []
    signal customAppDataReceived(var data)
    function commands() { return port }
    function isPortConnected() { return portConnected }
    function sendCustomAppData(buffer) {
        var bytes = Array.from(new Uint8Array(buffer))
        if (bytes[5] === 0)
            polls++
        else
            writes = writes.concat([bytes])
    }
}
