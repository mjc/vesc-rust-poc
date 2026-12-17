import QtQuick 2.15
import QtQuick.Layouts 1.15

Item {
    id: root

    property string label: ""
    property real value: 0
    property real minValue: 0
    property real maxValue: 100
    property real warnAbove: NaN
    property string unit: ""

    readonly property real fillRatio: {
        if (!isFinite(value) || !isFinite(minValue) || !isFinite(maxValue) || maxValue <= minValue) {
            return 0.0
        }
        var raw = (value - minValue) / (maxValue - minValue)
        return Math.max(0.0, Math.min(1.0, raw))
    }

    readonly property bool warningActive: isFinite(warnAbove) && isFinite(value) && value > warnAbove

    readonly property string formattedValue: {
        if (!isFinite(value)) {
            return "--"
        }
        var text = Number(value).toFixed(2)
        return root.unit.length > 0 ? text + " " + root.unit : text
    }

    implicitWidth: 260
    implicitHeight: layout.implicitHeight
    Layout.fillWidth: true

    ColumnLayout {
        id: layout
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        spacing: 4

        RowLayout {
            Layout.fillWidth: true
            spacing: 8

            Text {
                Layout.fillWidth: true
                text: root.label
                color: "#d0d7de"
                font.pixelSize: 13
                elide: Text.ElideRight
            }

            Text {
                text: root.formattedValue
                color: root.warningActive ? "#ffd08a" : "#eef2f6"
                font.pixelSize: 13
                font.bold: true
            }
        }

        Rectangle {
            id: track
            Layout.fillWidth: true
            Layout.preferredHeight: 8
            radius: 4
            color: "#141920"
            border.color: "#2b3540"
            border.width: 1

            Rectangle {
                anchors.left: parent.left
                anchors.top: parent.top
                anchors.bottom: parent.bottom
                width: Math.round(parent.width * root.fillRatio)
                radius: parent.radius
                color: root.warningActive ? "#ffd08a" : "#7be5bf"
            }
        }
    }
}
