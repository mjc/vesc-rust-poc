import QtQuick 2.15
import QtQuick.Layouts 1.15

Rectangle {
    id: root

    property string label: ""
    property string valueText: "--"
    property string unit: ""
    property bool highlighted: false

    implicitWidth: 140
    implicitHeight: layout.implicitHeight + 16
    Layout.fillWidth: true

    color: "#141920"
    border.color: root.highlighted ? "#7be5bf" : "#2b3540"
    border.width: 1
    radius: 6

    ColumnLayout {
        id: layout
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.margins: 8
        spacing: 4

        Text {
            Layout.fillWidth: true
            text: root.label
            color: "#9aa7b5"
            font.pixelSize: 12
            elide: Text.ElideRight
        }

        RowLayout {
            Layout.fillWidth: true
            spacing: 4

            Text {
                text: root.valueText
                color: root.highlighted ? "#7be5bf" : "#eef2f6"
                font.pixelSize: 18
                font.bold: true
                elide: Text.ElideRight
            }

            Text {
                visible: root.unit.length > 0
                text: root.unit
                color: "#9aa7b5"
                font.pixelSize: 12
                Layout.alignment: Qt.AlignBaseline
            }
        }
    }
}
