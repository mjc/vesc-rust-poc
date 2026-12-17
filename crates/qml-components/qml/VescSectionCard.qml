import QtQuick 2.15
import QtQuick.Layouts 1.15

Rectangle {
    id: root

    property string title: ""
    default property alias content: bodyLayout.data

    implicitWidth: 320
    implicitHeight: outerLayout.implicitHeight + 24
    Layout.fillWidth: true

    color: "#1b2128"
    border.color: "#2f3944"
    border.width: 1
    radius: 8

    ColumnLayout {
        id: outerLayout
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.margins: 12
        spacing: 10

        Text {
            Layout.fillWidth: true
            visible: root.title.length > 0
            text: root.title
            color: "#e6edf3"
            font.pixelSize: 15
            font.bold: true
            wrapMode: Text.Wrap
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 1
            visible: root.title.length > 0
            color: "#2b3540"
        }

        ColumnLayout {
            id: bodyLayout
            Layout.fillWidth: true
            spacing: 8
        }
    }
}
