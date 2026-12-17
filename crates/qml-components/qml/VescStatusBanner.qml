import QtQuick 2.15
import QtQuick.Layouts 1.15

Rectangle {
    id: root

    property string title: ""
    property string subtitle: ""
    property string severity: "info"

    readonly property color accentColor: {
        if (severity === "ok") {
            return "#7be5bf"
        }
        if (severity === "warn") {
            return "#ffd08a"
        }
        if (severity === "error") {
            return "#ff7b72"
        }
        return "#58a6ff"
    }

    readonly property color fillColor: {
        if (severity === "ok") {
            return "#132922"
        }
        if (severity === "warn") {
            return "#2b2214"
        }
        if (severity === "error") {
            return "#2d1618"
        }
        return "#142233"
    }

    implicitWidth: 320
    implicitHeight: layout.implicitHeight + 20
    Layout.fillWidth: true

    color: root.fillColor
    border.color: root.accentColor
    border.width: 1
    radius: 6

    RowLayout {
        id: layout
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.margins: 10
        spacing: 10

        Rectangle {
            Layout.preferredWidth: 4
            Layout.fillHeight: true
            radius: 2
            color: root.accentColor
        }

        ColumnLayout {
            Layout.fillWidth: true
            spacing: 2

            Text {
                Layout.fillWidth: true
                visible: root.title.length > 0
                text: root.title
                color: "#eef2f6"
                font.pixelSize: 13
                font.bold: true
                wrapMode: Text.Wrap
            }

            Text {
                Layout.fillWidth: true
                visible: root.subtitle.length > 0
                text: root.subtitle
                color: "#c9d1d9"
                font.pixelSize: 12
                wrapMode: Text.Wrap
            }
        }
    }
}
