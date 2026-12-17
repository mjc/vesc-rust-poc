import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Item {
    id: root

    property string label: ""
    property var options: []
    property int currentIndex: 0

    signal selected(int newIndex)

    implicitWidth: 320
    implicitHeight: layout.implicitHeight
    Layout.fillWidth: true

    onCurrentIndexChanged: {
        if (combo.currentIndex !== root.currentIndex) {
            combo.currentIndex = root.currentIndex
        }
    }

    RowLayout {
        id: layout
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        spacing: 8

        Text {
            Layout.fillWidth: true
            text: root.label
            color: "#d0d7de"
            font.pixelSize: 13
            wrapMode: Text.Wrap
        }

        ComboBox {
            id: combo
            Layout.preferredWidth: 160
            model: root.options
            currentIndex: root.currentIndex

            onActivated: root.selected(combo.currentIndex)
        }
    }
}
