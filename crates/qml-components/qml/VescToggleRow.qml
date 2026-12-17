import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Item {
    id: root

    property string label: ""
    property bool checked: false

    signal toggled(bool newValue)

    implicitWidth: 320
    implicitHeight: layout.implicitHeight
    Layout.fillWidth: true

    onCheckedChanged: {
        if (toggleSwitch.checked !== root.checked) {
            toggleSwitch.checked = root.checked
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

        Switch {
            id: toggleSwitch
            checked: root.checked

            onToggled: root.toggled(toggleSwitch.checked)
        }
    }
}
