import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Item {
    id: root

    property string label: ""
    property string unit: ""
    property real minValue: 0
    property real maxValue: 100
    property real stepSize: 1
    property real value: 0
    property int decimals: 2

    signal edited(real newValue)

    readonly property int safeDecimals: Math.max(0, Math.min(10, root.decimals))
    readonly property real displayValue: slider.pressed ? slider.value : root.value
    readonly property string formattedValue: {
        if (!isFinite(displayValue)) {
            return "--"
        }
        var text = Number(displayValue).toFixed(safeDecimals)
        return root.unit.length > 0 ? text + " " + root.unit : text
    }

    implicitWidth: 320
    implicitHeight: layout.implicitHeight
    Layout.fillWidth: true

    onValueChanged: {
        if (!slider.pressed && slider.value !== root.value) {
            slider.value = root.value
        }
    }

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
                color: "#eef2f6"
                font.pixelSize: 13
                font.bold: true
            }
        }

        Slider {
            id: slider
            Layout.fillWidth: true
            from: root.minValue
            to: root.maxValue >= root.minValue ? root.maxValue : root.minValue
            stepSize: root.stepSize > 0 ? root.stepSize : 0
            value: root.value

            onMoved: root.edited(slider.value)
        }
    }
}
