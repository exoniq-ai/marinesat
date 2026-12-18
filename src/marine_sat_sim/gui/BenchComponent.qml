import QtQuick
import QtQuick3D

Model {
    id: entity
    required property var componentData
    property bool selected: false
    property string instanceId: componentData.instanceId
    property string componentLabel: componentData.label + " / REPRESENTATIVE ENGINEERING GEOMETRY"
    property color color: selected ? "#079cfa" : componentData.color
    position: Qt.vector3d(componentData.position[0], componentData.position[1], componentData.position[2])
    rotation: Qt.quaternion(componentData.rotation[0],componentData.rotation[1],componentData.rotation[2],componentData.rotation[3])
    scale: Qt.vector3d(componentData.size[0], componentData.size[1], componentData.size[2])
    property var meshes: typeof engineeringComponents!=="undefined" ? engineeringComponents[componentData.meshKind || componentData.kind] : ({})
    geometry: meshes && meshes.housing ? meshes.housing : null
    opacity: componentData.opacity === undefined ? 1 : componentData.opacity
    pickable: visible && instanceId!==""
    materials: PrincipledMaterial {
        baseColor: "#394a54"
        emissiveFactor: entity.selected ? Qt.vector3d(.015,.035,.045) : Qt.vector3d(0,0,0)
        metalness: .45; roughness: .48
    }
    Repeater3D {
        model: [{key:"metal",color:"#acb5bc",metal:.75,rough:.32},{key:"dark",color:"#1b232a",metal:.12,rough:.58},{key:"rubber",color:"#13191d",metal:.02,rough:.82},{key:"accent",color:"#b69555",metal:.55,rough:.44},{key:"fastener",color:"#99a7b0",metal:.7,rough:.36}]
        Model {
            required property var modelData
            visible:modelData.key!=="fastener" || !(entity.selected && entity.componentData.service!==undefined)
            property string instanceId:entity.instanceId
            property string componentLabel:entity.componentLabel
            geometry:entity.meshes && entity.meshes[modelData.key] ? entity.meshes[modelData.key] : null
            pickable:entity.visible && entity.instanceId!==""
            materials:PrincipledMaterial {baseColor:parent.modelData.key==="accent" && entity.selected ? "#65b6c9" : parent.modelData.color;metalness:parent.modelData.metal;roughness:parent.modelData.rough}
        }
    }
}
