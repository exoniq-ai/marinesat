import QtQuick
import QtQuick3D

// Representative connections only. No torque, tolerance or thread mechanics.
Node {
    id: fasteners
    required property var componentData
    property bool showBolts: !!componentData.service
    property var axis: componentData.fastener_axis || [0,1,0]
    property var origin: componentData.service_origin || componentData.position
    position: Qt.vector3d(origin[0],origin[1],origin[2])
    rotation: Qt.quaternion(componentData.rotation[0],componentData.rotation[1],componentData.rotation[2],componentData.rotation[3])
    visible: componentData.instanceId!=="" && componentData.service_mode!=="NORMAL"
    Repeater3D {
        model: fasteners.showBolts ? fasteners.componentData.fastener_offsets || [] : []
        Node {
            required property int index
            required property var modelData
            property var state: fasteners.componentData.service
            property real travel: state && state.bolts[index] ? state.bolts[index].travel : 0
            property real turns: state && state.bolts[index] ? state.bolts[index].turns : 0
            position: Qt.vector3d(modelData[0]+fasteners.axis[0]*travel,modelData[1]+fasteners.axis[1]*travel,modelData[2]+fasteners.axis[2]*travel)
            eulerRotation: fasteners.axis[0]!==0 ? Qt.vector3d(0,0,-90*fasteners.axis[0]) : (fasteners.axis[2]!==0 ? Qt.vector3d(90*fasteners.axis[2],0,0) : Qt.vector3d(0,0,0))
            Node {
                eulerRotation.y: parent.turns*360
                Model {geometry:typeof serviceBoltMesh!=="undefined" ? serviceBoltMesh : null;materials:PrincipledMaterial{baseColor:"#b2bbc1";metalness:.75;roughness:.34}}
            }
        }
    }
    Model {
        visible: !!fasteners.componentData.service || fasteners.componentData.service_mode==="EXPLODED"
        source:"#Cylinder"
        position: Qt.vector3d(fasteners.axis[0]*.6,fasteners.axis[1]*.6,fasteners.axis[2]*.6)
        eulerRotation: fasteners.axis[0]!==0 ? Qt.vector3d(0,0,90) : (fasteners.axis[2]!==0 ? Qt.vector3d(90,0,0) : Qt.vector3d(0,0,0))
        scale:Qt.vector3d(.00004,.012,.00004)
        materials:DefaultMaterial{diffuseColor:"#7edbd0";lighting:DefaultMaterial.NoLighting}
    }
}
