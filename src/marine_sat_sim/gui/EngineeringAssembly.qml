import QtQuick
import QtQuick3D
Node {
    id: assembly
    required property var frame
    required property var statics
    y:0 // Deck plate bottom coincides with the platform socket, never floats above it.
    // Named, non-rendered reference nodes expose the actual Qt world transform
    // for numerical QA. Coordinates match the original reflector/feed mesh.
    Node {
        eulerRotation.y:-(assembly.frame.azimuth_deg || 0)
        Node {
            y:engineeringElevationPivot
            eulerRotation.z:assembly.frame.elevation_deg || 0
            Node {objectName:"dishReference"; x:8*.006}
            Node {objectName:"apertureReference"; x:(8+105*105/(4*75))*.006}
            Node {objectName:"feedReference"; x:83*.006}
            Node {objectName:"normalReference"; x:(8+105*105/(4*75))*.006+1}
        }
    }
    // Replaceable-component leads: generated from the installed instance's semantic
    // ELECTRICAL_CONNECTOR anchor + fixed supports. Plug follows the service sequence.
    Repeater3D {
        model: typeof attachmentLeads!=="undefined" ? attachmentLeads : []
        Node {
            required property var modelData
            objectName:"lead_"+modelData.role
            property var lead: assembly.frame.attachment_leads ? assembly.frame.attachment_leads[modelData.role] : undefined
            eulerRotation.y:modelData.stage==="AZ" ? -(assembly.frame.azimuth_deg || 0) : 0
            visible:!assembly.statics.radome_visible && lead!==undefined && lead.state!=="ABSENT"
            Model {geometry:modelData.cable;materials:PrincipledMaterial{baseColor:"#17191b";metalness:0;roughness:.86;cullMode:Material.NoCulling}}
            Model {geometry:modelData.plug;materials:PrincipledMaterial{baseColor:"#2b3136";metalness:.55;roughness:.42;cullMode:Material.NoCulling}}
        }
    }
    Repeater3D {
        model: typeof engineeringStructure!=="undefined" ? engineeringStructure : []
        Node {
            required property var modelData
            eulerRotation.y:modelData.stage!=="BASE" ? -(assembly.frame.azimuth_deg || 0) : 0
            visible:modelData.radome ? assembly.statics.radome_visible : !assembly.statics.radome_visible || modelData.stage==="BASE"
            Node {
                y:modelData.stage==="EL" ? engineeringElevationPivot : 0
                eulerRotation.z:modelData.stage==="EL" ? assembly.frame.elevation_deg || 0 : 0
                Model {
                    geometry:modelData.geometry
                    visible:!modelData.cable || (!assembly.statics.installation_active && assembly.statics.service_mode!=="EXPLODED")
                    materials:PrincipledMaterial {baseColor:modelData.color;metalness:modelData.metal;roughness:modelData.rough;cullMode:Material.NoCulling}
                }
            }
        }
    }
}
