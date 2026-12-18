import QtQuick
import QtQuick3D
import QtQuick3D.Helpers
import QtQuick3D.Particles3D

Rectangle {
    id: root
    color: "#101c29"
    property var f: sceneBridge.frame        // DYNAMIC keys: re-sent with every presented frame
    property var s: sceneBridge.statics      // STATIC keys (viewport.STATIC_FRAME_KEYS): re-sent only when they change
    // Below 230 px (a small window with a bottom panel open) the overlays cannot all fit: only the tracking panel (result, requirement, run record) or,
    // without it, the HUD stays; the heading dial, wind box and component label wait for room. Nothing is drawn over anything else.
    readonly property bool tinyView: height < 230
    property real orbitYaw: 48
    property real orbitPitch: -17
    property real distance: 18.5
    Behavior on distance {enabled:root.s.installation_active===true;NumberAnimation{duration:650;easing.type:Easing.InOutCubic}}
    // Camera preset changes ease over 0.52 s of WALL time (no snap). The camera reads view*,
    // which blend from the pose at the moment of the change to the new orbit targets. Progress
    // comes from elapsed time, so a stalled frame jumps to the end instead of leaving the camera
    // frozen at an intermediate pose (root cause of the intermittent "vessel missing" view).
    property bool transitioning: false
    property real transitionStart: 0
    property real blend: 1
    property real fromYaw: 48
    property real fromPitch: -17
    property real fromDistance: 18.5
    property real viewYaw: transitioning ? fromYaw + (orbitYaw - fromYaw) * blend : orbitYaw
    property real viewPitch: transitioning ? fromPitch + (orbitPitch - fromPitch) * blend : orbitPitch
    property real viewDistance: transitioning ? fromDistance + (distance - fromDistance) * blend : distance
    property int transitionCount: 0
    // Wind instrument close-up target: 0 = both sensors, +1 = anemometer (starboard), -1 = vane (port).
    property real windFocusSide: 0
    FrameAnimation {
        running: root.transitioning
        onTriggered: {
            let p = Math.min(1, (Date.now() - root.transitionStart) / 520)
            root.blend = p < 0.5 ? 4 * p * p * p : 1 - Math.pow(-2 * p + 2, 3) / 2
            if (p >= 1) { root.blend = 1; root.transitioning = false }
        }
    }
    Timer { interval: 900; running: root.transitioning; onTriggered: { root.blend = 1; root.transitioning = false } }
    function beginTransition() {
        fromYaw = viewYaw; fromPitch = viewPitch; fromDistance = viewDistance
        blend = 0; transitionStart = Date.now(); transitioning = true; transitionCount += 1
    }
    function shortestYaw(target) { let d=((target-orbitYaw)%360+540)%360-180; return orbitYaw+d }
    function antennaTrackingYaw() {
        // Side-on view of the TRUE LOS from the dish (world-fixed; does not turn with the vessel).
        let t=f.target || [1,0,0]; let dx=t[0], dz=t[2]; let n=Math.hypot(dx,dz)||1; dx/=n; dz/=n;
        let ox=.34*(-dx)+.94*(dz), oz=.34*(-dz)+.94*(-dx);
        return shortestYaw(Math.atan2(ox,oz)*180/Math.PI)
    }
    property real panX: 0
    property real panY: 0
    property string hoverId: ""
    property string hoverLabel: ""
    // Component nodes indexed by kind ONCE per frame (first node of each kind, as the former linear scan
    // returned); the eight BenchComponent bindings look their node up instead of each scanning the list.
    property var nodesByKind: {
        let m = {};
        for (let node of (f.component_nodes || [])) if (m[node.kind] === undefined) m[node.kind] = node;
        return m;
    }
    function componentData(kind) {
        let node = nodesByKind[kind];
        if (node !== undefined) return node;
        return {instanceId:"",label:"",kind:kind,position:[0,0,0],rotation:[1,0,0,0],size:[.001,.001,.001],color:"#668b9e",isMotor:false,shape:"#Cube"};
    }
    // Slot markers are their own property: the Repeater3D rebuilds its delegates only when the markers
    // themselves change, not whenever another static key (camera, options ...) is re-sent.
    property var slotMarkers: []
    function syncSlotMarkers() {
        let m = root.s.slot_markers || [];
        if (JSON.stringify(m) !== JSON.stringify(slotMarkers)) slotMarkers = m;
    }
    onSChanged: syncSlotMarkers()
    Component.onCompleted: syncSlotMarkers()
    // View position of a scene point; (0,0,-1) = not projected (behind the viewer: hidden) until sceneView has a camera, so no mapFrom3DScene runs without one.
    function viewPoint(scenePoint) {
        return sceneView.camera ? sceneView.mapFrom3DScene(scenePoint) : Qt.vector3d(0,0,-1);
    }
    function componentPoint(identity) {
        for (let i=0;i<benchGroup.children.length;i++) {
            let item=benchGroup.children[i];
            if(item && item.instanceId===identity) {
                let p=root.viewPoint(item.scenePosition);
                return {x:p.x,y:p.y,z:p.z};
            }
        }
        return {x:-1,y:-1,z:-1};
    }
    function selectedData() {
        for(let node of f.component_nodes) if(node.instanceId===root.s.selected_component) return node;
        return componentData("none");
    }
    function hitAt(x,y) {
        let hit=sceneView.pick(x,y).objectHit;
        return hit ? (hit.instanceId || "") : "";
    }
    function componentColor(identity) {
        for(let i=0;i<benchGroup.children.length;i++) {
            let item=benchGroup.children[i];
            if(item && item.instanceId===identity) return item.color.toString();
        }
        return "";
    }
    // Numerical attachment QA: actual Qt scene transforms of local anchor points.
    function nodeNamed(item,name) {
        if(!item) return null;
        if(item.objectName===name) return item;
        let c=item.children || [];
        for(let i=0;i<c.length;i++) { let r=nodeNamed(c[i],name); if(r) return r; }
        return null;
    }
    function leadScene(role,x,y,z) {
        let n=nodeNamed(sceneView.scene,"lead_"+role);
        if(!n) return {x:NaN,y:NaN,z:NaN};
        let p=n.mapPositionToScene(Qt.vector3d(x,y,z));return {x:p.x,y:p.y,z:p.z};
    }
    function vesselScene(x,y,z) {
        let p=vessel.mapPositionToScene(Qt.vector3d(x,y,z));return {x:p.x,y:p.y,z:p.z};
    }
    function benchScene(identity,x,y,z) {
        for(let i=0;i<benchGroup.children.length;i++) {
            let item=benchGroup.children[i];
            if(item && item.instanceId===identity && item.visible) {
                let p=item.mapPositionToScene(Qt.vector3d(x,y,z));return {x:p.x,y:p.y,z:p.z};
            }
        }
        return {x:NaN,y:NaN,z:NaN};
    }
    function vector(a) { return Qt.vector3d(a[0],a[1],a[2]); }
    function quaternion(a) { return Qt.quaternion(a[0],a[1],a[2],a[3]); }
    function shaftQuaternion(axis, angle) {
        if (!axis || axis.length < 3) return Qt.quaternion(1, 0, 0, 0)
        let half = 0.5 * (angle || 0)
        let s = Math.sin(half)
        return Qt.quaternion(Math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s)
    }
    function selectedLocalPosition() {
        for (let node of f.component_nodes) {
            if(node.instanceId!==root.s.selected_component) continue;
            if(root.s.installation_active && node.service_origin) {
                // Fit the fixed mounting interface and the entire extraction corridor.
                if(node.service_focus) return vector(node.service_focus);
                let axis=node.service_axis || [0,1,0];
                return vector(node.service_origin).plus(vector(axis).times(.25));
            }
            return vector(node.position);
        }
        return root.s.focus_position ? vector(root.s.focus_position) : Qt.vector3d(0,5,0);
    }
    property int appliedSerial: -1
    property string lastServiceMode: ""
    function watchCamera() {
        return root.s.camera==="FREE" || root.s.camera==="FOLLOW" || root.s.camera==="BOW" || root.s.camera==="STERN" || root.s.camera==="ANTENNA" || root.s.camera==="ENGINEERING"
    }
    onFChanged: {
        if(root.s.camera==="ANTENNA" && lastServiceMode!==root.s.service_mode) {
            lastServiceMode=root.s.service_mode || "NORMAL";
            distance=lastServiceMode==="EXPLODED" ? 5.8 : 4.5;
            orbitYaw=lastServiceMode==="NORMAL" ? 55 : -55;orbitPitch=-20;
        }
        if (watchCamera() && f.apply_orbit_seed && (f.view_serial !== appliedSerial || lastPreset !== root.s.camera)) {
            appliedSerial = f.view_serial
            if (lastPreset !== "") beginTransition()
            orbitYaw = shortestYaw(f.orbit_yaw)
            orbitPitch = Math.max(-80, Math.min(75, f.orbit_pitch))
            distance = Math.max(4, Math.min(140, f.orbit_distance))
            if(root.s.camera==="ANTENNA") {distance=root.s.service_mode==="EXPLODED" ? 5.8 : 4.5;orbitYaw=root.s.service_mode && root.s.service_mode!=="NORMAL" ? -55 : 55;orbitPitch=-20;}
            panX = 0
            panY = 0
            lastPreset = root.s.camera
            return
        }
        if (watchCamera()) {
            lastPreset = root.s.camera
            return
        }
        let presetKey = root.s.camera + (root.s.use_real_vessel ? ":real" : ":legacy") + (root.s.camera==="Selected Component" ? ":"+root.s.focus_serial+":"+!!root.s.installation_active : "")
        if (lastPreset !== presetKey) {
            if (lastPreset !== "") beginTransition()
            lastPreset=presetKey; panX=0; panY=0; distance=21;
            if(root.s.camera==="Bow") {orbitYaw=90;orbitPitch=-8;distance=18;}
            else if(root.s.camera==="Stern") {orbitYaw=-90;orbitPitch=-10;distance=17;}
            else if(root.s.camera==="Port") {orbitYaw=180;orbitPitch=-12;distance=18;}
            else if(root.s.camera==="Starboard") {orbitYaw=0;orbitPitch=-12;distance=18;}
            else if(root.s.camera==="Port Quarter") {orbitYaw=148;orbitPitch=-14;distance=19.5;}
            else if(root.s.camera==="Starboard Quarter") {orbitYaw=32;orbitPitch=-14;distance=19.5;}
            else if(root.s.camera==="Top" || root.s.camera==="Top/Deck") {orbitYaw=18;orbitPitch=-78;distance=22;}
            else if(root.s.camera==="Antenna Close-Up" || root.s.camera==="Antenna Inspection") {
                if(root.s.use_real_vessel) {orbitYaw=35; orbitPitch=-24; distance=7;}
                else {orbitYaw=-55;orbitPitch=-18;distance=3.4;}
            }
            else if(root.s.camera==="Waterline") {orbitYaw=72;orbitPitch=-8;distance=7.2;}
            else if(root.s.camera==="Tracking View") {orbitYaw=-48;orbitPitch=-16;distance=3.3;}
            else if(root.s.camera==="Engineering Overview") {
                orbitYaw=38; orbitPitch= root.s.use_real_vessel ? -18 : -14;
                distance= root.s.use_real_vessel ? 52 : 15.6;
            }
            else if(root.s.camera==="Selected Component") {
                let role=selectedData().kind;
                orbitYaw=role==="imu" ? 55 : role==="encoder" ? 90 : -65;
                orbitPitch=role==="imu" || role==="current_sensor" ? -38 : -22;
                distance=root.s.installation_active ? (role==="encoder" || role==="imu" || role==="current_sensor" ? 1.8 : 2.8) : role==="encoder" ? .65 : role==="imu" || role==="current_sensor" ? .7 : 1.05;
            }
            else if(root.s.camera==="TRACKING") {orbitYaw=shortestYaw(-45);orbitPitch=-20;distance=34;}
            else if(root.s.camera==="ANTENNA TRACKING") {orbitYaw=antennaTrackingYaw();orbitPitch=-9;distance=6.2;}
            else if(root.s.camera==="WIND INSTRUMENT") {orbitYaw=shortestYaw(-62);orbitPitch=-10;distance=4.6;}
            else if(root.s.camera==="SEA LEVEL") {orbitYaw=shortestYaw(-34);orbitPitch=-3;distance=36;}
            else {orbitYaw=38;orbitPitch=-14;distance=18.5;}
        }
    }
    property string lastPreset: ""
    View3D {
        id: sceneView
        camera: (root.watchCamera() && root.s.use_real_vessel) ? sceneCamera : ((root.s.use_real_vessel && root.s.camera==="Antenna Inspection") ? (root.s.inspection_view==="contact" ? inspectionContact : (root.s.inspection_view==="elevated" ? inspectionElevated : inspectionProof)) : sceneCamera)
        anchors.fill: parent
        environment: SceneEnvironment {
            backgroundMode: SceneEnvironment.SkyBox
            antialiasingMode: SceneEnvironment.MSAA; antialiasingQuality: SceneEnvironment.High
            tonemapMode:SceneEnvironment.TonemapModeFilmic
            specularAAEnabled:true
            aoEnabled:root.s.quality!=="LOW"
            aoStrength:52;aoDistance:.55;aoSoftness:40;aoBias:.010;aoSampleRate:2
            probeExposure: 0.66
            lightProbe: root.s.sky_available ? bundledSky : fallbackSky
            fog: Fog {
                enabled: root.s.camera!=="Antenna Close-Up" && root.s.camera!=="Tracking View"
                depthEnabled: true
                depthNear: 180
                depthFar: 2400
                density: 0.045
                color: "#7ea4b4"
                heightEnabled: false
            }
            property Texture bundledSky:Texture { source: skySource }
            property Texture fallbackSky:Texture { textureData: ProceduralSkyTextureData {
                skyTopColor: "#1d4e86"; skyHorizonColor: "#c5ddd8"; groundHorizonColor: "#3d7d8c"; groundBottomColor: "#0c2a33"
                sunLatitude: 42; sunLongitude: -28; sunEnergy: .35; skyEnergy: .95
                textureQuality: ProceduralSkyTextureData.SkyTextureQualityMedium
            } }
        }
        Node {
            property bool selected: root.s.camera==="Selected Component"
            property bool follow: selected || root.s.camera==="Follow Vessel" || root.s.camera==="Antenna Close-Up" || root.s.camera==="Tracking View"
            objectName: "cameraOrbit"
            property real focusY: root.s.use_real_vessel ? 4.2 : ((root.s.camera==="Antenna Close-Up" || root.s.camera==="Tracking View") ? 5.55 : (root.s.camera==="Waterline" ? 0.04 : 1.55))
            property vector3d focus: root.s.camera==="SEA LEVEL" ? Qt.vector3d(0, 1.6, 0) : root.s.camera==="WIND INSTRUMENT" ? vessel.mapPositionToScene(Qt.vector3d(7.19, 10.78, 1.05*root.windFocusSide)) : root.s.camera==="ANTENNA" ? vessel.mapPositionToScene(root.vector(root.s.mount).plus(Qt.vector3d(0,1.15,0))) : root.s.camera==="ANTENNA TRACKING" ? root.vector(root.f.aperture_world || root.f.mount_world || [0,8,0]).plus(Qt.vector3d(0,.35,0)) : root.s.camera==="TRACKING" ? root.vector(root.f.mount_world || [0,8,0]).plus(root.vector(root.f.los_marker || [0,8,12])).times(.5).minus(Qt.vector3d(0,3,0)) : (root.watchCamera() && root.f.camera_focus ? root.vector(root.f.camera_focus) : ((root.s.use_real_vessel && (root.s.camera==="Antenna Close-Up" || root.s.camera==="Antenna Inspection")) ? vessel.mapPositionToScene(root.vector(root.s.mount)) : (selected ? vessel.mapPositionToScene(root.selectedLocalPosition()) : Qt.vector3d(root.s.camera==="Waterline" ? 0.6 : 0,focusY,root.s.camera==="Waterline" ? 0.35 : 0))))
            position: Qt.vector3d(focus.x+root.panX+(root.watchCamera()?0:(follow && !selected ? root.f.position[0] : 0)), focus.y+root.panY+(root.watchCamera()?0:(follow && !selected ? root.f.position[1] : 0)), focus.z+(root.watchCamera()?0:(follow && !selected ? root.f.position[2] : 0)))
            eulerRotation: Qt.vector3d(root.viewPitch,root.viewYaw-(selected ? (root.f.azimuth_deg || 0) : 0),0)
            PerspectiveCamera { id: sceneCamera; objectName: "sceneCamera"; z: root.viewDistance; clipNear: root.watchCamera() ? 0.25 : (root.s.camera==="Waterline" ? .02 : .04); clipFar: 10000; fieldOfView: root.watchCamera() ? 36 : (root.s.camera==="Waterline" ? 38 : 42) }
        }
        Node {
            id: productRig
            position: root.vector(root.f.product_position || [16, 11, 20])
            eulerRotation: root.vector(root.f.product_euler || [-18, 40, 0])
            PerspectiveCamera { id: productCamera; clipNear: 0.2; clipFar: 8000; fieldOfView: root.f.product_fov || 34 }
        }
        DirectionalLight { eulerRotation: Qt.vector3d(-46,-36,0); brightness: 1.55; ambientColor: "#24343c"; castsShadow: root.s.shadows && root.s.quality!=="LOW" && root.s.quality!=="STANDARD"; shadowMapQuality: root.s.quality==="HIGH" ? Light.ShadowMapQualityHigh : Light.ShadowMapQualityMedium; shadowFactor: 70; color: "#fff0d2" }
        DirectionalLight { eulerRotation: Qt.vector3d(-8,150,0); brightness: .22; color: "#6a8ea0" }
        // OCEAN LIFE (presentation only): representative fish under the visual sea. Positions / headings /
        // depths come from visualization/ocean_life.py through root.f.fish; never a model input.
        Node { id: oceanLife; objectName: "oceanLife"
            visible: root.s.has_waves && (root.f.fish_count || 0) > 0 && !root.f.ocean_life_suppressed
            property var rows: root.f.fish || []
            CustomMaterial { id: fishSmall; shadingMode: CustomMaterial.Shaded; cullMode: Material.NoCulling
                vertexShader: "assets/shaders/fish.vert"; fragmentShader: "assets/shaders/fish.frag"
                property real fishTime: root.f.ocean_time || 0; property real swim: 1.0; property color fishColor: "#d9e4e8" }
            CustomMaterial { id: fishMedium; shadingMode: CustomMaterial.Shaded; cullMode: Material.NoCulling
                vertexShader: "assets/shaders/fish.vert"; fragmentShader: "assets/shaders/fish.frag"
                property real fishTime: root.f.ocean_time || 0; property real swim: 0.6; property color fishColor: "#9db6c2" }
            CustomMaterial { id: fishLarge; shadingMode: CustomMaterial.Shaded; cullMode: Material.NoCulling
                vertexShader: "assets/shaders/fish.vert"; fragmentShader: "assets/shaders/fish.frag"
                property real fishTime: root.f.ocean_time || 0; property real swim: 0.35; property color fishColor: "#6b8794" }
            Repeater3D {
                model: oceanLife.visible ? (root.f.fish_count || 0) : 0
                Model { required property int index
                    property var row: (oceanLife.rows.length > index) ? oceanLife.rows[index] : [0, -60, 0, 0, 0.3, 0, 0, 1]
                    geometry: fishMesh; castsShadows: false; receivesShadows: false; pickable: false
                    position: Qt.vector3d(row[0], row[1], row[2]); eulerRotation.y: row[3]
                    scale: Qt.vector3d(row[4], row[4] * 0.95, row[4] * 0.95)
                    materials: [ row[5] === 0 ? fishSmall : row[5] === 1 ? fishMedium : fishLarge ]
                }
            }
        }
        Model { objectName: "gpuOcean"; geometry: oceanMesh; visible: root.s.has_waves && root.s.ocean_gpu === true; castsShadows: false
            materials: CustomMaterial {
                shadingMode: CustomMaterial.Shaded; cullMode: Material.NoCulling
                // Fresnel-dependent transparency: steep views see a little into the water (fish, underwater hull),
                // grazing views stay opaque. Depth is not written by the blended surface (hull / fish test against it).
                sourceBlend: CustomMaterial.SrcAlpha; destinationBlend: CustomMaterial.OneMinusSrcAlpha
                vertexShader: "assets/shaders/ocean_gpu.vert"; fragmentShader: "assets/shaders/ocean_gpu.frag"
                property real oceanTime: root.f.ocean_time || 0
                property real heading: root.s.ocean_heading || 0
                property real recordedCount: root.s.ocean_recordedCount || 0
                property real detailCount: root.s.ocean_detailCount || 0
                property real shortCount: root.s.ocean_shortCount || 0
                property real hs: root.s.ocean_hs || 0
                property real foamEnabled: root.s.ocean_foam ? 1 : 0
                property real normalStrength: (root.s.ocean_normalStrength || .65) * (root.s.quality==="LOW" ? .5 : 1)
                property real foamThreshold: root.s.ocean_foamThreshold === undefined ? -1 : root.s.ocean_foamThreshold
                property real streakLevel: root.s.ocean_streakLevel || 0
                property real contactLevel: root.f.ocean_contactLevel || 0
                property real vesselX: root.f.ocean_vesselX || 0
                property real vesselZ: root.f.ocean_vesselZ || 0
                property real vesselYaw: root.f.ocean_vesselYaw || 0
                property real windDir: root.f.ocean_wind_dir || 0
                property TextureInput waveData: TextureInput { texture: Texture { textureData: oceanWaveTexture; minFilter: Texture.Nearest; magFilter: Texture.Nearest; mipFilter: Texture.None; generateMipmaps: false } }
                property TextureInput waterNormal: TextureInput { texture: Texture { textureData: waterNormalTexture; tilingModeHorizontal: Texture.Repeat; tilingModeVertical: Texture.Repeat; generateMipmaps: true; mipFilter: Texture.Linear } }
            } }
        Model { geometry: oceanMesh; visible: root.s.has_waves && root.s.ocean_gpu !== true; castsShadows: false; materials: PrincipledMaterial {
            baseColor: "#ffffff"; vertexColorsEnabled: true; metalness: 0; specularAmount: .48;
            roughness: .30;
            cullMode: Material.NoCulling
            normalMap:Texture {textureData:waterNormalTexture;tilingModeHorizontal:Texture.Repeat;tilingModeVertical:Texture.Repeat;generateMipmaps:true}
            normalStrength:root.s.quality==="LOW" ? .25:.65
        } }
        Model { geometry: wakeMesh; visible: root.s.has_waves && root.f.wake_visible && root.s.foam; castsShadows: false
            materials: PrincipledMaterial { baseColor: "#ffffff"; vertexColorsEnabled: true; opacity: 0.62+0.28*(root.f.wake_gate||0); alphaMode: PrincipledMaterial.Blend; roughness: 1; specularAmount: 0; metalness: 0; cullMode: Material.NoCulling } }
        Model { geometry: wakeCoreMesh; visible: root.s.has_waves && root.f.wake_visible && root.s.foam; castsShadows: false
            materials: PrincipledMaterial { baseColor: "#ffffff"; vertexColorsEnabled: true; opacity: 0.70+0.22*(root.f.wake_gate||0); alphaMode: PrincipledMaterial.Blend; roughness: 1; specularAmount: 0; metalness: 0; cullMode: Material.NoCulling } }
        // SPRAY (visual only): small hard-edged droplets, emitted only when the bow moves down into
        // the water fast enough (recorded heave/pitch rates) in high seas; gravity returns them to the
        // sea and the true wind drifts them. No billboard foam clouds, no smoke.
        ParticleSystem3D {
            id: sprayParticles
            objectName: "sprayParticles"
            running: root.s.has_waves && root.s.foam && root.s.quality!=="LOW" && (root.f.spray_rate||0) > 0.5
            SpriteParticle3D {
                id: sprayDroplet
                sprite: Texture { source: spraySource }
                maxAmount: 360
                color: "#e8f1f3"
                colorVariation: Qt.vector4d(0.03, 0.03, 0.03, 0.25)
                billboard: true
                fadeInDuration: 40
                fadeOutDuration: 260
                blendMode: SpriteParticle3D.SourceOver
            }
            ParticleEmitter3D {
                particle: sprayDroplet
                position: root.f && vessel.mapPositionToScene(Qt.vector3d(12.6, 0.25, 1.35))
                emitRate: (root.f.spray_rate||0) * 0.5
                lifeSpan: 900; lifeSpanVariation: 300
                particleScale: 0.045; particleScaleVariation: 0.025; particleEndScale: 0.03
                velocity: VectorDirection3D { direction: root.f && vessel.mapDirectionToScene(Qt.vector3d(0.6, 3.2, 1.8)); directionVariation: Qt.vector3d(0.8, 0.9, 0.8) }
                shape: ParticleShape3D { type: ParticleShape3D.Cube; extents: Qt.vector3d(1.4, 0.05, 0.25) }
            }
            ParticleEmitter3D {
                particle: sprayDroplet
                position: root.f && vessel.mapPositionToScene(Qt.vector3d(12.6, 0.25, -1.35))
                emitRate: (root.f.spray_rate||0) * 0.5
                lifeSpan: 900; lifeSpanVariation: 300
                particleScale: 0.045; particleScaleVariation: 0.025; particleEndScale: 0.03
                velocity: VectorDirection3D { direction: root.f && vessel.mapDirectionToScene(Qt.vector3d(0.6, 3.2, -1.8)); directionVariation: Qt.vector3d(0.8, 0.9, 0.8) }
                shape: ParticleShape3D { type: ParticleShape3D.Cube; extents: Qt.vector3d(1.4, 0.05, 0.25) }
            }
            Gravity3D { magnitude: 9.81; direction: Qt.vector3d(0, -1, 0) }
            Gravity3D { magnitude: Math.min(8, 0.45 * (root.s.wind_speed_m_s || 0)); direction: Qt.vector3d(Math.cos((root.s.wind_heading||0)*Math.PI/180), 0, Math.sin((root.s.wind_heading||0)*Math.PI/180)) }
        }
        // AIR FLOW VISUALIZATION (optional, default off): short TRUE-WIND vectors moving at the
        // scenario wind speed through a box around the vessel. Thin engineering glyphs, not smoke.
        Node {
            id: airflow
            objectName: "airflow"
            visible: root.s.airflow_visible === true && (root.s.wind_speed_m_s || 0) > 0.05
            property real speed: root.s.wind_speed_m_s || 0
            property real toward: (root.s.wind_heading || 0) * Math.PI / 180
            property vector3d dir: Qt.vector3d(Math.cos(toward), 0, Math.sin(toward))
            property real travel: 0
            property real span: 64
            FrameAnimation { running: airflow.visible; onTriggered: airflow.travel = (airflow.travel + airflow.speed * Math.min(frameTime, 0.1)) % 64 }
            Repeater3D {
                model: airflow.visible ? 84 : 0     // no hidden delegates (84 nodes x 2 models) while air flow is off
                Node {
                    required property int index
                    property real side: ((index * 37) % 21) / 20 * 2 - 1
                    property real lift: 2.5 + ((index * 53) % 13) * 0.95
                    property real offset: ((index * 29) % 84) / 84 * airflow.span
                    property real s: ((airflow.travel + offset) % airflow.span) / airflow.span
                    property vector3d across: Qt.vector3d(-airflow.dir.z, 0, airflow.dir.x)
                    position: Qt.vector3d(root.f.position[0] + airflow.dir.x * (s - .5) * airflow.span + across.x * side * 24,
                                          lift, root.f.position[2] + airflow.dir.z * (s - .5) * airflow.span + across.z * side * 24)
                    eulerRotation.y: -airflow.toward * 180 / Math.PI
                    Model { source: "#Cylinder"; eulerRotation.z: -90; scale: Qt.vector3d(.0035, (0.6 + 0.10 * airflow.speed) / 100, .0035)
                        materials: DefaultMaterial { diffuseColor: "#7fcbdc"; lighting: DefaultMaterial.NoLighting; opacity: 0.75 * 4 * s * (1 - s) } }
                    Model { source: "#Cone"; x: (0.6 + 0.10 * airflow.speed) / 2; eulerRotation.z: -90; scale: Qt.vector3d(.0025, .004, .0025)
                        materials: DefaultMaterial { diffuseColor: "#7fcbdc"; lighting: DefaultMaterial.NoLighting; opacity: 0.75 * 4 * s * (1 - s) } }
                }
            }
        }
        Model { geometry: targetMesh; visible: !root.s.preview && root.s.overlays && root.s.target_visible; materials: DefaultMaterial { diffuseColor: "#f0a24a"; lighting: DefaultMaterial.NoLighting } }
        Model { geometry: boreMesh; visible: !root.s.preview && root.s.overlays && root.s.boresight_visible; materials: DefaultMaterial { diffuseColor: "#5ad0d8"; lighting: DefaultMaterial.NoLighting } }
        Node { visible: root.s.overlays && root.s.world_axes
            Model { source: "#Cube"; x: 2; scale: Qt.vector3d(.04,.001,.001); materials: DefaultMaterial {diffuseColor: "#ce7c82"; lighting: DefaultMaterial.NoLighting} }
            Model { source: "#Cube"; y: 2; scale: Qt.vector3d(.001,.04,.001); materials: DefaultMaterial {diffuseColor: "#93bda8"; lighting: DefaultMaterial.NoLighting} }
            Model { source: "#Cube"; z: 2; scale: Qt.vector3d(.001,.001,.04); materials: DefaultMaterial {diffuseColor: "#82a8d2"; lighting: DefaultMaterial.NoLighting} }
        }
        Node { visible: root.s.overlays && root.s.wave_direction; y: 3; z: 7; eulerRotation.y: -root.s.wave_heading
            Model { source: "#Cube"; scale: Qt.vector3d(.04,.001,.001); materials: DefaultMaterial {diffuseColor: "#8ccac0";lighting: DefaultMaterial.NoLighting} }
            Model { source: "#Cone"; x: 2; eulerRotation.z: -90; scale: Qt.vector3d(.004,.009,.004); materials: DefaultMaterial {diffuseColor: "#8ccac0";lighting: DefaultMaterial.NoLighting} }
        }
        Node { visible: root.s.overlays && root.s.wind_direction && root.s.wind_known; y: 4; z: 7; eulerRotation.y: -root.s.wind_heading
            Model { source: "#Cube"; scale: Qt.vector3d(.03,.001,.001); materials: DefaultMaterial {diffuseColor: "#c8b4d4";lighting: DefaultMaterial.NoLighting} }
            Model { source: "#Cone"; x: 1.5; eulerRotation.z: -90; scale: Qt.vector3d(.004,.009,.004); materials: DefaultMaterial {diffuseColor: "#c8b4d4";lighting: DefaultMaterial.NoLighting} }
        }
        Node {
            id: vessel
            objectName: "vesselNode"
            position: Qt.vector3d(root.f.position[0], root.f.position[1] + (root.s.visual_draft_offset_m || 0), root.f.position[2])
            rotation: root.quaternion(root.f.vessel_rotation)
            // WIND INSTRUMENT (representative, not OEM): 3-cup anemometer + vane on the mast yardarm.
            // Shows the scenario TRUE WIND. Rotor/vane integrate on the render timeline (FrameAnimation):
            // omega = U/(3*r), tau = L/U spin-up, friction run-down, shortest-path vane settling.
            Node {
                id: windInstrument
                objectName: "windInstrument"
                visible: root.s.use_real_vessel === true && root.s.wind_instrument !== false && typeof windMeshes !== "undefined"
                property real windSpeed: root.s.wind_speed_m_s || 0
                property real windFrom: root.s.wind_from_deg || 0
                property real relFrom: (((windFrom - (root.f.heading_deg || 0)) % 360) + 360) % 360
                property real rotorRate: 0
                property real rotorAngle: 0
                property real vaneAngle: relFrom
                property real frames: 0
                property real discOpacity: Math.max(0, Math.min(.55, (rotorRate - 38) / 60))
                function shortest(a, b) { return ((b - a) % 360 + 540) % 360 - 180 }
                FrameAnimation {
                    running: windInstrument.visible && (windInstrument.windSpeed > 0.01 || windInstrument.rotorRate > 0.01
                             || Math.abs(windInstrument.shortest(windInstrument.vaneAngle, windInstrument.relFrom)) > 0.02)
                    onTriggered: {
                        // A UI hitch never turns into a visible jump: one frame advances at most 1/30 s.
                        let dt = Math.min(frameTime, 0.034)
                        let u = windInstrument.windSpeed
                        let target = u / (3.0 * (windInstrumentInfo.arm_radius || 0.11))
                        let tau = target >= windInstrument.rotorRate ? 2.5 / Math.max(u, 0.5) : 3.0
                        windInstrument.rotorRate = target + (windInstrument.rotorRate - target) * Math.exp(-dt / tau)
                        if (windInstrument.rotorRate < 1e-3 && target === 0) windInstrument.rotorRate = 0
                        let shown = Math.min(windInstrument.rotorRate, 38.0)
                        windInstrument.rotorAngle = (windInstrument.rotorAngle + shown * dt * 57.29578) % 360
                        let d = windInstrument.shortest(windInstrument.vaneAngle, windInstrument.relFrom)
                        windInstrument.vaneAngle = windInstrument.vaneAngle + d * (1 - Math.exp(-dt / 0.55))
                        windInstrument.frames += 1
                    }
                }
                // Routed sensor cables (vessel frame): connector -> tube clamps -> yard saddles -> mast cable gland.
                Model { objectName: "windCables"; geometry: windMeshes.anemometer_cable; materials: PrincipledMaterial { baseColor: "#1d2124"; metalness: .05; roughness: .62 } }
                Model { geometry: windMeshes.vane_cable; materials: PrincipledMaterial { baseColor: "#1d2124"; metalness: .05; roughness: .62 } }
                Node {
                    objectName: "anemometerMount"
                    position: root.vector(windInstrumentInfo.anemometer_mount)
                    Model { geometry: windMeshes.anemometer_static; materials: PrincipledMaterial { baseColor: "#aab2b6"; metalness: .75; roughness: .36 } }
                    Node {
                        objectName: "anemometerRotor"
                        y: windInstrumentInfo.hub
                        eulerRotation.y: windInstrument.rotorAngle
                        Model { geometry: windMeshes.anemometer_rotor; materials: PrincipledMaterial { baseColor: "#e3e6e4"; metalness: .05; roughness: .42; cullMode: Material.NoCulling } }
                        Model { geometry: windMeshes.anemometer_disc; visible: windInstrument.discOpacity > 0.01
                            materials: PrincipledMaterial { baseColor: "#dfe4e4"; opacity: windInstrument.discOpacity; alphaMode: PrincipledMaterial.Blend; roughness: .6; cullMode: Material.NoCulling } }
                    }
                }
                Node {
                    objectName: "vaneMount"
                    position: root.vector(windInstrumentInfo.vane_mount)
                    Model { geometry: windMeshes.vane_static; materials: PrincipledMaterial { baseColor: "#aab2b6"; metalness: .75; roughness: .36 } }
                    Node {
                        objectName: "windVane"
                        y: windInstrumentInfo.pivot
                        eulerRotation.y: -windInstrument.vaneAngle
                        Model { geometry: windMeshes.vane_rotor; materials: PrincipledMaterial { baseColor: "#3c4448"; metalness: .35; roughness: .45; cullMode: Material.NoCulling } }
                    }
                }
            }
            Model { visible: root.s.legacy_procedural === true; property string instanceId: root.s.component_ids.vessel || ""; property string componentLabel: "LEGACY PROCEDURAL VISUAL"; pickable: true; geometry: hullTopMesh; materials: PrincipledMaterial { baseColor: "#ffffff"; vertexColorsEnabled: true; emissiveFactor: root.s.selected_component===parent.instanceId ? Qt.vector3d(.0,.12,.28) : Qt.vector3d(0,0,0); roughness: .58; metalness:.02; specularAmount:.22; cullMode: Material.NoCulling } }
            Model { geometry: hullUnderMesh; visible: false; materials: PrincipledMaterial { baseColor: "#3f241c"; roughness: .68; metalness:.02; cullMode: Material.NoCulling } }
            Model { geometry: hullBootMesh; visible: false; materials: PrincipledMaterial { baseColor: "#0e1113"; roughness: .34; metalness:.16; cullMode: Material.NoCulling } }
            Model { visible: root.s.legacy_procedural === true; geometry: bootMesh; materials: PrincipledMaterial { baseColor: "#121416"; roughness: .34; metalness:.18 } }
            Model { geometry: foamMesh; visible: root.s.legacy_procedural === true && root.s.foam && root.s.quality!=="LOW"; castsShadows: false; materials: PrincipledMaterial { baseColor: "#dce8e8"; opacity: .62; alphaMode: PrincipledMaterial.Blend; roughness: .98; metalness: 0; cullMode: Material.NoCulling } }
            Model { geometry: sternFoamMesh; visible: root.s.legacy_procedural === true && root.s.foam && root.f.wake_visible && root.s.quality!=="LOW"; castsShadows: false; materials: PrincipledMaterial { baseColor: "#ffffff"; vertexColorsEnabled: true; opacity: 0.88; alphaMode: PrincipledMaterial.Blend; roughness: 1; metalness: 0; cullMode: Material.NoCulling } }
            Repeater3D {
                model: vesselMaterialGroups
                Model {
                    required property var modelData
                    visible: root.s.use_real_vessel === true
                    geometry: modelData.geometry
                    materials: PrincipledMaterial {
                        baseColor: Qt.rgba(modelData.tint[0], modelData.tint[1], modelData.tint[2], 1)
                        baseColorMap: Texture { source: modelData.textureUrl }
                        roughness: 0.55
                        metalness: 0.04
                        specularAmount: 0.25
                        // Source sheer faces are single-sided and face outboard.
                        // Default back-face culling hides them from a bow view.
                        cullMode: Material.NoCulling
                    }
                }
            }
            // VISUAL_ONLY. Each disk is a child of the vessel, spun on its measured shaft.
            // The angle comes from the presentation clock. This is not a propulsion model.
            Repeater3D {
                model: propellerGroups
                Node {
                    required property var modelData
                    visible: root.s.use_real_vessel === true
                    position: Qt.vector3d(modelData.pivot[0], modelData.pivot[1], modelData.pivot[2])
                    rotation: root.shaftQuaternion(modelData.axis, root.f.propeller_angle_rad || 0)
                    Model {
                        geometry: modelData.geometry
                        materials: PrincipledMaterial {
                            baseColor: Qt.rgba(modelData.tint[0], modelData.tint[1], modelData.tint[2], 1)
                            baseColorMap: Texture { source: modelData.textureUrl }
                            roughness: 0.55
                            metalness: 0.04
                            specularAmount: 0.25
                            cullMode: Material.NoCulling
                        }
                    }
                }
            }
            Model {
                visible: root.s.use_real_vessel === true
                geometry: visualBulwarkMesh
                // VISUAL_ONLY generic bulwark. Not source-vessel geometry. Not OEM.
                materials: PrincipledMaterial { baseColor: "#c5ced2"; metalness: 0.48; roughness: 0.38; cullMode: Material.NoCulling }
            }
            Node {
                id: antennaPlatform
                visible: root.s.use_real_vessel === true
                position: root.vector(root.s.mount)
                // VISUAL_ONLY generic platform. Not OEM. Pad top is ANTENNA_MOUNT_01.
                Model { geometry: antennaPlatformMesh; materials: PrincipledMaterial { baseColor: "#b7bec4"; metalness: 0.40; roughness: 0.46; cullMode: Material.NoCulling } }
            Node {
                id: antennaAssembly
                visible: root.s.use_real_vessel === true
                // Inspection cameras stay on the mount, so they follow the vessel and not AZ/EL.
                PerspectiveCamera { id: inspectionProof; x: 3.6; y: 2.05; z: -2.8; eulerRotation: Qt.vector3d(-8, 130, 0); clipNear: 0.08; clipFar: 200; fieldOfView: 34 }
                PerspectiveCamera { id: inspectionContact; x: 2.8; y: 0.95; z: -2.5; eulerRotation: Qt.vector3d(-10, 132, 0); clipNear: 0.05; clipFar: 200; fieldOfView: 42 }
                PerspectiveCamera { id: inspectionElevated; x: 2.2; y: 4.6; z: -3.0; eulerRotation: Qt.vector3d(-43, 145, 0); clipNear: 0.08; clipFar: 200; fieldOfView: 38 }
                Node {
                    id: antennaPlant
                    visible:false // Replaced by the project-original batched engineering assembly.
                    y: 0.48
                    // GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2. Engineering open: radome hidden.
                    Model { geometry: antennaDeckMesh; materials: PrincipledMaterial { baseColor: "#c5cacd"; metalness: 0.32; roughness: 0.46 } }
                    Model { geometry: boltMesh; materials: PrincipledMaterial { baseColor: "#4a5458"; metalness: 0.7; roughness: 0.28 } }
                    Model { geometry: eboxMesh; materials: PrincipledMaterial { baseColor: "#16181a"; roughness: 0.55; metalness: 0.08 } }
                    Model { visible: root.s.radome_visible; geometry: radomeMesh; materials: PrincipledMaterial { baseColor: "#f1f3f4"; roughness: 0.38; metalness: 0.02; specularAmount: 0.18 } }
                    Node {
                        id: azPivot
                        visible: !root.s.radome_visible
                        eulerRotation.y: -(root.f.azimuth_deg || 0)
                        Model { geometry: azTableMesh; materials: PrincipledMaterial { baseColor: "#6a7378"; metalness: 0.45; roughness: 0.32 } }
                        Model { geometry: azColumnMesh; materials: PrincipledMaterial { baseColor: "#c4b07a"; metalness: 0.16; roughness: 0.46 } }
                        Model { geometry: azDriveMesh; materials: PrincipledMaterial { baseColor: "#8a8070"; metalness: 0.28; roughness: 0.38 } }
                        Model { geometry: heatsinkMesh; materials: PrincipledMaterial { baseColor: "#c8b892"; metalness: 0.55; roughness: 0.32 } }
                        Model { geometry: cableMesh; materials: PrincipledMaterial { baseColor: "#1a1c1e"; roughness: 0.78; metalness: 0.04 } }
                        Model { geometry: elYokeMesh; materials: PrincipledMaterial { baseColor: "#c4b07a"; metalness: 0.18; roughness: 0.42 } }
                        Node {
                            id: elPivot
                            y: 0.62
                            eulerRotation.z: root.f.elevation_deg || 0
                            Model { geometry: dishArmMesh; materials: PrincipledMaterial { baseColor: "#c4b07a"; metalness: 0.18; roughness: 0.42 } }
                            Node {
                                x: 0.22; y: 0.34
                                Model { geometry: dishMesh; materials: PrincipledMaterial { baseColor: "#f4f1ea"; roughness: 0.22; metalness: 0.08; cullMode: Material.NoCulling } }
                                Model { geometry: rimMesh; materials: PrincipledMaterial { baseColor: "#8e9aa0"; metalness: 0.45; roughness: 0.30; cullMode: Material.NoCulling } }
                                Model { geometry: dishRearMesh; materials: PrincipledMaterial { baseColor: "#9aa3a8"; metalness: 0.28; roughness: 0.40 } }
                                Model { geometry: feedMesh; materials: PrincipledMaterial { baseColor: "#3e4850"; metalness: 0.42; roughness: 0.34 } }
                            }
                        }
                    }
                }
                EngineeringAssembly {frame:root.f;statics:root.s}
            }
            }
            Node {
                id: benchGroup
                ServiceFasteners {componentData:root.selectedData()}
                Repeater3D {
                    model:root.s.service_mode==="EXPLODED" ? root.f.component_nodes : []
                    ServiceFasteners {
                        required property var modelData
                        componentData:modelData
                        showBolts:false
                        visible:modelData.instanceId!==root.s.selected_component
                    }
                }
                BenchComponent {componentData:root.componentData("removed");visible:root.s.installation_active===true && componentData.meshKind!==undefined}
                BenchComponent {componentData:root.componentData("candidate");visible:root.s.installation_active===true && componentData.meshKind!==undefined}
                BenchComponent { componentData: root.componentData("az_motor"); selected: root.s.selected_component===instanceId; visible: componentData.instanceId!=="" && !root.s.radome_visible }
                BenchComponent { componentData: root.componentData("el_motor"); selected: root.s.selected_component===instanceId; visible: componentData.instanceId!=="" && !root.s.radome_visible }
                BenchComponent { componentData: root.componentData("gearbox"); selected: root.s.selected_component===instanceId; visible: componentData.instanceId!=="" && !root.s.radome_visible }
                BenchComponent { componentData: root.componentData("encoder"); selected: root.s.selected_component===instanceId; visible: componentData.instanceId!=="" && !root.s.radome_visible }
                BenchComponent { componentData: root.componentData("imu"); selected: root.s.selected_component===instanceId; visible: componentData.instanceId!=="" && !root.s.radome_visible }
                BenchComponent { componentData: root.componentData("current_sensor"); selected: root.s.selected_component===instanceId; visible: componentData.instanceId!=="" && !root.s.radome_visible }
            }
            Repeater3D { model: root.slotMarkers
                Model { required property var modelData;property string slotId:modelData.slotId;property string componentLabel:modelData.label
                    source:"#Sphere";pickable:true;position:root.vector(modelData.position);scale:Qt.vector3d(.004,.004,.004)
                    materials:DefaultMaterial {diffuseColor:"#edc479";lighting:DefaultMaterial.NoLighting}
                }
            }
            Node {
                visible: root.s.legacy_procedural === true
            Model { geometry: deckMesh; materials: PrincipledMaterial { baseColor: "#4e544e"; roughness: .90; metalness:.02; cullMode: Material.NoCulling } }
            Model { geometry: railMesh; materials: PrincipledMaterial { baseColor: "#b7c0be"; metalness: .55; roughness: .38 } }
            Model { geometry: strakeMesh; materials: PrincipledMaterial { baseColor: "#2a3034"; roughness: .55; metalness:.12 } }
            Model { geometry: fittingsMesh; materials: PrincipledMaterial { baseColor: "#8a969c"; metalness: .42; roughness: .38 } }
            // Original marine fittings, all fixed to the vessel visual frame.
            Node { position:Qt.vector3d(-3.8,2.85,0)
                Model {source:"#Cylinder";y:1.35;scale:Qt.vector3d(.0014,.027,.0014);materials:PrincipledMaterial{baseColor:"#cbd5d9";metalness:.4}}
                Repeater3D {model:3
                    Model {required property int index;source:"#Cube";y:.9+index*.65;scale:Qt.vector3d(.015-index*.003,.0006,.0006);materials:PrincipledMaterial{baseColor:"#d6dedf";metalness:.5}}
                }
                Model {source:"#Sphere";y:2.8;scale:Qt.vector3d(.004,.004,.004);materials:PrincipledMaterial{baseColor:"#e8ebe6";roughness:.35}}
                Model {source:"#Cube";y:1.7;x:.5;scale:Qt.vector3d(.004,.0008,.001);materials:PrincipledMaterial{baseColor:"#f3f1e8"}}
            }
            Repeater3D {model:3
                Node {required property int index;position:Qt.vector3d(-6.2,1.55,-.95+index*.95)
                    Model{source:"#Cube";scale:Qt.vector3d(.008,.006,.006);materials:PrincipledMaterial{baseColor:"#b8c5c8";roughness:.62}}
                    Model{source:"#Cube";y:.32;scale:Qt.vector3d(.0084,.0005,.0064);materials:PrincipledMaterial{baseColor:"#e0e5df"}}
                }
            }
            // Original generic deckhouse, glazed bridge and service deck.
            Model { geometry: houseMesh; position: Qt.vector3d(-1.4,2.05,0); materials: PrincipledMaterial {baseColor: "#f2eee4"; roughness: .58; metalness:.02; cullMode:Material.NoCulling} }
            Model { geometry: bridgeMesh; position: Qt.vector3d(.1,3.15,0); materials: PrincipledMaterial {baseColor: "#f7f3ea"; roughness: .50; metalness:.02; cullMode:Material.NoCulling} }
            Model { geometry: windowMesh; materials: PrincipledMaterial {baseColor: "#1a3340"; metalness: .35; roughness: .08; specularAmount:.95} }
            Model { source: "#Cube"; position: Qt.vector3d(.14,3.58,0); scale: Qt.vector3d(.036,.0012,.032); materials: PrincipledMaterial {baseColor: "#d8d4c8"; roughness:.5} }
            Repeater3D { model: 6
                Model { required property int index; source: "#Cube"; position: Qt.vector3d(-1.22+index*.54,3.32,0); scale: Qt.vector3d(.0007,.0041,.030); materials: PrincipledMaterial {baseColor: "#d9dcd8"} }
            }
            Repeater3D {model:5
                Model{required property int index;source:"#Cube";position:Qt.vector3d(1.81,3.32,-1.36+index*.68);scale:Qt.vector3d(.0007,.0041,.0006);materials:PrincipledMaterial{baseColor:"#d7dfdf";roughness:.38}}
            }
            // Watertight service doors, steps, handrails and louvres give the
            // superstructure a readable marine scale without changing its mass.
            Model{source:"#Cube";position:Qt.vector3d(1.73,2.06,.72);scale:Qt.vector3d(.0006,.012,.006);materials:PrincipledMaterial{baseColor:"#9bafb6";metalness:.25;roughness:.38}}
            Model{source:"#Cube";position:Qt.vector3d(1.768,2.28,.72);scale:Qt.vector3d(.0002,.0032,.0032);materials:PrincipledMaterial{baseColor:"#284655";metalness:.3;roughness:.18}}
            Model{source:"#Cube";position:Qt.vector3d(1.78,2.02,.91);scale:Qt.vector3d(.0006,.0004,.001);materials:PrincipledMaterial{baseColor:"#d0d6d8";metalness:.8;roughness:.25}}
            Repeater3D{model:4
                Model{required property int index;source:"#Cube";position:Qt.vector3d(2.05+index*.2,1.55-index*.075,.72);scale:Qt.vector3d(.0023,.0005,.0075);materials:PrincipledMaterial{baseColor:"#6d818d";metalness:.6;roughness:.35}}
            }
            Repeater3D{model:12
                Model{required property int index;source:"#Cube";position:Qt.vector3d(-2.6+(index%6)*.13,2.3,index<6 ? -1.706:1.706);scale:Qt.vector3d(.00045,.004,.00025);materials:PrincipledMaterial{baseColor:"#708894";metalness:.45;roughness:.42}}
            }
            Model { source: "#Cube"; position: Qt.vector3d(.1,3.72,0); scale: Qt.vector3d(.038,.0013,.035); materials: PrincipledMaterial {baseColor: "#7a817a"; roughness:.82} }
            Model { source: "#Cylinder"; position: Qt.vector3d(0,4.0,0); scale: Qt.vector3d(.008,.006,.008); materials: PrincipledMaterial {baseColor: "#bac3c5";roughness:.6} }
            Model { source: "#Cylinder"; position: Qt.vector3d(0,4.25,0); scale: Qt.vector3d(.012,.001,.012); materials: PrincipledMaterial {baseColor: "#6e7e84";metalness:.3} }
            Model { source: "#Cube"; position: Qt.vector3d(0,4.42,0); scale: Qt.vector3d(.020,.0016,.020); materials: PrincipledMaterial {baseColor: "#8a9690"; roughness:.78; metalness:.08} }
            Repeater3D { model: 4
                Model { required property int index; source: "#Cube"; position: Qt.vector3d(index<2 ? -1.22 : 1.22, 4.55, index%2 ? -1.22 : 1.22); scale: Qt.vector3d(.0012,.0024,.0012); materials: PrincipledMaterial {baseColor: "#4b5a63"; metalness:.7} }
            }
            Model { source: "#Cylinder"; position: Qt.vector3d(0,4.74,0); scale: Qt.vector3d(.009,.0048,.009); materials: PrincipledMaterial {baseColor: "#9aa7a4"; metalness:.18; roughness:.42} }
            Repeater3D { model: 8
                Model { required property int index; source: "#Cylinder"; position: Qt.vector3d(.62*Math.cos(index*Math.PI/4),4.5,.62*Math.sin(index*Math.PI/4)); scale: Qt.vector3d(.0005,.00028,.0005); materials: PrincipledMaterial {baseColor: "#4b5a63"; metalness:.7} }
            }
            Model { source: "#Cylinder"; position: Qt.vector3d(-3.15,3.55,0); scale: Qt.vector3d(.007,.016,.007); materials: PrincipledMaterial {baseColor: "#6e7d86"; roughness:.48} }
            Model { source: "#Cylinder"; position: Qt.vector3d(-3.15,4.42,0); scale: Qt.vector3d(.0074,.0012,.0074); materials: PrincipledMaterial {baseColor: "#2c3840"} }
            Model { source: "#Cylinder"; position: Qt.vector3d(-3.15,4.62,0); scale: Qt.vector3d(.003,.003,.003); materials: PrincipledMaterial {baseColor: "#8a969c"; metalness:.4} }
            Repeater3D { model: 12
                Model { required property int index; source: "#Sphere"; position: Qt.vector3d(-4.1+(index%6)*.72,2.1,index<6 ? -1.715 : 1.715); scale: Qt.vector3d(.0025,.0025,.0003); materials: PrincipledMaterial {baseColor: "#4d6874";metalness:.32;roughness:.14;specularAmount:.8} }
            }
            Repeater3D { model: 4
                Model { required property int index; source: "#Cylinder"; position: Qt.vector3d(index<2 ? -6.8 : 6.2,1.55,index%2 ? -1.1 : 1.1); scale: Qt.vector3d(.002,.004,.002); materials: PrincipledMaterial {baseColor: "#424d51";metalness:.5} }
            }
            }
            Node {
                visible: root.s.legacy_procedural === true
                position: root.vector(root.s.mount)
                // GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2 — not OEM.
                Model { geometry: antennaDeckMesh; materials:PrincipledMaterial{baseColor:"#c5cacd";metalness:.32;roughness:.46} }
                Model { geometry: boltMesh; materials:PrincipledMaterial{baseColor:"#4a5458";metalness:.7;roughness:.28} }
                Model { geometry: eboxMesh; materials:PrincipledMaterial{baseColor:"#16181a";roughness:.55;metalness:.08} }
                Model { property string instanceId: root.s.component_ids.mount || "";property string componentLabel:"Antenna foundation / circular deck";pickable:root.s.legacy_procedural === true;source:"#Cylinder"; y:-0.24; scale:Qt.vector3d(.0068,.0016,.0068); materials:PrincipledMaterial{baseColor:root.s.selected_component===parent.instanceId ? "#edc479":"#5a6a74";metalness:.4;roughness:.42} }
                Model { visible: root.s.overlays && root.s.mount_visible; source:"#Sphere"; scale:Qt.vector3d(.0014,.0014,.0014); materials:DefaultMaterial{diffuseColor:"#f0df98";lighting:DefaultMaterial.NoLighting} }
                Node { visible: root.s.overlays && root.s.pedestal_axes
                    Model { source:"#Cube"; x:.6; scale:Qt.vector3d(.012,.0004,.0004); materials:DefaultMaterial{diffuseColor:"#ce7c82";lighting:DefaultMaterial.NoLighting} }
                    Model { source:"#Cube"; y:.6; scale:Qt.vector3d(.0004,.012,.0004); materials:DefaultMaterial{diffuseColor:"#93bda8";lighting:DefaultMaterial.NoLighting} }
                    Model { source:"#Cube"; z:.6; scale:Qt.vector3d(.0004,.0004,.012); materials:DefaultMaterial{diffuseColor:"#82a8d2";lighting:DefaultMaterial.NoLighting} }
                }
                Model { visible: root.s.radome_visible; geometry: radomeMesh
                    materials:PrincipledMaterial{baseColor:"#f1f3f4";roughness:.38;metalness:.02;specularAmount:.18} }
                Node {
                    visible: !root.s.radome_visible
                    rotation: root.quaternion(root.f.az_rotation)
                    Model { geometry: azTableMesh; materials:PrincipledMaterial{baseColor:"#6a7378";metalness:.45;roughness:.32} }
                    Model { geometry: azColumnMesh; materials:PrincipledMaterial{baseColor:"#c4b07a";metalness:.16;roughness:.46} }
                    Model { geometry: azDriveMesh; materials:PrincipledMaterial{baseColor:"#8a8070";metalness:.28;roughness:.38} }
                    Model { geometry: heatsinkMesh; materials:PrincipledMaterial{baseColor:"#c8b892";metalness:.55;roughness:.32} }
                    Model { property string instanceId:root.s.component_ids.az_axis || "";property string componentLabel:"Azimuth rotary stage";pickable:root.s.legacy_procedural === true;source:"#Cylinder"; y:0.62; scale:Qt.vector3d(.0036,.0005,.0036); materials:PrincipledMaterial{baseColor:root.s.selected_component===parent.instanceId ? "#edc479":"#8a8070";metalness:.35;roughness:.36} }
                    Model { geometry: cableMesh; materials:PrincipledMaterial{baseColor:"#1a1c1e";roughness:.78;metalness:.04} }
                    Model {property string instanceId:root.s.component_ids.gearbox || "";property string componentLabel:"EL drive housing";pickable:root.s.legacy_procedural === true;source:"#Cube";position:Qt.vector3d(-0.16,0.62,0.20);scale:Qt.vector3d(.0024,.0016,.0016);materials:PrincipledMaterial{baseColor:root.s.selected_component===parent.instanceId ? "#079cfa":"#b7a67a";metalness:.22;roughness:.40}}
                    Model {property string instanceId:root.s.component_ids.encoder || "";property string componentLabel:"EL encoder";pickable:root.s.legacy_procedural === true;source:"#Cylinder";position:Qt.vector3d(-0.16,0.62,-0.20);eulerRotation.x:90;scale:Qt.vector3d(.0010,.0012,.0010);materials:PrincipledMaterial{baseColor:root.s.selected_component===parent.instanceId ? "#079cfa":"#4e4638";metalness:.45;roughness:.34}}
                    Model { geometry: elYokeMesh; materials:PrincipledMaterial{baseColor:"#c4b07a";metalness:.18;roughness:.42} }
                    Model {property string instanceId:root.s.component_ids.el_axis || "";property string componentLabel:"Elevation rotary stage";pickable:root.s.legacy_procedural === true;source:"#Cylinder";position:Qt.vector3d(0.0,0.62,0);eulerRotation.x:90;scale:Qt.vector3d(.0016,.0036,.0016);materials:PrincipledMaterial{baseColor:root.s.selected_component===parent.instanceId ? "#edc479":"#6e6758";metalness:.55;roughness:.30}}
                    Node {
                        y: 0.62
                        rotation: root.quaternion(root.f.el_rotation)
                        Model { geometry: dishArmMesh; materials:PrincipledMaterial{baseColor:"#c4b07a";metalness:.18;roughness:.42} }
                        Node {
                            x: 0.22; y: 0.34
                            Model { property string instanceId:root.s.component_ids.dish || "";property string componentLabel:"Parabolic reflector / GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2 / NOT OEM";pickable:root.s.legacy_procedural === true;geometry: dishMesh; materials:PrincipledMaterial{baseColor:root.s.selected_component===parent.instanceId ? "#edc479":"#d8e0e6";roughness:.18;metalness:.12;cullMode:Material.NoCulling} }
                            Model { geometry:rimMesh; materials:PrincipledMaterial{baseColor:"#8e9aa0";metalness:.45;roughness:.30;cullMode:Material.NoCulling} }
                            Model { geometry:dishRearMesh; materials:PrincipledMaterial{baseColor:"#9aa3a8";metalness:.28;roughness:.40} }
                            Model { geometry:feedMesh; materials:PrincipledMaterial{baseColor:"#4a5660";metalness:.42;roughness:.34} }
                        }
                    }
                }
            }
            Node { visible: root.s.camera!=="Antenna Close-Up" && root.s.camera!=="Tracking View"; position:Qt.vector3d(-1.55,4.72,0.88)
                Model { source:"#Cylinder"; y:-0.06; scale:Qt.vector3d(.0036,.00028,.0036); materials:PrincipledMaterial{baseColor:"#8a9296";metalness:.4;roughness:.4} }
                Model { source:"#Sphere"; scale:Qt.vector3d(.0034,.0026,.0034); materials:PrincipledMaterial{baseColor:"#f2f5f6";roughness:.32;metalness:.04} }
            }
            Node { visible: root.s.camera!=="Antenna Close-Up" && root.s.camera!=="Tracking View"; position:Qt.vector3d(-1.55,4.72,-0.88)
                Model { source:"#Cylinder"; y:-0.05; scale:Qt.vector3d(.0026,.00022,.0026); materials:PrincipledMaterial{baseColor:"#7d868a";metalness:.45;roughness:.38} }
                Model { source:"#Sphere"; scale:Qt.vector3d(.0024,.0018,.0024); materials:PrincipledMaterial{baseColor:"#eef2f3";roughness:.30;metalness:.04} }
            }
            Node { visible: root.s.camera!=="Antenna Close-Up" && root.s.camera!=="Tracking View"; position:Qt.vector3d(-2.55,3.92,0.95)
                Model { source:"#Cylinder"; y:-0.08; scale:Qt.vector3d(.0042,.00032,.0042); materials:PrincipledMaterial{baseColor:"#8a9296";metalness:.4;roughness:.4} }
                Model { source:"#Sphere"; scale:Qt.vector3d(.0040,.0030,.0040); materials:PrincipledMaterial{baseColor:"#f2f5f6";roughness:.32;metalness:.04} }
            }
            Model { visible: root.s.overlays && root.s.body_axes; source: "#Cube"; x: 3; y: 1.8; scale: Qt.vector3d(.06,.0005,.0005); materials: DefaultMaterial {diffuseColor: "#d57377";lighting: DefaultMaterial.NoLighting} }
            Model { visible: root.s.overlays && root.s.body_axes; source: "#Cube"; z: 2; y: 1.8; scale: Qt.vector3d(.0005,.0005,.04); materials: DefaultMaterial {diffuseColor: "#82a8d2";lighting: DefaultMaterial.NoLighting} }
            Model { visible: root.s.overlays && root.s.body_axes; source: "#Cube"; y: 3; scale: Qt.vector3d(.0005,.024,.0005); materials: DefaultMaterial {diffuseColor: "#93bda8";lighting: DefaultMaterial.NoLighting} }
        }
    }
    MouseArea {
        anchors.fill: parent
        acceptedButtons: Qt.LeftButton | Qt.RightButton | Qt.MiddleButton
        property real oldX: 0
        property real oldY: 0
        property real pressX: 0
        property real pressY: 0
        hoverEnabled: true
        onPressed: function(mouse) {oldX=mouse.x;oldY=mouse.y;pressX=mouse.x;pressY=mouse.y;}
        onReleased: function(mouse) {
            if(mouse.button===Qt.LeftButton && Math.hypot(mouse.x-pressX,mouse.y-pressY)<5) {
                let hit=sceneView.pick(mouse.x,mouse.y).objectHit;
                if(hit && hit.slotId) sceneBridge.chooseSlot(hit.slotId);
                else sceneBridge.choose(hit ? (hit.instanceId || "") : "");
            }
        }
        onDoubleClicked: function(mouse) {
            if(mouse.button===Qt.LeftButton) sceneBridge.fitView();
        }
        onPositionChanged: function(mouse) {
            if (pressed) {
                let dx=mouse.x-oldX; let dy=mouse.y-oldY;
                if (pressedButtons & Qt.LeftButton) {
                    root.orbitYaw-=dx*0.35;
                    root.orbitPitch=Math.max(-80,Math.min(75,root.orbitPitch-dy*0.35));
                }
                else if ((pressedButtons & Qt.MiddleButton) || (pressedButtons & Qt.RightButton)) {
                    root.panX-=dx*root.distance*0.002;
                    root.panY+=dy*root.distance*0.002;
                }
                oldX=mouse.x;oldY=mouse.y;
            }
            else {
                let hit=sceneView.pick(mouse.x,mouse.y).objectHit;
                root.hoverId=hit ? (hit.instanceId || "") : "";
                root.hoverLabel=hit ? (hit.componentLabel || "") : "";
            }
        }
        onWheel: function(wheel) {
            const focused=root.s.camera==="Selected Component";
            root.distance=Math.max(focused?.65:4,Math.min(focused?20:140,root.distance*(wheel.angleDelta.y>0?.88:1.14)));
        }
    }
    Item {
        id: apertureReticle
        property vector3d point:root.viewPoint(root.vector(root.f.aperture_world || [0,0,0]))
        Timer {interval:33;repeat:true;running:apertureReticle.visible
            onTriggered:apertureReticle.point=root.viewPoint(root.vector(root.f.aperture_world || [0,0,0]))}
        visible:root.s.overlays && !root.s.preview && !!root.f.aperture_world && point.z>0 && (root.s.camera==="ANTENNA" || root.s.camera==="TRACKING" || root.s.camera==="ANTENNA TRACKING")
        x:point.x-3;y:point.y-3;width:6;height:6
        Rectangle {anchors.fill:parent;radius:3;color:"#142632";border.color:"#d8e3e6";border.width:1}
        Text {x:10;y:5;text:"APERTURE REF.";font.pixelSize:10;color:"#d8e3e6";style:Text.Outline;styleColor:"#142632"}
    }
    Item {
        id: targetReticle
        property vector3d point:root.viewPoint(root.vector(root.f.los_marker || [0,8,12]))
        // Projection also changes when the camera moves without a new telemetry row.
        Timer {
            interval:33; repeat:true; running:root.s.overlays && root.s.satellite_marker && !root.s.preview
            onTriggered:targetReticle.point=root.viewPoint(root.vector(root.f.los_marker || [0,8,12]))
        }
        visible:root.s.overlays && root.s.satellite_marker && !root.s.preview && point.z>0
        x:point.x-10;y:point.y-10;width:20;height:20
        Rectangle {anchors.fill:parent;radius:10;color:"transparent";border.color:"#efc56a";border.width:1}
        Rectangle {x:9;y:-5;width:1;height:30;color:"#efc56a"}
        Rectangle {x:-5;y:9;width:30;height:1;color:"#efc56a"}
        Text {x:27;y:0;text:"TARGET DIRECTION";font.pixelSize:11;color:"#fff0c4";style:Text.Outline;styleColor:"#152735"}
    }
    Rectangle {visible:root.hoverLabel!=="" && root.hoverId!==root.s.selected_component;anchors.right:parent.right;anchors.top:parent.top;anchors.margins:12;anchors.topMargin:82;width:Math.min(380,parent.width/2);height:60;color:"#e0182b3d";radius:5
        Text {anchors.fill:parent;anchors.margins:8;text:root.hoverLabel;color:"#e0e8ec";wrapMode:Text.WordWrap;font.pixelSize:12}
    }
    Rectangle {visible:root.s.selected_component!=="" && !root.tinyView;anchors.right:parent.right;anchors.top:parent.top;anchors.margins:8;width:Math.min(420,Math.max(120,parent.width-16-(trackingPanel.visible ? trackingPanel.width+18 : 0)));height:66;radius:4;color:"#e0102735"
        Text{anchors.fill:parent;anchors.margins:8;wrapMode:Text.Wrap;text:{
            for(let n of root.f.component_nodes) if(n.instanceId===root.s.selected_component)
                return n.instanceId.toUpperCase()+(n.service ? " · INSTALLING · COMMIT PENDING\n" : " · INSTALLED\n")+n.label+"\nRepresentative engineering geometry · NOT MATCHED";
            return root.s.selected_component;
        }
        color:"#effaff";font.pixelSize:11}
    }
    // Tracking panel (top left) and HUD (bottom left) share the view: each keeps its natural height while both fit, otherwise the HUD takes what the
    // tracking panel leaves and both shrink their font (down to 8 px) instead of overlapping. The twins measure the natural height at the normal size.
    Text {id:trackingMeasure;visible:false;width:trackingPanel.width-16;text:root.f.tracking_text || "NO SAMPLES";wrapMode:Text.WordWrap;font.pixelSize:11}
    Rectangle {
        id: trackingPanel
        visible: root.s.tracking_visible===true && !root.s.preview
        anchors.left:parent.left;anchors.top:parent.top;anchors.topMargin:8;anchors.leftMargin:10
        readonly property bool hudShown: root.s.show_hud !== false && root.s.hud_mode !== "PAPER" && !root.tinyView
        width:Math.min(parent.width*.40,440)
        height:Math.min(Math.max(122,trackingMeasure.implicitHeight+16),hudShown ? Math.max(80,(parent.height-36)*.5) : parent.height-16)
        radius:4;color:"#db102638"
        Text {id:trackingText;anchors.fill:parent;anchors.margins:8;text:root.f.tracking_text || "NO SAMPLES";wrapMode:Text.WordWrap;fontSizeMode:Text.Fit;minimumPixelSize:8;color:root.f.tracking_colour || (root.f.tracking && root.f.tracking.locked ? "#65d69a" : "#ffcf80");font.pixelSize:11}
    }
    Text {id:hudMeasure;visible:false;width:hudPanel.width-16;text:root.f.hud_text || "NOT MATCHED";wrapMode:Text.WordWrap;font.pixelSize:13}
    Rectangle {
        id: hudPanel
        visible: root.s.show_hud !== false && root.s.hud_mode !== "PAPER" && !(root.tinyView && trackingPanel.visible)
        anchors.left: parent.left; anchors.bottom: parent.bottom; anchors.margins: 10
        width: Math.min(parent.width - 20 - (headingIndicator.visible ? 188 : 0), root.s.hud_mode==="FULL" ? 560 : 820)
        // grows with the text: the POINTING LOSS explanation line must never be clipped; it never reaches into the tracking panel above it
        height: Math.min(Math.max(root.s.hud_mode==="FULL" ? 124 : (root.s.hud_mode==="MINIMAL" ? 32 : 68), hudMeasure.implicitHeight + 16),
                         trackingPanel.visible ? Math.max(60, parent.height - trackingPanel.height - 28) : parent.height - 20)
        radius: 4; color: "#b0102638"
        Text {
            id: hudText
            anchors.fill: parent; anchors.margins: 8
            text: root.f.hud_text || "NOT MATCHED"; wrapMode: Text.WordWrap; fontSizeMode: Text.Fit; minimumPixelSize: 8
            color: "#f4f8fb"; font.pixelSize: 13
        }
    }
    Rectangle {
        visible: root.s.hud_mode === "PAPER"
        anchors.left: parent.left; anchors.top: parent.top; anchors.margins: 10
        width: Math.min(parent.width - 20, 520); height: 28; radius: 3; color: "#b0102638"
        Text { anchors.fill: parent; anchors.margins: 6; text: root.f.hud_text || "Research Vessel II · NOT MATCHED"; color: "#f4f8fb"; font.pixelSize: 12 }
    }
    Rectangle {
        objectName: "windReadout"
        // below 364 px the box would lie over the selected-component label (top right): the label wins, the wind stays in the HUD strip / tooltip text
        visible: root.s.show_hud !== false && root.s.wind_known === true && !root.tinyView && (root.s.selected_component === "" || parent.height >= 364)
        anchors.right: parent.right; anchors.bottom: parent.bottom; anchors.rightMargin: 12; anchors.bottomMargin: 224
        width: 176; height: 62; radius: 6; color: "#c40f2433"; border.color: "#2f5568"
        Text {
            anchors.fill: parent; anchors.margins: 6; wrapMode: Text.WordWrap; font.pixelSize: 10; color: "#e3edf1"
            text: "TRUE WIND " + (root.s.wind_speed_m_s || 0).toFixed(1) + " m/s FROM " + (root.s.wind_from_deg || 0).toFixed(0) + "°"
                + "\nREL. BEARING (true wind) " + ((((root.s.wind_from_deg || 0) - (root.f.heading_deg || 0)) % 360 + 360) % 360).toFixed(0) + "°"
                + "\nROTOR " + (root.s.wind_rotor_rpm || 0).toFixed(0) + " rpm (representative)"
        }
    }
    Item {
        // HEADING INDICATOR: vessel heading, prescribed course target and TRUE LOS azimuth (NED).
        id: headingIndicator; objectName: "headingIndicator"
        visible: !root.s.preview && root.f.heading_deg !== undefined && root.s.show_hud !== false && !root.tinyView
        anchors.right: parent.right; anchors.bottom: parent.bottom; anchors.margins: 12
        width: 176; height: 206
        Rectangle { anchors.fill: parent; radius: 6; color: "#c40f2433"; border.color: "#2f5568" }
        Item {
            id: dial; x: 28; y: 8; width: 120; height: 120
            Rectangle { anchors.fill: parent; radius: 60; color: "transparent"; border.color: "#7fa3b3"; border.width: 1 }
            Repeater { model: 12
                Rectangle { x: 59.5; y: 1; width: 1; height: index % 3 === 0 ? 9 : 5; color: "#7fa3b3"; transform: Rotation { origin.x: .5; origin.y: 59; angle: index*30 } } }
            Text { x: 55; y: 10; text: "N"; color: "#cfe0e6"; font.pixelSize: 10 }
            Rectangle { // TRUE LOS azimuth (target-defined, world fixed)
                x: 59; y: 6; width: 2; height: 54; color: "#efc56a"; antialiasing: true
                transform: Rotation { origin.x: 1; origin.y: 54; angle: root.f.los_az_ned_deg || 0 } }
            Rectangle { // prescribed course target
                visible: root.s.course_target_deg !== null && root.s.course_target_deg !== undefined
                x: 55; y: 0; width: 10; height: 10; radius: 2; color: "transparent"; border.color: "#65d69a"; border.width: 2
                transform: Rotation { origin.x: 5; origin.y: 60; angle: root.s.course_target_deg || 0 } }
            Item { // vessel heading needle
                anchors.fill: parent
                rotation: root.f.heading_deg || 0
                Rectangle { x: 58; y: 14; width: 4; height: 46; radius: 2; color: "#e8f1f4"; antialiasing: true }
                Rectangle { x: 54; y: 12; width: 12; height: 12; rotation: 45; color: "#e8f1f4"; antialiasing: true }
            }
            Rectangle { x: 56; y: 56; width: 8; height: 8; radius: 4; color: "#1b3442"; border.color: "#e8f1f4" }
        }
        Text {
            x: 8; y: 132; width: 162; wrapMode: Text.WordWrap; font.pixelSize: 10; color: "#e3edf1"
            text: "HDG " + (root.f.heading_deg || 0).toFixed(1) + "°  r " + (root.f.yaw_rate_deg_s || 0).toFixed(2) + "°/s"
                + (root.s.course_target_deg !== null && root.s.course_target_deg !== undefined ? "\nCOURSE → " + root.s.course_target_deg.toFixed(1) + "° · " + (root.f.maneuver_phase || "") : "\n" + (root.f.maneuver_phase || "STRAIGHT"))
                + "\nLOS " + (root.f.los_az_ned_deg || 0).toFixed(1) + "° · AZ " + (root.f.antenna_az_body_deg || 0).toFixed(1) + "°"
                + (root.s.maneuver_type && root.s.maneuver_type !== "STRAIGHT" ? "\nPRESCRIBED HEADING" : "")
        }
    }
}
