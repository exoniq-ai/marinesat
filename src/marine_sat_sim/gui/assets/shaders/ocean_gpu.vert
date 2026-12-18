// VISUAL SEA REPRESENTATION evaluated on the GPU; never a hydrodynamic input.
// Mirrors visualization/gpu_ocean.reference_surface_v2 (rows 0-2 = reference_surface).
// waveData rows:
//   0 recorded swell (amp, k, omega, phase)         vertical only, 35 % near the vessel
//   1 detail (amp, k, omega, phase)  2 detail (cos, sin, reach, q)
//   3 short  (amp, k, omega, phase)  4 short  (cos, sin, reach, q)
// Detail/short layers use Gerstner crest sharpening (horizontal displacement q*a*cos).
// Far field: the seeded detail fades with distance from the origin, so the recorded share is
// lifted 0.35 -> 1.0 over the longest detail reach (row 2, column 0) and the visual Hs stays
// ~Hs out to the horizon instead of decaying to 0.35 Hs. Near the vessel nothing changes.
// Inside the vessel footprint the visual sea is damped so it never pokes through the hull.
VARYING vec3 vWorld;
VARYING float vHeight;
VARYING vec3 vGeomNormal;
VARYING float vJacobian;
VARYING float vFoamJ;
VARYING float vFoamPast;
VARYING float vFoamOld;
VARYING vec2 vDisp;
VARYING float vHull;
VARYING float vAlong;

float halfBeam(float u)
{
    // Research Vessel II waterline half-beam (metres, fitted to the runtime mesh at y = 0).
    if (u < -3.0)
        return 3.82 - 0.039 * (-3.0 - u);
    float s = (u + 3.0) / 17.8;
    return 3.82 * sqrt(max(0.0, 1.0 - s * s));
}

float hullDistance(float u, float v)
{
    float hb = halfBeam(clamp(u, -15.4, 14.8));
    return max(abs(v) - hb, max(u - 14.8, -15.4 - u));
}

void MAIN()
{
    vec3 p = VERTEX;
    float x = p.x;
    float z = p.z;
    float cy = cos(vesselYaw);
    float sy = sin(vesselYaw);
    float du = x - vesselX;
    float dv = z - vesselZ;
    float u = du * cy + dv * sy;
    float v = -du * sy + dv * cy;
    float hull = hullDistance(u, v);
    // Footprint floor 0.10 kept on purpose (A2-01): the sea is world-fixed while the fixture hull
    // heaves several metres; a higher floor would only add visible water through the deck / under
    // the keel at the heave extremes and cannot keep the hull wet. That mismatch is labelled in the GUI.
    float damp = mix(0.10, 1.0, smoothstep(-1.8, -0.35, hull));

    float ch = cos(heading);
    float sh = sin(heading);
    float d = x * ch + z * sh;
    float h = 0.0;
    float s = 0.0;
    int n = int(recordedCount + 0.5);
    for (int i = 0; i < n; ++i) {
        vec4 c = texelFetch(waveData, ivec2(i, 0), 0);
        float ph = c.w - d * c.y + c.z * oceanTime;
        h += c.x * cos(ph);
        s += c.x * c.y * sin(ph);
    }
    float r = length(vec2(x, z));
    // Recorded share: 0.35 near the vessel, 1.0 where the seeded detail has faded (mirror: reference_surface_v2).
    float reachLong = max(texelFetch(waveData, ivec2(0, 2), 0).z, 1.0);
    float lift = mix(0.35, 1.0, smoothstep(0.15 * reachLong, 0.70 * reachLong, r));
    float y = lift * h;
    float nx = -lift * s * ch;
    float nz = -lift * s * sh;
    float ny = 1.0;
    float ox = 0.0;
    float oz = 0.0;
    float jf = 1.0;   // breaking indicator: detail layer + 35 % of the short layer (no ripple whitecaps)
    float jp = 1.0;   // the same indicator FOAM_AGE seconds earlier: where a crest broke recently (foam remnant)
    float jo = 1.0;   // FOAM_OLD seconds earlier: dissolving remnant (lace / scattered patches)
    const float FOAM_AGE = 1.2;
    const float FOAM_OLD = 2.8;
    for (int layer = 0; layer < 2; ++layer) {
        int row = layer == 0 ? 1 : 3;
        int m = int((layer == 0 ? detailCount : shortCount) + 0.5);
        for (int j = 0; j < m; ++j) {
            vec4 a = texelFetch(waveData, ivec2(j, row), 0);
            vec4 b = texelFetch(waveData, ivec2(j, row + 1), 0);
            float q = r / b.z;
            float q2 = q * q;
            float fade = 1.0 / (1.0 + q2 * q2);
            float psi = a.y * (x * b.x + z * b.y) - a.z * oceanTime + a.w;
            float sn = sin(psi);
            float cs = cos(psi);
            float wa = a.x * fade;
            y += wa * sn;
            ox += b.w * wa * cs * b.x;
            oz += b.w * wa * cs * b.y;
            float kwa = a.y * wa;
            nx -= kwa * cs * b.x;
            nz -= kwa * cs * b.y;
            ny -= b.w * kwa * sn;
            jf -= (layer == 0 ? 1.0 : 0.35) * b.w * kwa * sn;
            jp -= (layer == 0 ? 1.0 : 0.35) * b.w * kwa * sin(psi + a.z * FOAM_AGE);
            jo -= (layer == 0 ? 1.0 : 0.35) * b.w * kwa * sin(psi + a.z * FOAM_OLD);
        }
    }
    p.x += ox * damp;
    p.y = y * damp;
    p.z += oz * damp;
    VERTEX = p;
    vec3 nrm = normalize(vec3(nx * damp, mix(1.0, ny, damp), nz * damp));
    NORMAL = nrm;
    vGeomNormal = nrm;
    vHeight = y * damp;
    vJacobian = mix(1.0, ny, damp);
    vFoamJ = mix(1.0, jf, damp);
    vFoamPast = mix(1.0, jp, damp);
    vFoamOld = mix(1.0, jo, damp);
    vDisp = vec2(ox, oz) * damp;   // Gerstner horizontal displacement: surface detail rides the water particles
    vHull = hull;
    vAlong = u;
    vWorld = (MODEL_MATRIX * vec4(p, 1.0)).xyz;
}
