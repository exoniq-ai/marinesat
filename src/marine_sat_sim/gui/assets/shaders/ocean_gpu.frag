// Engineering water appearance. VISUAL ONLY.
// Whitecaps: crest Jacobian below a threshold calibrated to the Monahan whitecap fraction of
// the sea state (visualization/gpu_ocean.calibrate_foam; none below W = 5e-4, i.e. CALM), patches
// shaped along the WAVE crest lines (heading), drifting / streaked along the WIND (windDir), bound
// to the displaced surface (no billboards, no volume). Wind streaks only when the Monahan fraction
// of the sea state exceeds 1.5 % (HIGHEST). Contact foam: a thin band at the hull waterline whose
// level comes from the recorded sea state and bow motion. No navigation wake here.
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

// Pseudo-random hash written for MarineSat (see docs/SHADER_PROVENANCE.md): a two-lane 32-bit integer
// multiply / xorshift mixer. The constants were drawn from a seeded generator and kept for the best
// avalanche over 2 x 32 input bits (work record: hash_design.py in the provenance note).
uint msHash(uvec2 q)
{
    uint a = q.x * 0x9c7d3befu;
    a ^= a >> 13;
    a += q.y * 0xc3c14963u;
    a ^= a >> 14;
    a *= 0x4b2dd079u;
    a ^= a >> 13;
    a *= 0x63b19cbfu;
    a ^= a >> 15;
    return a;
}

// Lattice value in [0, 1): p holds integer-valued coordinates (the caller passes floor() results).
float hash12(vec2 p)
{
    return float(msHash(uvec2(ivec2(p))) >> 8) * (1.0 / 16777216.0);
}

float vnoise(vec2 p)
{
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 w = f * f * (3.0 - 2.0 * f);
    float a = hash12(i);
    float b = hash12(i + vec2(1.0, 0.0));
    float c = hash12(i + vec2(0.0, 1.0));
    float d = hash12(i + vec2(1.0, 1.0));
    return mix(mix(a, b, w.x), mix(c, d, w.x), w.y);
}

float fbm(vec2 p)
{
    float s = 0.0;
    float amp = 0.5;
    for (int i = 0; i < 4; ++i) {
        s += amp * vnoise(p);
        p = p * 2.03 + vec2(17.1, 9.2);
        amp *= 0.5;
    }
    return s;
}

void MAIN()
{
    vec3 g = normalize(vGeomNormal);
    float dist = length(vWorld.xz - vec2(vesselX, vesselZ));
    float far = clamp((dist - 260.0) / 2200.0, 0.0, 1.0);

    // Wind frame (drift, ripples, streaks): along = downwind, across = across the wind.
    vec2 wd = vec2(cos(windDir), sin(windDir));
    // Wave frame (whitecap patch shape): alongWave = propagation, acrossWave = along the crest lines.
    // Wind and waves need not be aligned (default project: wind toward 45 deg, waves 0 deg).
    vec2 hd = vec2(cos(heading), sin(heading));
    // Surface-attached coordinates: the Gerstner horizontal displacement is removed so every
    // texture / noise detail moves WITH the water (not a map painted under moving geometry),
    // and short ripples drift downwind at a representative phase speed.
    vec2 w = vWorld.xz - vDisp;
    vec2 ride = wd * oceanTime * 0.55;
    float along = dot(w, wd);
    float across = dot(w, vec2(-wd.y, wd.x));
    float alongWave = dot(w, hd);
    float acrossWave = dot(w, vec2(-hd.y, hd.x));

    // Two-scale tangent-space detail, rotated against each other to break repetition.
    vec2 w1 = w - ride;
    vec2 uv1 = vec2(w1.x * 0.083 + 0.11 * sin(w1.y * 0.0073 + 0.6), w1.y * 0.079 + 0.11 * sin(w1.x * 0.0061 + 1.3));
    vec2 uv2 = mat2(0.77, -0.64, 0.64, 0.77) * (w - 0.6 * ride) * 0.027 + vec2(oceanTime * 0.011, -oceanTime * 0.007);
    vec3 d1 = texture(waterNormal, uv1).xyz * 2.0 - 1.0;
    vec3 d2 = texture(waterNormal, uv2).xyz * 2.0 - 1.0;
    vec2 detail = d1.xy * 0.62 + d2.xy * 0.38;
    vec3 t = normalize(vec3(1.0, 0.0, 0.0) - g * g.x);
    vec3 b = normalize(cross(t, g));
    float strength = normalStrength * (1.0 - 0.75 * far);
    vec3 nWater = normalize(g + strength * (detail.x * t + detail.y * b));

    vec3 view = normalize(VIEW_VECTOR);
    float ndv = clamp(dot(nWater, view), 0.0, 1.0);

    // Body colour: deep blue-green, slightly lifted toward the viewer (looking down into water).
    vec3 deep = vec3(0.006, 0.030, 0.046);
    vec3 body = vec3(0.012, 0.060, 0.074);
    vec3 rgb = mix(deep, body, pow(ndv, 0.7));
    rgb = mix(rgb, vec3(0.040, 0.115, 0.165), far * 0.55);
    float crest = clamp(vHeight / (0.55 * hs + 0.05), 0.0, 1.0);
    // Scale cue without cinematic lighting: troughs slightly darker, crests slightly lighter.
    float relief = clamp(0.5 + 0.5 * vHeight / (0.6 * hs + 0.05), 0.0, 1.0);
    rgb *= mix(0.82, 1.10, relief);

    float foam = 0.0;
    float foamWhite = 0.0;
    if (foamEnabled > 0.5) {
        // CREST FOAM. Surface-bound: the breaking indicator of the displaced wave field (threshold
        // calibrated to the Monahan whitecap fraction) and the same indicator 1.2 s / 2.8 s earlier.
        // Foam potential f: 1 on an actively breaking crest, fading through the remnant behind it
        // (crest forms -> whitecap -> fragments -> remnant spreads -> dissolves).
        // Breaking DEPTH (how far below the calibrated threshold), not a binary mask: the patch edge is
        // lace, the body porous, only the strongest breaking a dense white core.
        float core = smoothstep(foamThreshold + 0.006, foamThreshold - 0.05, vFoamJ) * step(0.0, vHeight);
        float past = smoothstep(foamThreshold + 0.014, foamThreshold - 0.06, vFoamPast);
        float old = smoothstep(foamThreshold + 0.022, foamThreshold - 0.05, vFoamOld);
        float f = max(core, max(0.62 * past, 0.34 * old));
        // Patch shape: elongated along the WAVE crest line, broken into separate patches (never one band).
        float b1 = fbm(vec2(alongWave * 0.85, acrossWave * 0.20) + vec2(oceanTime * 0.32, 0.0));
        float shape = smoothstep(0.22, 0.52, b1 * 0.85 + 0.12 + 0.38 * f);
        f *= shape;
        // Waterline contact foam around the hull (outside the footprint only): the same aerated structure,
        // its potential decaying away from the hull and broken along the waterline.
        float band = 0.30 + 1.10 * contactLevel;
        float edge = (1.0 - smoothstep(0.0, band, vHull)) * smoothstep(-0.35, 0.0, vHull);
        float n3 = fbm(vec2(vAlong * 0.85, vHull * 2.4) + vec2(oceanTime * 0.55, 1.3));
        f = max(f, contactLevel * edge * (0.55 + 0.80 * n3));
        // Internal structure, all riding the surface (w includes the displacement) and drifting downwind.
        vec2 drift = wd * oceanTime * 0.35;
        float lod = 1.0 - clamp((dist - 40.0) / 220.0, 0.0, 1.0);        // micro detail fades with distance
        float cells = fbm(w * 1.7 - drift);                                // bubble clusters (~0.6 m)
        float fine = mix(0.5, fbm(w * 5.5 - drift * 1.4), lod);           // bubbles / filaments (~0.2 m)
        float ridge = 1.0 - abs(2.0 * fine - 1.0);                        // thin filaments
        float ec = max(fwidth(cells), 1e-3);
        float ef = max(fwidth(ridge), 1e-3);
        // dense white core: nearly closed, bubble-textured
        float dense = smoothstep(0.62, 0.84, f) * (0.68 + 0.32 * fine);
        // porous region: holes open where the cell noise is low; holes grow as f decays
        float holeThr = mix(0.60, 0.30, clamp(f, 0.0, 1.0));
        float porous = smoothstep(0.14, 0.62, f) * smoothstep(holeThr - ec, holeThr + ec, cells);
        // lace edge: filaments only, water visible between them
        float laceThr = mix(0.90, 0.70, clamp(f / 0.5, 0.0, 1.0));
        float lace = smoothstep(0.02, 0.25, f) * smoothstep(laceThr - ef, laceThr + ef, ridge) * smoothstep(0.26, 0.50, cells);
        float caps = max(dense, max(porous * (0.72 + 0.28 * fine), 0.70 * lace));
        // Old wind streaks (HIGHEST seas only): thin lines along the wind. Gate on the Monahan
        // whitecap fraction of the sea state, W = 3.84e-6 * U_eq^3.41 with U_eq = sqrt(Hs / 0.0246)
        // (gpu_ocean.sea_targets): open above W = 1.5 % (HIGHEST 2.3 %), closed at ROUGH (1.0 %).
        float monahan = 3.84e-6 * pow(max(hs, 0.0) / 0.0246, 1.705);
        float streakGate = smoothstep(0.012, 0.018, monahan);
        float n2 = fbm(vec2(along * 0.045, across * 0.85) + vec2(oceanTime * 0.04, 3.7));
        float e3 = max(fwidth(n2), 1e-3);
        float streak = streakLevel * streakGate * smoothstep(0.76 - e3, 0.76 + e3, n2) * 0.22 * (1.0 - clamp(dist / 160.0, 0.0, 1.0));
        foam = clamp(max(caps, streak), 0.0, 1.0) * (1.0 - far);
        // Whiteness: aerated core bright, porous region lighter, lace edges semi-transparent (water shows through).
        foamWhite = mix(0.42, 0.90, smoothstep(0.15, 1.0, caps));
    }

    // Foam shading: lit by the sky, slightly darker in troughs and on the shadowed crest back (relief).
    vec3 foamColor = (vec3(0.86, 0.90, 0.91) * (0.86 + 0.14 * relief)) * foamWhite + rgb * (1.0 - foamWhite) * 0.35;
    // Transparency (Fresnel-like): looking steeply down transmits ~30 %, grazing views are opaque; foam is opaque.
    float alpha = max(mix(0.52, 1.0, pow(1.0 - ndv, 1.6)), foam);
    BASE_COLOR = vec4(clamp(mix(rgb, foamColor, foam), 0.0, 1.0), alpha);
    // Tiny forward scatter on grazing crests only (no glow).
    EMISSIVE_COLOR = vec3(0.0012, 0.0080, 0.0070) * crest * (1.0 - ndv) * (1.0 - foam);
    NORMAL = normalize(mix(nWater, g, foam * 0.6));
    ROUGHNESS = mix(0.14 + 0.06 * far, 0.80, foam);
    METALNESS = 0.0;
    SPECULAR_AMOUNT = mix(0.55, 0.20, foam);
}
