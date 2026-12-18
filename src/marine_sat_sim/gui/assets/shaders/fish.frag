// OCEAN LIFE fish: colour sinks toward the water body with depth (absorption cue), matte, no glow.
VARYING vec3 vWorld;
VARYING float vDepthTint;
void MAIN()
{
    vec3 water = vec3(0.012, 0.060, 0.074);
    vec3 body = mix(fishColor.rgb, water, vDepthTint);
    // counter-shading: lighter belly, darker back
    float belly = clamp(0.5 - 0.5 * NORMAL.y, 0.0, 1.0);
    body = mix(body * 0.72, body * 1.12, belly);
    BASE_COLOR = vec4(body, 1.0);
    ROUGHNESS = 0.55;
    METALNESS = 0.0;
    SPECULAR_AMOUNT = 0.25;
}
