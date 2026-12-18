// OCEAN LIFE fish: presentation-only. Smooth time-based tail/body undulation; far fish skip it (LOD).
VARYING vec3 vWorld;
VARYING float vDepthTint;
void MAIN()
{
    vec3 p = VERTEX;
    vec3 origin = MODEL_MATRIX[3].xyz;
    float d = length(CAMERA_POSITION - origin);
    float ph = fract(sin(dot(origin.xz, vec2(12.9898, 78.233))) * 43758.5453) * 6.2832;
    float lod = 1.0 - smoothstep(60.0, 110.0, d);
    float s = clamp(-p.x + 0.1, 0.0, 1.0);          // amplitude grows toward the tail
    float wave = sin(fishTime * (6.0 + 2.5 * swim) + ph - p.x * 4.0);
    p.z += 0.09 * s * s * wave * lod;
    p.y += 0.015 * s * sin(fishTime * 3.1 + ph) * lod;
    VERTEX = p;
    vWorld = (MODEL_MATRIX * vec4(p, 1.0)).xyz;
    vDepthTint = clamp(-vWorld.y / 10.0, 0.0, 0.35);
}
