// OCEAN LIFE fish: presentation-only. Smooth time-based tail/body undulation; far fish skip it (LOD).
VARYING vec3 vWorld;
VARYING float vDepthTint;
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

void MAIN()
{
    vec3 p = VERTEX;
    vec3 origin = MODEL_MATRIX[3].xyz;
    float d = length(CAMERA_POSITION - origin);
    float ph = float(msHash(floatBitsToUint(origin.xz)) >> 8) * (6.2832 / 16777216.0);
    float lod = 1.0 - smoothstep(60.0, 110.0, d);
    float s = clamp(-p.x + 0.1, 0.0, 1.0);          // amplitude grows toward the tail
    float wave = sin(fishTime * (6.0 + 2.5 * swim) + ph - p.x * 4.0);
    p.z += 0.09 * s * s * wave * lod;
    p.y += 0.015 * s * sin(fishTime * 3.1 + ph) * lod;
    VERTEX = p;
    vWorld = (MODEL_MATRIX * vec4(p, 1.0)).xyz;
    vDepthTint = clamp(-vWorld.y / 10.0, 0.0, 0.35);
}
