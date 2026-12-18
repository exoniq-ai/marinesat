void MAIN() {
    vec3 p = VERTEX;
    vec2 d1 = vec2(cos(heading), sin(heading));
    vec2 d2 = vec2(cos(heading + 0.62), sin(heading + 0.62));
    vec2 d3 = vec2(cos(heading - 0.91), sin(heading - 0.91));
    p.y += 0.28 * hs * sin(dot(p.xz, d1) * 1.13 - time * 1.15);
    p.y += 0.12 * hs * sin(dot(p.xz, d2) * 2.58 - time * 1.70 + 1.7);
    p.y += 0.22 * hs * sin(dot(p.xz, d3) * 0.56 - time * 0.72 + 0.4);
    VERTEX = p;
}
