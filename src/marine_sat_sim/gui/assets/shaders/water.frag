void MAIN() {
    float ndv = abs(dot(normalize(NORMAL), normalize(VIEW_VECTOR)));
    float fres = pow(1.0 - clamp(ndv, 0.0, 1.0), 3.0);
    vec3 deep = vec3(0.02, 0.09, 0.12);
    vec3 shallow = vec3(0.10, 0.28, 0.32);
    BASE_COLOR = vec4(mix(deep, shallow, fres * 0.55 + 0.12), 0.96);
    ROUGHNESS = 0.08 + 0.08 * (1.0 - fres);
    METALNESS = 0.0;
    SPECULAR_AMOUNT = 1.0;
}
