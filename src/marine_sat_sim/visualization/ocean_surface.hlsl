// PARAMETER_LINKED_VISUAL_OCEAN WATER_CONTACT_20260924. Not the scientific wave realization or CFD.
struct OceanNoise {
    // Pseudo-random lattice value in [0,1) written for MarineSat (docs/SHADER_PROVENANCE.md): two-lane 32-bit
    // integer multiply / xorshift mixer; v holds integer-valued coordinates (callers pass floor() results).
    float hash(float2 v) {
        uint2 q=(uint2)(int2)v;
        uint a=q.x*0x9c7d3befu;
        a^=a>>13;
        a+=q.y*0xc3c14963u;
        a^=a>>14;
        a*=0x4b2dd079u;
        a^=a>>13;
        a*=0x63b19cbfu;
        a^=a>>15;
        return (a>>8)*(1.0/16777216.0);
    }
    float value(float2 v) {
        float2 i=floor(v),f=frac(v);f=f*f*(3.-2.*f);
        return lerp(lerp(hash(i),hash(i+float2(1,0)),f.x),lerp(hash(i+float2(0,1)),hash(i+1),f.x),f.y);
    }
    float fbm(float2 v) {return value(v)*0.57+value(v*2.13+7.1)*0.28+value(v*4.71-3.2)*0.15;}
};
OceanNoise N;
float2 p = Position.xy * 0.01;
float h = 0; float2 slope = 0;
float period = max(Tp, 2.0);
float wavelength = 9.81 * period * period / 6.2831853;
float weights[6] = {0.62,0.36,0.22,0.12,0.06,0.03};
float scales[6] = {1.0,0.51,0.23,0.10,0.043,0.019};
float angles[6] = {0.0,0.38,-0.51,0.84,-0.74,1.2};
for(int i=0;i<6;i++) {
    float theta = Heading + angles[i]; float2 dir=float2(cos(theta),sin(theta));
    float k=6.2831853/(wavelength*scales[i]);
    float a=Hs*0.47*weights[i];
    float phase=dot(p,dir)*k-sqrt(9.81*k)*Seconds+i*2.173;
    h+=a*sin(phase); slope+=a*k*cos(phase)*dir;
}
float2 rel=p-Ship.xy;
float2 q=float2(rel.x*cos(Yaw)+rel.y*sin(Yaw),-rel.x*sin(Yaw)+rel.y*cos(Yaw));
float halfL=max(Length*0.5,1); float halfB=max(Beam*0.5,0.5);
float speed=saturate(Speed/7.0);
float behind=max(0,-q.x-halfL); float tail=step(q.x,-halfL);
float adv=Seconds*max(Speed,0.2);
float noise=N.fbm(float2(q.x+adv,q.y)*0.85);
float fade=exp(-behind/max(42.,Speed*52.));
float centre=exp(-pow(q.y/(1.6+behind*0.065),2))*tail*fade;
float divergent=exp(-pow((abs(q.y)-behind*0.354)/(0.9+behind*0.018),2))*tail*fade;
float width=halfB*sqrt(saturate(1-pow(q.x/halfL,2)));
float side=exp(-pow((abs(q.y)-width-0.35)/1.35,2))*step(abs(q.x),halfL)*0.9;
float bow=exp(-pow((q.x-halfL)/3.8,2)-pow(q.y/3.0,2));
float foam=saturate((centre*1.35+divergent*1.05+side+bow)*speed*smoothstep(0.18,0.55,noise));
float bowHeight=0.32*speed*bow;
h+=bowHeight+0.12*speed*divergent*sin(behind*2.-adv);
// Small ripples are shaded rather than represented by dense CPU geometry.
float2 micro=p*3.3+float2(Seconds*.4,-Seconds*.3);
float ripple=N.value(micro);
float attenuation=exp(-length(Position-Camera)*0.01/90.);
slope+=float2(N.value(micro+float2(.1,0))-ripple,N.value(micro+float2(0,.1))-ripple)*0.35*attenuation;
float3 normal=normalize(float3(-slope,1.));
if(Mode<0.5) return float3(0,0,h*100.);
if(Mode<1.5) return normal;
if(Mode<2.5) {
    float3 deep=float3(0.009,0.039,0.064);
    float3 crest=float3(0.019,0.09,0.115);
    return lerp(lerp(deep,crest,saturate(0.5+h/max(Hs,0.1)*0.4)),float3(0.52,0.66,0.70),foam);
}
if(Mode<3.5) return float3(lerp(0.20+0.07*noise,0.62,foam),0,0);
return float3(foam,foam,foam);
