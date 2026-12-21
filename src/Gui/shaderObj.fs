#version 330 core

const float AmbientPower = .3f;
const float LightPower = .6f;
const vec3 LightColor = vec3(1, 1., 1.);
const float SpecularPower = .4f;
const vec3 SpecularColor = vec3(1, 1, 1);
const float SpecularNarrow = 50.f;

in vec4 objColor;
in vec3 objNormal_W;
in vec4 objPosition_W;
in vec4 shadowCoord;

layout(location = 0) out vec4 color;

uniform vec3 eyePosition_W;
uniform vec3 lightDirection_W[2];
uniform int numLights;
uniform int useShadow;
uniform sampler2DShadow shadowMap;
uniform int textureDim;
uniform sampler2D textureImage;
uniform vec4 flatColor;

void main() {
  if(flatColor[3]>0.){
    color = flatColor;
    return;
  }

  vec3 objRgb = objColor.rgb;

  if(textureDim>0){
    objRgb = texture( textureImage, objColor.xy ).rgb;
  }

  vec3 rgb = AmbientPower * objRgb;

  vec3 eyeDirection_W = normalize(eyePosition_W - objPosition_W.xyz);
  vec3 N = normalize(objNormal_W);

  for(int i=0; i<numLights; i++) {
    // Distance to the light
    //float distance = length( lightPosition_W - objPosition_W );

    //diffuse: alignment of object-normal and obj->light
    float cosTheta = clamp(dot(N, lightDirection_W[i]), 0.f, 1.f);

    //specular: alignment of obj->eye and obj->reflectedLight directions
    vec3 reflectedLightDirection_W = reflect(-lightDirection_W[i], N);
    float cosAlpha = clamp(dot(eyeDirection_W, reflectedLightDirection_W), 0.f, 1.f);

    float bias = 0.001;
    float visibility = 1.;
    if(i==0 && useShadow>0){
      //PCF: 3x3 grid of (hardware bilinear) depth comparisons, one texel apart
      vec2 texel = 1.0/vec2(textureSize(shadowMap, 0));
      float z = (shadowCoord.z-bias)/shadowCoord.w;
      float lit = 0.;
      for(int x=-1; x<=1; x++) for(int y=-1; y<=1; y++)
        lit += texture(shadowMap, vec3(shadowCoord.xy + vec2(x,y)*texel, z));
      visibility = lit/9.;
    }

    rgb = rgb +
          visibility * objRgb * LightColor * LightPower * cosTheta +
          visibility * SpecularColor * SpecularPower * pow(cosAlpha, SpecularNarrow);
  }

  color.rgb = rgb;
  color.a = objColor.a;
  //  color.a = 1.;
}
