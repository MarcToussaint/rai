//*** THIS IS AUTO-GENERATED USING ./catShaders.sh ***
#pragma once
#include <string>
//=============================
const std::string objVS = R"(
#version 330 core

layout(location = 0) in vec3 vertexPosition_M;
layout(location = 1) in vec4 vertexColor;
layout(location = 2) in vec3 vertexNormal_M;

out vec4 objColor;
out vec3 objNormal_W;
out vec4 objPosition_W;
out vec4 shadowCoord;

uniform mat4 Projection_W;
uniform mat4 ModelT_WM;
uniform mat4 ShadowProjection_W;

void main() {
  objPosition_W = ModelT_WM * vec4(vertexPosition_M, 1);
  objNormal_W = (ModelT_WM * vec4(vertexNormal_M, 0)).xyz; // Only correct if ModelMatrix does not scale the model ! Use its inverse transpose if not.

  gl_Position = Projection_W * objPosition_W;
  shadowCoord = ShadowProjection_W * objPosition_W;

  objColor = vertexColor;
}

)";
//=============================
const std::string objFS = R"(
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
)";
//=============================
const std::string tensorFS = R"(
#version 330 core

const float AmbientPower = .5f;
const float LightPower = .4f;
const vec3 LightColor = vec3(1, 1., 1.);
const float SpecularPower = .2f;
const vec3 SpecularColor = vec3(1, 1, 1);
const float SpecularNarrow = 20.f;

in vec4 objColor;
in vec3 eyePosition_M;
in vec4 objPosition_W;
in vec3 surfacePoint_M;

layout(location = 0) out vec4 color;

uniform mat4 ModelT_WM;
uniform vec3 ModelScale;
uniform vec3 lightDirection_C[2];
uniform int numLights;
uniform int useShadow;
uniform sampler2DShadow shadowMap;
uniform vec4 flatColor;
uniform sampler3D tensorTexture;

vec3 calculate_normal(in vec3 p){
  const vec3 small_step = vec3(0.001, 0.0, 0.0);	

  float gradient_x = texture(tensorTexture, p + small_step.xyy).r - texture(tensorTexture, p - small_step.xyy).r;
  float gradient_y = texture(tensorTexture, p + small_step.yxy).r - texture(tensorTexture, p - small_step.yxy).r;
  float gradient_z = texture(tensorTexture, p + small_step.yyx).r - texture(tensorTexture, p - small_step.yyx).r;

  vec3 normal = vec3(gradient_x, gradient_y, gradient_z);

  return normalize(normal);
}

void main(){
  //all in model coordinates:
  vec3 step_pos = surfacePoint_M;
  vec3 step_direction = normalize(surfacePoint_M - eyePosition_M);
  vec3 step_delta = .001 * step_direction; //(1.415/steps) * step_direction * ModelScale;

  float weight = .2;
  float density = 0.;
  vec3 normal = vec3(0,0,0);
  for(int i=0;i<=1000;i++){
    vec3 tensor_coord = step_pos/ModelScale;
    if(tensor_coord.x>=-.5 && tensor_coord.x<=.5 && tensor_coord.y>=-.5 && tensor_coord.y<=.5 && tensor_coord.z>=-.5 && tensor_coord.z<=.5){
      float d = texture(tensorTexture, tensor_coord+.5).r;
      vec3 n = calculate_normal(tensor_coord+.5);
      if(d<0.) d=0;
      if(d>1.) d=1.;
      //d = d*d;
      density += weight*d;
      normal += d * n;
      if(density>=1.) break;
    }else{
      if(i>10) break; //might need several steps to be inside
    }
    step_pos += step_delta;
  }

  //vec3 eyeDirection_M = normalize(eyePosition_M - surfacePoint_M);
  //normal = normalize(normal);
  vec3 lightDirection = normalize(vec3(1.,0,0));
  float cosTheta = clamp(abs(dot(normal, lightDirection)), 0.f, 1.f);

  color = flatColor;
  color.a = density;
  //float rgb = 1.; //flatColor.rgb; //objColor.rgb; // + .5*cosTheta;
  //color = vec4(rgb, rgb, rgb, density);
}


)";
//=============================
const std::string tensorVS = R"(
#version 330 core

layout(location = 0) in vec3 vertexPosition_M;
layout(location = 1) in vec4 vertexColor;
layout(location = 2) in vec3 vertexNormal_M;

out vec4 objColor;
out vec3 eyePosition_M;
out vec4 objPosition_W;
out vec3 surfacePoint_M;

uniform vec3 eyePosition_W;
uniform mat4 Projection_W;
uniform mat4 ModelT_WM;
uniform vec3 ModelScale;

void main() {
  objPosition_W = ModelT_WM * vec4(vertexPosition_M, 1);

  gl_Position =  Projection_W * objPosition_W;

  eyePosition_M = (inverse(ModelT_WM) * vec4(eyePosition_W, 1)).xyz;

  objColor = vertexColor;
  surfacePoint_M = vertexPosition_M;
}
)";
//=============================
const std::string markerVS = R"(
#version 330 core

layout(location = 0) in vec3 vertexPosition_M;
layout(location = 1) in vec4 vertexColor;
layout(location = 2) in vec3 vertexNormal_M;

out vec4 objColor;

uniform mat4 Projection_W;
uniform mat4 ModelT_WM;

void main() {
  gl_Position =  Projection_W * ModelT_WM * vec4(vertexPosition_M, 1);
  gl_PointSize = 4.;
  objColor = vertexColor;
}

)";
//=============================
const std::string markerFS = R"(
#version 330 core

layout(location = 0) out vec4 color;

in vec4 objColor;
uniform vec4 flatColor;

void main() {
  if(flatColor[3]>0.){
    color.rgb = .75 * flatColor.rgb + .25;
    color.a = 1.;
    return;
  }

  color.rgb = .5 * objColor.rgb + .25;
  color.a = objColor.a;
}
)";
//=============================
const std::string shadowVS = R"(
#version 330 core

layout(location = 0) in vec3 vertexPosition_M;

uniform mat4 ShadowProjection_W;
uniform mat4 ModelT_WM;

void main() {
  gl_Position = ShadowProjection_W * ModelT_WM * vec4(vertexPosition_M, 1);
}
)";
//=============================
const std::string shadowFS = R"(
#version 330 core

layout(location = 0) out float fragmentdepth;


void main() {
  fragmentdepth = gl_FragCoord.z;
}
)";
//=============================
const std::string textVS = R"(
#version 330 core
layout (location = 0) in vec4 vertex; // <vec2 pos, vec2 tex>
out vec2 TexCoords;

uniform mat4 projection;

void main()
{
    gl_Position = projection * vec4(vertex.xy, 0.0, 1.0);
    TexCoords = vertex.zw;
})";
//=============================
const std::string textFS = R"(
#version 330 core
in vec2 TexCoords;
out vec4 color;

uniform sampler2D text;
uniform vec3 textColor;
uniform int useTexColor;

void main()
{    
  if(useTexColor==1){
    color = texture(text, TexCoords);
  }else{
    vec4 sampled = vec4(1.0, 1.0, 1.0, texture(text, TexCoords).r);
    color = vec4(textColor, 1.0) * sampled;
  }
}
)";
//=============================
