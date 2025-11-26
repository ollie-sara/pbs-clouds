Shader "Custom/SimpleVolumeURP"
{
    Properties
    {
        _DensityTex ("Density Texture", 3D) = "white" {}
        _Color ("Color", Color) = (1,1,1,1)
        _StepSize ("Step Size", Range(0.001, 0.1)) = 0.01
        _DensityMultiplier ("Density Multiplier", Float) = 10.0
    }
    SubShader
    {
        Tags { "RenderType"="Transparent" "Queue"="Transparent" "RenderPipeline" = "UniversalPipeline" }
        Blend SrcAlpha OneMinusSrcAlpha
        Cull Front 
        ZWrite Off

        Pass
        {
            HLSLPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            
            // Core URP Library
            #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

            struct appdata
            {
                float4 vertex : POSITION;
            };

            struct v2f
            {
                float4 pos : SV_POSITION;
                float3 localPos : TEXCOORD0;
                float3 worldPos : TEXCOORD1;
            };

            // URP Texture Definitions
            TEXTURE3D(_DensityTex);
            SAMPLER(sampler_DensityTex);
            
            float4 _Color;
            float _StepSize;
            float _DensityMultiplier;

            v2f vert (appdata v)
            {
                v2f o;
                // URP specific transform
                VertexPositionInputs vertexInput = GetVertexPositionInputs(v.vertex.xyz);
                o.pos = vertexInput.positionCS;
                o.worldPos = vertexInput.positionWS;
                o.localPos = v.vertex.xyz; 
                return o;
            }

            // AABB Intersection
            bool RayBoxIntersection(float3 rayOrigin, float3 rayDir, float3 boxMin, float3 boxMax, out float tNear, out float tFar)
            {
                float3 invDir = 1.0 / rayDir;
                float3 tMin = (boxMin - rayOrigin) * invDir;
                float3 tMax = (boxMax - rayOrigin) * invDir;
                float3 t1 = min(tMin, tMax);
                float3 t2 = max(tMin, tMax);
                tNear = max(max(t1.x, t1.y), t1.z);
                tFar = min(min(t2.x, t2.y), t2.z);
                return tNear <= tFar && tFar > 0;
            }

            half4 frag (v2f i) : SV_Target
            {
                float3 viewDir = normalize(i.worldPos - _WorldSpaceCameraPos);
                
                // Transform view ray to Object Space
                float3 rayOrigin = TransformWorldToObject(float4(_WorldSpaceCameraPos, 1.0)).xyz;
                float3 rayDir = normalize(TransformWorldToObjectDir(viewDir));

                // Cube bounds in Object Space
                float tNear, tFar;
                if (!RayBoxIntersection(rayOrigin, rayDir, float3(-0.5,-0.5,-0.5), float3(0.5,0.5,0.5), tNear, tFar))
                    discard;

                tNear = max(tNear, 0.0);
                float3 currentPos = rayOrigin + rayDir * tNear;
                float totalDensity = 0;
                
                // Safety limiter for loops
                int steps = (int)((tFar - tNear) / _StepSize);
                steps = min(steps, 256); 
                
                for(int k=0; k<steps; k++)
                {
                    float3 uvw = currentPos + 0.5;
                    
                    // URP Sampling
                    float d = SAMPLE_TEXTURE3D(_DensityTex, sampler_DensityTex, uvw).r;
                    totalDensity += d * _StepSize * _DensityMultiplier;

                    if(totalDensity > 1.0) break;

                    currentPos += rayDir * _StepSize;
                }

                return half4(_Color.rgb, saturate(totalDensity));
            }
            ENDHLSL
        }
    }
}