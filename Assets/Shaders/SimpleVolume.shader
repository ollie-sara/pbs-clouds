Shader "Custom/SimpleVolume"
{
    Properties
    {
        _MainTex ("Density Texture", 3D) = "" {}
        _Color ("Color", Color) = (1,1,1,1)
        _StepSize ("Step Size", Range(0.001, 0.1)) = 0.01
        _DensityMultiplier ("Density Multiplier", Range(0, 10)) = 1.0
    }
    SubShader
    {
        Tags { "Queue" = "Transparent" "RenderType" = "Transparent" }
        Blend SrcAlpha OneMinusSrcAlpha
        ZWrite Off
        Cull Back 

        Pass
        {
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma target 3.5 
            
            #include "UnityCG.cginc"

            struct appdata
            {
                float4 vertex : POSITION;
            };

            struct v2f
            {
                float4 vertex : SV_POSITION;
                float3 objPos : TEXCOORD0; // Position in Object Space (-0.5 to 0.5)
                float3 viewPos : TEXCOORD1; // Camera in Object Space
            };

            sampler3D _MainTex;
            float4 _Color;
            float _StepSize;
            float _DensityMultiplier;

            // Simple Ray-Box Intersection (Box is -0.5 to 0.5)
            bool RayBoxIntersection(float3 rayOrigin, float3 rayDir, out float tNear, out float tFar)
            {
                float3 invDir = 1.0 / rayDir;
                float3 t0 = (-0.5 - rayOrigin) * invDir;
                float3 t1 = (0.5 - rayOrigin) * invDir;
                float3 tmin = min(t0, t1);
                float3 tmax = max(t0, t1);
                
                tNear = max(max(tmin.x, tmin.y), tmin.z);
                tFar = min(min(tmax.x, tmax.y), tmax.z);

                return tFar >= tNear && tFar > 0;
            }

            v2f vert (appdata v)
            {
                v2f o;
                o.vertex = UnityObjectToClipPos(v.vertex);
                o.objPos = v.vertex.xyz;
                // Transform Camera World Pos -> Object Local Pos
                o.viewPos = mul(unity_WorldToObject, float4(_WorldSpaceCameraPos, 1.0)).xyz;
                return o;
            }

            fixed4 frag (v2f i) : SV_Target
            {
                float3 rayDir = normalize(i.objPos - i.viewPos);
                float3 startPos = i.viewPos;

                // 1. Check if we hit the box
                float tNear, tFar;
                if (!RayBoxIntersection(startPos, rayDir, tNear, tFar))
                    discard;

                // 2. Clamp start to the box surface if we are outside
                float tStart = max(tNear, 0.0);
                float3 currentPos = startPos + rayDir * tStart;
                
                float totalDensity = 0;
                
                // 3. Raymarch
                // The [loop] attribute forces the compiler NOT to unroll this.
                // This fixes the "unable to unroll" error.
                [loop] 
                for (int j = 0; j < 256; j++)
                {
                    // If we exit the back of the box, stop.
                    float distTraveled = tStart + j * _StepSize;
                    if (distTraveled > tFar) break;
                    
                    // Sample texture at (0..1)
                    // We use tex3Dlod with w=0 to fix the "gradient" error.
                    float3 uvw = currentPos + 0.5;
                    float d = tex3Dlod(_MainTex, float4(uvw, 0)).r;
                    
                    totalDensity += d * _StepSize * _DensityMultiplier;

                    // Simple early exit if opaque
                    if (totalDensity >= 1.0) 
                    {
                        totalDensity = 1.0;
                        break;
                    }

                    currentPos += rayDir * _StepSize;
                }

                return float4(_Color.rgb, totalDensity);
            }
            ENDCG
        }
    }
}