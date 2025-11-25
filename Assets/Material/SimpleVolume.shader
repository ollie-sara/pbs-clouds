Shader "Custom/SimpleVolume"
{
    Properties
    {
        _MainTex ("Density Texture", 3D) = "" {}
        _Color ("Color", Color) = (1,1,1,1)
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
            // Upgrading to 5.0 gives us better loop handling on DX11/Modern GPUs
            #pragma target 5.0  
            
            #include "UnityCG.cginc"

            struct appdata { float4 vertex : POSITION; };
            struct v2f { 
                float4 vertex : SV_POSITION; 
                float3 objPos : TEXCOORD0; 
                float3 viewPos : TEXCOORD1; 
            };

            sampler3D _MainTex;
            float4 _Color;

            v2f vert (appdata v)
            {
                v2f o;
                o.vertex = UnityObjectToClipPos(v.vertex);
                o.objPos = v.vertex.xyz; // Object space -0.5 to 0.5
                o.viewPos = mul(unity_WorldToObject, float4(_WorldSpaceCameraPos, 1.0)).xyz;
                return o;
            }

            fixed4 frag (v2f i) : SV_Target
            {
                float3 rayDir = normalize(i.objPos - i.viewPos);
                
                // --- SIMPLIFIED BOX INTERSECTION ---
                // Box is Axis Aligned from -0.5 to 0.5
                // We calculate entry (dstA) and exit (dstB) distances
                float3 t0 = (-0.5 - i.viewPos) / rayDir;
                float3 t1 = (0.5 - i.viewPos) / rayDir;
                float3 tmin = min(t0, t1);
                float3 tmax = max(t0, t1);
                
                float dstA = max(max(tmin.x, tmin.y), tmin.z); 
                float dstB = min(min(tmax.x, tmax.y), tmax.z); 
                
                float dstToBox = max(0, dstA);
                float dstInsideBox = max(0, dstB - dstToBox);
                
                // If the ray misses the box, stop immediately
                if (dstInsideBox <= 0) discard;

                // --- RAYMARCH SETUP ---
                float3 startPos = i.viewPos + rayDir * dstToBox;
                float3 currentPos = startPos;
                
                float stepSize = 0.02; // Larger step = faster compile & render
                int numSteps = 64;     // Hard limit on steps
                
                float totalDensity = 0;

                // --- THE LOOP ---
                // UNITY_LOOP macro ensures Unity handles the attribute correctly
                UNITY_LOOP 
                for (int s = 0; s < numSteps; s++)
                {
                    // 1. Break if we exit the back of the box
                    if (distance(startPos, currentPos) > dstInsideBox) break;

                    // 2. Get UV coordinates (0 to 1 range)
                    float3 uv = currentPos + 0.5;
                    
                    // 3. Sample Texture
                    // tex3Dlod with '0' in the 4th component prevents gradient errors
                    float d = tex3Dlod(_MainTex, float4(uv, 0)).r;
                    
                    totalDensity += d * 0.5; // Scale density so it's visible
                    
                    // 4. Early exit if opaque
                    if (totalDensity >= 1.0) break;
                    
                    // 5. March forward
                    currentPos += rayDir * stepSize;
                }

                return float4(_Color.rgb, totalDensity);
            }
            ENDCG
        }
    }
}