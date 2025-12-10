using System.Collections;
using System.Collections.Generic;
using UnityEngine;

[ExecuteInEditMode, ImageEffectAllowedInSceneView]
public class CloudRenderer : MonoBehaviour {
    const string headerDecoration = " --- ";
    [Header (headerDecoration + "Main" + headerDecoration)]
    public Shader shader;
    public Transform container;
    public Vector3 cloudTestParams;
    public bool debugSphere = false; // Debug Toggle

    // Simulation Reference
    [Header ("Simulation" + headerDecoration)]
    public CloudSim cloudSim;

    [Header ("March settings" + headerDecoration)]
    public int numStepsLight = 8;
    public float rayOffsetStrength;
    public Texture2D blueNoise;

    [Header (headerDecoration + "Base Shape" + headerDecoration)]
    public float densityMultiplier = 1;
    public float densityOffset;

    [Header (headerDecoration + "Lighting" + headerDecoration)]
    public float lightAbsorptionThroughCloud = 1;
    public float lightAbsorptionTowardSun = 1;
    [Range (0, 1)]
    public float darknessThreshold = .2f;
    [Range (0, 1)]
    public float forwardScattering = .83f;
    [Range (0, 1)]
    public float backScattering = .3f;
    [Range (0, 1)]
    public float baseBrightness = .8f;
    [Range (0, 1)]
    public float phaseFactor = .15f;

    // Internal
    [HideInInspector]
    public Material material;

    void Awake () {
        // No weathermap generated here
    }

    [ImageEffectOpaque]
    private void OnRenderImage (RenderTexture src, RenderTexture dest) {

        // Validate inputs
        if (material == null || material.shader != shader) {
            material = new Material (shader);
        }
        numStepsLight = Mathf.Max (1, numStepsLight);

        // Get noise from CloudSim instead of NoiseGenerator
        if (cloudSim == null) 
            cloudSim = FindFirstObjectByType<CloudSim>();
        
        if (cloudSim != null)
        {
             material.SetTexture ("NoiseTex", cloudSim.DensityTexture);
        }

        // material.SetTexture ("NoiseTex", noise.shapeTexture); // Replaced below
        // material.SetTexture ("DetailNoiseTex", noise.detailTexture); // Might keep this if we want extra detail
        material.SetTexture ("BlueNoise", blueNoise);

        // Weathermap - Removed or faked
        // material.SetTexture ("WeatherMap", ...);

        Vector3 size = container.localScale;
        int width = Mathf.CeilToInt (size.x);
        int height = Mathf.CeilToInt (size.y);
        int depth = Mathf.CeilToInt (size.z);

        material.SetFloat ("densityMultiplier", densityMultiplier);
        material.SetFloat ("densityOffset", densityOffset);
        material.SetFloat ("lightAbsorptionThroughCloud", lightAbsorptionThroughCloud);
        material.SetFloat ("lightAbsorptionTowardSun", lightAbsorptionTowardSun);
        material.SetFloat ("darknessThreshold", darknessThreshold);
        // Use params.x for debug switch
        material.SetVector ("params", new Vector4(debugSphere ? 1f : 0f, cloudTestParams.y, cloudTestParams.z, 0));
        material.SetFloat ("rayOffsetStrength", rayOffsetStrength);

        material.SetVector ("phaseParams", new Vector4 (forwardScattering, backScattering, baseBrightness, phaseFactor));

        material.SetVector ("boundsMin", container.position - container.localScale / 2);
        material.SetVector ("boundsMax", container.position + container.localScale / 2);

        material.SetInt ("numStepsLight", numStepsLight);

        material.SetVector ("mapSize", new Vector4 (width, height, depth, 0));

        // Bit does the following:
        // - sets _MainTex property on material to the source texture
        // - sets the render target to the destination texture
        // - draws a full-screen quad
        // This copies the src texture to the dest texture, with whatever modifications the shader makes
        Graphics.Blit (src, dest, material);
    }
}
