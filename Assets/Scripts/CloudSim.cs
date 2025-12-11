using UnityEngine;
using UnityEngine.Rendering;

public class CloudSim : MonoBehaviour
{
    public ComputeShader compute;
    private RenderTexture velocityRead, velocityWrite;
    private RenderTexture thetaRead, thetaWrite;
    private RenderTexture qvRead, qvWrite;
    private RenderTexture qcRead, qcWrite;
    private RenderTexture densityRead, densityWrite;
    private RenderTexture divergenceTex;
    private RenderTexture pressureRead, pressureWrite;

    // GPU Readback buffer for debugging
    private ComputeBuffer debugBuffer;
    private float[] debugData = new float[8]; // p, theta, qv, qc

    [Header("Atmospheric Settings")]
    public float p0 = 100000.0f; // Reference pressure at surface (Pa)
    public float scaleHeight = 8000.0f;

    [Header("Init / Bubble Settings")]
    public float theta0 = 300f;
    public float thetaLapse = 0.003f; // Background potential temperature lapse rate (K/m)
    public float qv0 = 0.02f;

    public float gamma = 0.01f;
    public float Hq = 2000f;
    public float domainHeight = 2000f;
    
    public float Rd = 287.0f; // Specific gas constant for dry air (J/kg/K)

    public float g = 9.81f;

    public Vector3 bubbleCenter = new Vector3(0.5f, 0.1f, 0.5f);
    public float bubbleRadius = 10.0f;
    public float bubbleDeltaTheta = 5.0f;

    [Header("Settings")]
    public int resolution = 64;
    public float vorticityStrength = 10.0f;
    [Range(0, 20)] public float swirlStrength = 5.0f;
    [Range(-2, 2)] public float buoyancy = 10.0f;
    [Range(0, 1)] public float randomness = 0.5f;

    // Thermodynamic constants
    public float LatentHeat = 2.5e6f; // L_v (J/kg)
    public float Cp = 1004.0f; // Specific heat capacity of air (J/kg/K)
    
    [Header("Simulation Stability")]
    public float simulationDt = 0.005f; // Fixed timestep for simulation (CRITICAL for stability)
    private float timeAccumulator = 0f;

    [Header("Debugging")]
    public float debugLogInterval = 1.0f; // Log every 1 second
    private float debugTimer = 0.0f;
    public Vector3 debugPoint = new Vector3(0.5f, 0.5f, 0.5f); // Normalized coordinates (0 to 1)

    // --- OBSTACLES ---
    public LayerMask obstacleLayer; // Layer for static mesh obstacles
    private Texture3D obstacleMap;

    void Start()
    {
        CreateAllTextures();
        BakeObstacles(); // Bake static meshes
        debugBuffer = new ComputeBuffer(2, sizeof(float) * 4); // 1 element of float4 (p, theta, qv, qc)

        // Run InitFields
        int kInit = CheckKernel("InitFields");
        if (kInit >= 0)
        {
            compute.SetFloat("theta0", theta0);
            compute.SetFloat("thetaLapse", thetaLapse);
            compute.SetFloat("qv0", qv0);
            compute.SetFloat("Hq", Hq);
            compute.SetFloat("gamma", gamma);
            compute.SetFloat("domainHeight", domainHeight);
            compute.SetInt("resolution", resolution);
            compute.SetFloat("g", g);
            compute.SetFloat("Rd", Rd);

            compute.SetVector("bubbleCenter", bubbleCenter);
            compute.SetFloat("bubbleRadius", bubbleRadius);
            compute.SetFloat("bubbleDeltaTheta", bubbleDeltaTheta);

            compute.SetTexture(kInit, "Theta", thetaRead);
            compute.SetTexture(kInit, "Qv", qvRead);
            compute.SetTexture(kInit, "Qc", qcRead);
            compute.SetTexture(kInit, "Velocity", velocityRead);

            int groups = Mathf.CeilToInt(resolution / 8f);
            compute.Dispatch(kInit, groups, groups, groups);

            // copy to write buffers
            Graphics.Blit(thetaRead, thetaWrite);
            Graphics.Blit(qvRead, qvWrite);
            Graphics.Blit(qcRead, qcWrite);
            Graphics.Blit(velocityRead, velocityWrite);
            Graphics.Blit(densityRead, densityWrite);
            Graphics.Blit(pressureRead, pressureWrite);
        }
    }

    void Update()
    {
        timeAccumulator += Time.deltaTime;

        // Loop the simulation steps until caught up with real time (Fixed Timestep Loop)
        while (timeAccumulator >= simulationDt)
        {
            SimulateStep();
            timeAccumulator -= simulationDt;
        }
        
        // --- Debug Logging ---
        debugTimer += Time.deltaTime;
        if (debugTimer >= debugLogInterval)
        {
            DebugLogValues();
            debugTimer = 0f;
        }
    }
    
    void SimulateStep()
    {
        int groups = Mathf.CeilToInt(resolution / 8f);

        // Common floats
        compute.SetFloat("dt", simulationDt); // Use the FIXED timestep
        compute.SetInt("resolution", resolution);
        compute.SetFloat("SwirlStrength", swirlStrength);
        compute.SetFloat("Buoyancy", buoyancy);
        compute.SetFloat("Randomness", randomness);
        compute.SetFloat("Time", Time.time);
        compute.SetFloat("VorticityStrength", vorticityStrength);
        compute.SetVector("SourcePos", new Vector3(0.5f, 0.1f, 0.5f));
        compute.SetFloat("SourceRadius", 0.05f);

        compute.SetFloat("p0", p0);
        compute.SetFloat("scaleHeight", scaleHeight);
        compute.SetFloat("domainHeight", domainHeight);
        compute.SetFloat("g", g);
        compute.SetFloat("gamma", gamma);
        compute.SetFloat("Rd", Rd);


        // --- AddForces (in-place RW textures)
        int kForce = CheckKernel("AddForces");
        if (kForce >= 0)
        {
            // Note: AddForces operates on the READ textures (which become WRITE textures for this step)
            compute.SetFloat("thetaLapse", thetaLapse); // Added for ambient theta calculation
            compute.SetFloat("qv0", qv0); // Added for ambient qv calculation
            
            compute.SetTexture(kForce, "WriteVelocity", velocityRead);
            compute.SetTexture(kForce, "WriteDensity", densityRead);
            compute.SetTexture(kForce, "WriteTheta", thetaRead);
            compute.SetTexture(kForce, "WriteQv", qvRead);
            compute.SetTexture(kForce, "WriteQc", qcRead);
            compute.Dispatch(kForce, groups, groups, groups);
        }

        // --- Advect Velocity
        int kAdvVel = CheckKernel("AdvectVelocity");
        if (kAdvVel >= 0)
        {
            compute.SetTexture(kAdvVel, "ReadVelocity", velocityRead);
            compute.SetTexture(kAdvVel, "WriteVelocity", velocityWrite);
            compute.Dispatch(kAdvVel, groups, groups, groups);
        }

        // --- Enforce Boundaries & Vorticity pass (before swap)
        int kBound = CheckKernel("EnforceBoundaries");
        if (kBound >= 0)
        {
            compute.SetTexture(kBound, "BoundaryVelocity", velocityWrite);
            compute.SetTexture(kBound, "BoundaryDensity", densityWrite);
            compute.Dispatch(kBound, groups, groups, groups);
        }

        int kVort = CheckKernel("Vorticity");
        if (kVort >= 0)
        {
            compute.SetTexture(kVort, "WriteVelocity", velocityWrite);
            compute.Dispatch(kVort, groups, groups, groups);
        }

        // --- Swap velocity buffers
        Swap(ref velocityRead, ref velocityWrite);

        // --- Advect density + tracers
        int kAdv = CheckKernel("Advect");
        if (kAdv >= 0)
        {
            compute.SetTexture(kAdv, "ReadVelocity", velocityRead);
            compute.SetTexture(kAdv, "ReadDensity", densityRead);
            compute.SetTexture(kAdv, "WriteDensity", densityWrite);

            compute.SetTexture(kAdv, "ReadTheta", thetaRead);
            compute.SetTexture(kAdv, "ReadQv", qvRead);
            compute.SetTexture(kAdv, "ReadQc", qcRead);
            compute.SetTexture(kAdv, "WriteTheta", thetaWrite);
            compute.SetTexture(kAdv, "WriteQv", qvWrite);
            compute.SetTexture(kAdv, "WriteQc", qcWrite);

            compute.Dispatch(kAdv, groups, groups, groups);
        }

        Swap(ref thetaRead, ref thetaWrite);
        Swap(ref qvRead, ref qvWrite);
        Swap(ref qcRead, ref qcWrite);
        Swap(ref densityRead, ref densityWrite); // Density swap moved here

        // --- UpdateTheta (Condensation/Evaporation/Latent Heat)
        int kUpdateTheta = CheckKernel("UpdateTheta");
        if (kUpdateTheta >= 0)
        {
            // Note: Operates in-place on the new READ textures (thetaRead, qvRead, qcRead)
            compute.SetTexture(kUpdateTheta, "WriteTheta", thetaRead);
            compute.SetTexture(kUpdateTheta, "WriteQv", qvRead);
            compute.SetTexture(kUpdateTheta, "WriteQc", qcRead);
            compute.SetFloat("LatentHeat", LatentHeat);
            compute.SetFloat("Cp", Cp);
            compute.Dispatch(kUpdateTheta, groups, groups, groups);
        }

        // --- Pressure projection
        int kDiv = CheckKernel("Divergence");
        if (kDiv >= 0)
        {
            compute.SetTexture(kDiv, "ReadVelocity", velocityRead);
            compute.SetTexture(kDiv, "WriteDivergence", divergenceTex);
            compute.Dispatch(kDiv, groups, groups, groups);
        }

        int kJacobi = CheckKernel("Jacobi");
        if (kJacobi >= 0)
        {
            for (int i = 0; i < 40; i++)
            {
                compute.SetTexture(kJacobi, "ReadPressure", pressureRead);
                compute.SetTexture(kJacobi, "WritePressure", pressureWrite);
                compute.SetTexture(kJacobi, "ReadDivergence", divergenceTex);
                compute.Dispatch(kJacobi, groups, groups, groups);
                Swap(ref pressureRead, ref pressureWrite);
            }
        }

        int kSub = CheckKernel("SubtractGradient");
        if (kSub >= 0)
        {
            compute.SetTexture(kSub, "ReadPressure", pressureRead);
            compute.SetTexture(kSub, "ReadVelocity", velocityRead);
            compute.SetTexture(kSub, "WriteVelocity", velocityWrite);
            compute.Dispatch(kSub, groups, groups, groups);
        }

        // --- Final enforce boundaries pass (again)
        if (kBound >= 0)
        {
            compute.SetTexture(kBound, "BoundaryVelocity", velocityWrite);
            compute.SetTexture(kBound, "BoundaryDensity", densityWrite);
            compute.Dispatch(kBound, groups, groups, groups);
        }

        Swap(ref velocityRead, ref velocityWrite);
        // Density swap moved after Advect
    }

    // Inside CloudSim.cs (DebugLogValues() function)
void DebugLogValues()
{
    int kDebug = CheckKernel("DebugReadback");
    if (kDebug < 0) return;
    
    // Pass the normalized debug point to the shader
    compute.SetVector("DebugCoord", debugPoint); 
    compute.SetFloat("p0", p0);
    compute.SetFloat("scaleHeight", scaleHeight);
    compute.SetFloat("domainHeight", domainHeight);

    // 1. Dispatch Kernel
    compute.SetBuffer(kDebug, "DebugBuffer", debugBuffer);
    compute.SetTexture(kDebug, "ReadTheta", thetaRead);
    compute.SetTexture(kDebug, "ReadQv", qvRead);
    compute.SetTexture(kDebug, "ReadQc", qcRead);
    compute.Dispatch(kDebug, 1, 1, 1); // Dispatch only 1 thread

    // 2. Read back data to CPU
    debugBuffer.GetData(debugData);

    // 3. Log values
    float p = debugData[0];
    float theta = debugData[1];
    float qv = debugData[2];
    float qc = debugData[3];
    float qs = debugData[4]; // <-- NEW: q_s is stored at index 4 (the start of the second float4 element)
    
    // Calculate height for context
    float heightMeters = debugPoint.y * domainHeight;

    Debug.Log($"--- DEBUG Log @ {Time.time:F2}s ---");
    Debug.Log($"Sample Point (Normalized Y): {debugPoint.y:F2} | Height: {heightMeters:F2} m");
    Debug.Log($"P: {p/1000.0:F2} kPa | $\\theta$: {theta:F2} K | $q_v$: {qv:F4} | $q_c$: {qc:F4} | $q_s$: {qs:F4}");
}

    // Helper / texture init
    void CreateAllTextures()
    {
        InitializeTexture(ref velocityRead);
        InitializeTexture(ref velocityWrite);
        InitializeTexture(ref densityRead);
        InitializeTexture(ref densityWrite);
        InitializeTexture(ref divergenceTex, RenderTextureFormat.RFloat); // Divergence only needs 1 channel
        InitializeTexture(ref pressureRead, RenderTextureFormat.RFloat); // Pressure only needs 1 channel
        InitializeTexture(ref pressureWrite, RenderTextureFormat.RFloat); // Pressure only needs 1 channel
        InitializeTexture(ref thetaRead, RenderTextureFormat.RFloat);
        InitializeTexture(ref thetaWrite, RenderTextureFormat.RFloat);
        InitializeTexture(ref qvRead, RenderTextureFormat.RFloat);
        InitializeTexture(ref qvWrite, RenderTextureFormat.RFloat);
        InitializeTexture(ref qcRead, RenderTextureFormat.RFloat);
        InitializeTexture(ref qcWrite, RenderTextureFormat.RFloat);

        // NOTE: Changed texture formats for single-channel tracers (theta, qv, qc, div, pressure)
    }

    public RenderTexture DensityTexture => qcRead; // Expose Density Texture

    void InitializeTexture(ref RenderTexture tex, RenderTextureFormat format = RenderTextureFormat.ARGBFloat)
    {
        // Release existing texture if replacing (important in edit mode)
        if (tex != null)
        {
            tex.Release();
        }

        tex = new RenderTexture(resolution, resolution, 0);
        tex.volumeDepth = resolution;
        tex.dimension = UnityEngine.Rendering.TextureDimension.Tex3D;
        tex.enableRandomWrite = true;
        tex.format = format; // Use provided format
        tex.wrapMode = TextureWrapMode.Clamp;
        tex.Create();
    }

    void Swap(ref RenderTexture a, ref RenderTexture b)
    {
        var t = a; a = b; b = t;
    }

    int CheckKernel(string name)
    {
        if (compute == null)
        {
            Debug.LogError("Compute shader not assigned!");
            return -1;
        }

        try
        {
            int k = compute.FindKernel(name);
            if (k < 0) Debug.LogError($"Kernel '{name}' not found (FindKernel returned {k}).");
            return k;
        }
        catch (System.Exception ex)
        {
            Debug.LogError($"Exception finding kernel '{name}': {ex.Message}");
            return -1;
        }
    }

    void BakeObstacles()
    {
        if (obstacleMap != null) Destroy(obstacleMap);
        obstacleMap = new Texture3D(resolution, resolution, resolution, TextureFormat.RHalf, false);
        obstacleMap.wrapMode = TextureWrapMode.Clamp;
        obstacleMap.filterMode = FilterMode.Point; // We want hard boundaries
        
        Color[] colors = new Color[resolution * resolution * resolution];
        
        Vector3 containerSize = transform.lossyScale;
        Vector3 containerMin = transform.position - containerSize * 0.5f;
        Vector3 voxelSize = new Vector3(containerSize.x / resolution, containerSize.y / resolution, containerSize.z / resolution);
        // Radius: slightly larger than half-voxel to ensure coverage, but not too large to bleed
        float checkRadius = Mathf.Min(voxelSize.x, Mathf.Min(voxelSize.y, voxelSize.z)) * 0.55f;
        for (int z = 0; z < resolution; z++)
        {
            for (int y = 0; y < resolution; y++)
            {
                for (int x = 0; x < resolution; x++)
                {
                    // Center of voxel
                    Vector3 localPos = new Vector3((x + 0.5f) * voxelSize.x, (y + 0.5f) * voxelSize.y, (z + 0.5f) * voxelSize.z);
                    Vector3 worldPos = containerMin + localPos;

                    bool hit = Physics.CheckSphere(worldPos, checkRadius, obstacleLayer);
                    
                    int idx = x + y * resolution + z * resolution * resolution;
                    // White = Obstacle, Black = Empty
                    colors[idx] = hit ? new Color(1, 0, 0, 0) : new Color(0, 0, 0, 0); 
                }
            }
        }
        
        obstacleMap.SetPixels(colors);
        obstacleMap.Apply();
        
        // Pass to Compute
        int kBound = CheckKernel("EnforceBoundaries");
        if (kBound >= 0)
        {
            compute.SetTexture(kBound, "ObstacleMap", obstacleMap);
        }
    }

    void OnDestroy()
    {
        if (debugBuffer != null) debugBuffer.Release();
    }
}