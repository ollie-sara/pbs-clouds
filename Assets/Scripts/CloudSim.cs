using UnityEngine;

public class CloudSim : MonoBehaviour
{
    public ComputeShader compute;
    public Material cloudMaterial;

    private RenderTexture velocityRead, velocityWrite;
    private RenderTexture thetaRead, thetaWrite;
    private RenderTexture qvRead, qvWrite;
    private RenderTexture qcRead, qcWrite;
    private RenderTexture densityRead, densityWrite;
    private RenderTexture divergenceTex;
    private RenderTexture pressureRead, pressureWrite;

    [Header("Atmospheric Settings")]
    public float p0 = 100000.0f;
    public float scaleHeight = 8000.0f;

    [Header("Init / Bubble Settings")]
    public float theta0 = 300f;
    public float thetaLapse = 0.003f;
    public float qv0 = 0.008f;
    public float Hq = 2000f;
    public float domainHeight = 2000f;

    public Vector3 bubbleCenter = new Vector3(0.5f, 0.1f, 0.5f);
    public float bubbleRadius = 0.1f;
    public float bubbleDeltaTheta = 2.0f;

    [Header("Settings")]
    public int resolution = 64;
    public float vorticityStrength = 10.0f;
    [Range(0, 20)] public float swirlStrength = 5.0f;
    [Range(-2, 2)] public float buoyancy = 1.0f;
    [Range(0, 1)] public float randomness = 0.5f;

    // optional thermodynamic constants (set as needed)
    public float LatentHeat = 2.5e6f;
    public float Cp = 1004.0f;

    void Start()
    {
        CreateAllTextures();

        // Run InitFields
        int kInit = CheckKernel("InitFields");
        if (kInit >= 0)
        {
            compute.SetFloat("theta0", theta0);
            compute.SetFloat("thetaLapse", thetaLapse);
            compute.SetFloat("qv0", qv0);
            compute.SetFloat("Hq", Hq);
            compute.SetFloat("domainHeight", domainHeight);
            compute.SetInt("resolution", resolution);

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
        int groups = Mathf.CeilToInt(resolution / 8f);

        // common floats
        compute.SetFloat("dt", Time.deltaTime);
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

        // --- AddForces (in-place RW textures)
        int kForce = CheckKernel("AddForces");
        if (kForce >= 0)
        {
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



        int kUpdateTheta = CheckKernel("UpdateTheta");
        if (kUpdateTheta >= 0)
        {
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
            for (int i = 0; i < 20; i++)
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

        Swap(ref densityRead, ref densityWrite);
        Swap(ref velocityRead, ref velocityWrite);

        if (cloudMaterial != null) cloudMaterial.SetTexture("_MainTex", qvRead );
    }

    // Helper / texture init
    void CreateAllTextures()
    {
        InitializeTexture(ref velocityRead);
        InitializeTexture(ref velocityWrite);
        InitializeTexture(ref densityRead);
        InitializeTexture(ref densityWrite);
        InitializeTexture(ref divergenceTex);
        InitializeTexture(ref pressureRead);
        InitializeTexture(ref pressureWrite);
        InitializeTexture(ref thetaRead);
        InitializeTexture(ref thetaWrite);
        InitializeTexture(ref qvRead);
        InitializeTexture(ref qvWrite);
        InitializeTexture(ref qcRead);
        InitializeTexture(ref qcWrite);

        // zero fill small RTs if you want explicit initialization (optional)
        // Graphics.Blit(... ) calls if needed
    }

    void InitializeTexture(ref RenderTexture tex)
    {
        tex = new RenderTexture(resolution, resolution, 0);
        tex.volumeDepth = resolution;
        tex.dimension = UnityEngine.Rendering.TextureDimension.Tex3D;
        tex.enableRandomWrite = true;
        tex.format = RenderTextureFormat.ARGBFloat;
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
}
