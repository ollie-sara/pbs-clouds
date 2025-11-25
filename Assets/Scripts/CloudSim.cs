using UnityEngine;

public class CloudSim : MonoBehaviour
{
    public ComputeShader compute;
    public Material cloudMaterial; // <--- This was likely missing!
    
    private RenderTexture velocityRead, velocityWrite;
    private RenderTexture densityRead, densityWrite;
    private RenderTexture divergenceTex;
    private RenderTexture pressureRead, pressureWrite;

    [Header("Settings")]
    public int resolution = 64;
    public float vorticityStrength = 10.0f;
    
    [Range(0, 20)] public float swirlStrength = 5.0f;
    [Range(-2, 2)] public float buoyancy = 1.0f; // Vertical speed
    [Range(0, 1)] public float randomness = 0.5f;
    

    void Start()
    {
        InitializeTexture(ref velocityRead);
        InitializeTexture(ref velocityWrite);
        InitializeTexture(ref densityRead);
        InitializeTexture(ref densityWrite);
        InitializeTexture(ref divergenceTex);
        InitializeTexture(ref pressureRead);
        InitializeTexture(ref pressureWrite);
        
        // Copy initial state to the write buffer too
        Graphics.Blit(densityRead, densityWrite);
    }

    void Update()
    {
        compute.SetFloat("dt", Time.deltaTime);
        compute.SetFloat("resolution", resolution);
        compute.SetFloat("SwirlStrength", swirlStrength);
        compute.SetFloat("Buoyancy", buoyancy);
        compute.SetFloat("Randomness", randomness);
        compute.SetFloat("Time", Time.time);
        compute.SetFloat("VorticityStrength", vorticityStrength);
        compute.SetVector("SourcePos", new Vector3(0.5f, 0.1f, 0.5f)); 
        compute.SetFloat("SourceRadius", 0.05f);

        // 1. ADD FORCES (Source + Buoyancy)
        // Write forces into the CURRENT Read buffer before we move it.
        int kForce = compute.FindKernel("AddForces");
        compute.SetTexture(kForce, "WriteVelocity", velocityRead); 
        compute.SetTexture(kForce, "WriteDensity", densityRead);
        compute.Dispatch(kForce, resolution/8, resolution/8, resolution/8);

        // 2. VELOCITY ADVECTION
        int kAdvectVel = compute.FindKernel("AdvectVelocity");
        compute.SetTexture(kAdvectVel, "ReadVelocity", velocityRead);
        compute.SetTexture(kAdvectVel, "WriteVelocity", velocityWrite);
        compute.Dispatch(kAdvectVel, resolution / 8, resolution / 8, resolution / 8);
        
        // 3. APPLY BOUNDARIES & VORTICITY TO THE ADVECTED VELOCITY
        // We do this on 'velocityWrite' BEFORE we swap, so the Solver sees the walls.
        int kBound = compute.FindKernel("EnforceBoundaries");
        compute.SetTexture(kBound, "BoundaryVelocity", velocityWrite);
        // We don't need to bound density here yet, just velocity for the physics
        compute.SetTexture(kBound, "BoundaryDensity", densityWrite); 
        compute.Dispatch(kBound, resolution / 8, resolution / 8, resolution / 8);

        int kVort = compute.FindKernel("Vorticity");
        compute.SetTexture(kVort, "WriteVelocity", velocityWrite);
        compute.Dispatch(kVort, resolution / 8, resolution / 8, resolution / 8);

        // 4. SWAP VELOCITY
        // Now 'velocityRead' contains the advected, bounded, swirling velocity.
        Swap(ref velocityRead, ref velocityWrite);

        // 5. DENSITY ADVECTION
        int kAdvectDens = compute.FindKernel("Advect");
        compute.SetTexture(kAdvectDens, "ReadVelocity", velocityRead); 
        compute.SetTexture(kAdvectDens, "ReadDensity", densityRead);
        compute.SetTexture(kAdvectDens, "WriteDensity", densityWrite);
        compute.Dispatch(kAdvectDens, resolution / 8, resolution / 8, resolution / 8);

        // 6. PRESSURE PROJECTION (Divergence -> Jacobi -> Subtract)
        // Divergence now reads the Corrected Velocity (velocityRead)
        int kDiv = compute.FindKernel("Divergence");
        compute.SetTexture(kDiv, "ReadVelocity", velocityRead);
        compute.SetTexture(kDiv, "WriteDivergence", divergenceTex);
        compute.Dispatch(kDiv, resolution / 8, resolution / 8, resolution / 8);

        int kJacobi = compute.FindKernel("Jacobi");
        for (int i = 0; i < 20; i++)
        {
            compute.SetTexture(kJacobi, "ReadPressure", pressureRead);
            compute.SetTexture(kJacobi, "WritePressure", pressureWrite);
            compute.SetTexture(kJacobi, "ReadDivergence", divergenceTex);
            compute.Dispatch(kJacobi, resolution / 8, resolution / 8, resolution / 8);
            Swap(ref pressureRead, ref pressureWrite);
        }

        int kSub = compute.FindKernel("SubtractGradient");
        compute.SetTexture(kSub, "ReadPressure", pressureRead);
        compute.SetTexture(kSub, "ReadVelocity", velocityRead);
        compute.SetTexture(kSub, "WriteVelocity", velocityWrite);
        compute.Dispatch(kSub, resolution / 8, resolution / 8, resolution / 8);

        // 7. ENFORCE BOUNDARIES (PASS 2 - THE "ANTI-LEAK")
        // SubtractGradient might have pushed velocity/density into the walls.
        // We run this one last time to delete any density at the very top.
        compute.SetTexture(kBound, "BoundaryVelocity", velocityWrite);
        compute.SetTexture(kBound, "BoundaryDensity", densityWrite);
        compute.Dispatch(kBound, resolution / 8, resolution / 8, resolution / 8);

        // 8. FINAL SWAPS
        Swap(ref densityRead, ref densityWrite);
        Swap(ref velocityRead, ref velocityWrite);
        
        if(cloudMaterial != null) cloudMaterial.SetTexture("_MainTex", densityRead);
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
    
    void Swap(ref RenderTexture read, ref RenderTexture write)
    {
        var temp = read;
        read = write;
        write = temp;
    }
}