using UnityEngine;

public class Fluid : MonoBehaviour
{
    [Header("Simulation Settings")]
    [Tooltip("Time between simulation steps. 0 = Every Frame (Fastest), 0.1 = Slow Motion")]
    [Range(0.0f, 0.2f)] 
    public float simulationInterval = 0.0f; 

    public int resX = 64;
    public int resY = 96;
    public int resZ = 64;
    public float sizeX = 1.0f;
    public float dt = 0.07f;
    public int pressureIterations = 40;
    public bool useWind = false;

    [Header("Visualization")]
    public Material volumeMaterial;
    public Transform volumeTransform;

    [Header("Resources")]
    public ComputeShader compute;

    private RenderTexture _density, _densityPrev;
    private RenderTexture _velocity, _velocityPrev;
    private RenderTexture _pressure, _pressurePrev;
    private RenderTexture _divergence;
    private RenderTexture _force;

    private float _dx;
    private float _windAccumulator = 0.0f;
    private float _timeSinceLastStep = 0.0f; // Timer for speed control

    // Kernels
    private int _kernelInit, _kernelSource, _kernelForces, _kernelApplyForces, 
                _kernelDivergence, _kernelPressure, _kernelProject, 
                _kernelAdvectDensity, _kernelAdvectVelocity, _kernelSetBounds;

    void Start()
    {
        InitializeBuffers();
        InitializeKernels();
        
        if(volumeTransform)
        {
            volumeTransform.localScale = new Vector3(sizeX, sizeX * (resY / (float)resX), sizeX * (resZ / (float)resX));
        }

        // Init buffers to black to avoid explosion
        ClearBuffer(_density);
        ClearBuffer(_densityPrev);
        ClearBuffer(_velocity);
        ClearBuffer(_velocityPrev);
        ClearBuffer(_pressure);
        ClearBuffer(_pressurePrev);
        ClearBuffer(_divergence);
        ClearBuffer(_force);
    }

    void InitializeBuffers()
    {
        _dx = sizeX / resX;

        _density = CreateBuffer(resX, resY, resZ);
        _densityPrev = CreateBuffer(resX, resY, resZ);
        _velocity = CreateBuffer(resX, resY, resZ, RenderTextureFormat.ARGBFloat); 
        _velocityPrev = CreateBuffer(resX, resY, resZ, RenderTextureFormat.ARGBFloat);
        _pressure = CreateBuffer(resX, resY, resZ);
        _pressurePrev = CreateBuffer(resX, resY, resZ);
        _divergence = CreateBuffer(resX, resY, resZ);
        _force = CreateBuffer(resX, resY, resZ, RenderTextureFormat.ARGBFloat);
    }

    RenderTexture CreateBuffer(int w, int h, int d, RenderTextureFormat format = RenderTextureFormat.RFloat)
    {
        RenderTexture rt = new RenderTexture(w, h, 0, format);
        rt.dimension = UnityEngine.Rendering.TextureDimension.Tex3D;
        rt.volumeDepth = d;
        rt.enableRandomWrite = true;
        rt.wrapMode = TextureWrapMode.Clamp;
        rt.filterMode = FilterMode.Bilinear;
        rt.Create();
        return rt;
    }

    void ClearBuffer(RenderTexture tex)
    {
        compute.SetTexture(_kernelInit, "Write", tex);
        Dispatch(_kernelInit, tex.width, tex.height, tex.volumeDepth);
    }

    void InitializeKernels()
    {
        _kernelInit = compute.FindKernel("ClearBuffer");
        _kernelSource = compute.FindKernel("AddSource");
        _kernelForces = compute.FindKernel("AddExternalForces");
        _kernelApplyForces = compute.FindKernel("ApplyForcesToVelocity");
        _kernelDivergence = compute.FindKernel("ComputeDivergence");
        _kernelPressure = compute.FindKernel("SolvePressure");
        _kernelProject = compute.FindKernel("ProjectVelocity");
        _kernelAdvectDensity = compute.FindKernel("AdvectDensity");
        _kernelAdvectVelocity = compute.FindKernel("AdvectVelocity");
        _kernelSetBounds = compute.FindKernel("SetBounds");
    }

    void Update()
    {
        // Accumulate real time
        _timeSinceLastStep += Time.deltaTime;

        // Only run physics if enough time has passed
        if (_timeSinceLastStep >= simulationInterval)
        {
            StepSimulation();
            _timeSinceLastStep = 0.0f; // Reset timer
        }

        // Always update the material (so you can see the result even if physics is paused)
        if (volumeMaterial)
        {
            volumeMaterial.SetTexture("_DensityTex", _density);
        }
    }

    void StepSimulation()
    {
        float scaling = 64.0f / resX;

        // 1. Add Source
        compute.SetTexture(_kernelSource, "DensityWrite", _density);
        compute.SetVector("Res", new Vector4(resX, resY, resZ, 0));
        Dispatch(_kernelSource);

        // 2. Forces
        if (useWind) _windAccumulator += 1.0f;
        
        compute.SetTexture(_kernelForces, "ForceWrite", _force);
        compute.SetTexture(_kernelForces, "DensityRead", _density);
        compute.SetFloat("Scaling", scaling);
        compute.SetFloat("TimeCounter", _windAccumulator);
        compute.SetBool("UseWind", useWind);
        compute.SetVector("Res", new Vector4(resX, resY, resZ, 0));
        Dispatch(_kernelForces);

        // Apply Forces
        compute.SetTexture(_kernelApplyForces, "VelocityWrite", _velocity);
        compute.SetTexture(_kernelApplyForces, "ForceRead", _force);
        compute.SetFloat("Dt", dt);
        compute.SetVector("Res", new Vector4(resX, resY, resZ, 0));
        Dispatch(_kernelApplyForces);

        // Enforce Bounds
        compute.SetTexture(_kernelSetBounds, "VelocityWrite", _velocity);
        compute.SetVector("Res", new Vector4(resX, resY, resZ, 0));
        Dispatch(_kernelSetBounds);

        // 3. Divergence
        compute.SetTexture(_kernelDivergence, "DivergenceWrite", _divergence);
        compute.SetTexture(_kernelDivergence, "VelocityRead", _velocity);
        compute.SetFloat("Dx", _dx);
        Dispatch(_kernelDivergence);

        // 4. Pressure
        compute.SetTexture(_kernelPressure, "DivergenceRead", _divergence); 
        ClearBuffer(_pressure); 
        ClearBuffer(_pressurePrev); 

        for (int i = 0; i < pressureIterations; i++)
        {
            compute.SetTexture(_kernelPressure, "PressureWrite", _pressure);
            compute.SetTexture(_kernelPressure, "PressureRead", _pressurePrev);
            Dispatch(_kernelPressure);
            
            var temp = _pressure; _pressure = _pressurePrev; _pressurePrev = temp;
        }
        if (pressureIterations % 2 != 0) { var temp = _pressure; _pressure = _pressurePrev; _pressurePrev = temp; }

        // 5. Project
        compute.SetTexture(_kernelProject, "VelocityWrite", _velocity);
        compute.SetTexture(_kernelProject, "PressureRead", _pressure);
        compute.SetFloat("Dx", _dx);
        Dispatch(_kernelProject);

        // Enforce Bounds (Again, after projection)
        compute.SetTexture(_kernelSetBounds, "VelocityWrite", _velocity);
        Dispatch(_kernelSetBounds);

        // 6. Advect Density
        compute.SetTexture(_kernelAdvectDensity, "DensityWrite", _densityPrev);
        compute.SetTexture(_kernelAdvectDensity, "DensityRead", _density);
        compute.SetTexture(_kernelAdvectDensity, "VelocityRead", _velocity);
        compute.SetFloat("Dt", dt);
        compute.SetFloat("Dx", _dx);
        Dispatch(_kernelAdvectDensity);
        var tmpD = _density; _density = _densityPrev; _densityPrev = tmpD;

        // 7. Advect Velocity
        compute.SetTexture(_kernelAdvectVelocity, "VelocityWrite", _velocityPrev);
        compute.SetTexture(_kernelAdvectVelocity, "VelocityRead", _velocity);
        compute.SetTexture(_kernelAdvectVelocity, "VelocityField", _velocity);
        Dispatch(_kernelAdvectVelocity);
        var tmpV = _velocity; _velocity = _velocityPrev; _velocityPrev = tmpV;
    }

    void Dispatch(int kernel, int x = -1, int y = -1, int z = -1)
    {
        if (x == -1) x = resX;
        if (y == -1) y = resY;
        if (z == -1) z = resZ;

        uint tx, ty, tz;
        compute.GetKernelThreadGroupSizes(kernel, out tx, out ty, out tz);
        compute.Dispatch(kernel, Mathf.CeilToInt(x / (float)tx), Mathf.CeilToInt(y / (float)ty), Mathf.CeilToInt(z / (float)tz));
    }

    void OnDestroy()
    {
        if (_density) _density.Release(); if (_densityPrev) _densityPrev.Release();
        if (_velocity) _velocity.Release(); if (_velocityPrev) _velocityPrev.Release();
        if (_pressure) _pressure.Release(); if (_pressurePrev) _pressurePrev.Release();
        if (_divergence) _divergence.Release(); if (_force) _force.Release();
    }
}