using UnityEngine;

public class CloudSimulator : MonoBehaviour
{

    [Header("Simulation Setup")]
    public ComputeShader computeShader;

    [Header("Simulation Settings")]
    public float cellSize = 1.0f;
    public float dt = 0.07f;
    public int pressureIterations = 40;
    [Range(15.0f, 30.0f)]
    public float referencePotentialTemperature = 20.0f;
    public float vorticityStrength = 1.0f;
    public float buoyancyScale = 1.0f;
    public float domainHeight = 2000.0f;
    public float bubbleRadius = 100.0f;
    public float bubbleCenter = 1000.0f;
    public float bubbleDeltaTheta = 1.0f;

    [Header("Debugging")]
    public bool enableDebug = false;
    public Vector3Int debugPoint;

    struct DebugData
    {
        public Vector3 velocity;
        public float temperature;
        public float pressure;
        public float qv;
        public float qc;
        public float buoyancy;
    };

    // Buffers
    private float _dx;
    private Vector3Int _Resolution;
    private ComputeBuffer _debugBuffer;
    private DebugData[] _debugDataArray;
    private RenderTexture _R_Theta; // Temperature
    private RenderTexture _R_Qv;    // Water Vapor
    private RenderTexture _R_Qc;    // Cloud Water
    private RenderTexture _R_U;     // Velocity
    private RenderTexture _R_p;     // Pressure
    private RenderTexture _RW_ThetaAdvected;
    private RenderTexture _RW_QvAdvected;
    private RenderTexture _RW_QcAdvected;
    private RenderTexture _RW_UAdvected;
    private RenderTexture _RW_Vorticity;
    private RenderTexture _RW_Buoyancy;
    private RenderTexture _RW_U;
    private RenderTexture _RW_p;
    private RenderTexture _RW_Divergence;
    private RenderTexture _RW_Qv;
    private RenderTexture _RW_Qc;
    private RenderTexture _RW_Theta;

    public RenderTexture QcTexture => _R_Qc;

    // Kernels
    private int _advectTemperature,
                _advectMixingRatios,
                _advectVelocity,
                _computeVorticity,
                _computeBuoyancy,
                _accelerate,
                _updateParameters,
                _computeDivergence,
                _solvePressure,
                _addPressureToVelocity,
                _initFields,
                _debugValues;

    void Start()
    {
        InitializeBuffers();
        InitializeKernels();
        InitializeData();
    }

    void Update()
    {
        DoStep();
    }

    void SetUniformVariables()
    {
        computeShader.SetFloat("Dt", dt);
        computeShader.SetFloat("Dx", _dx);
        computeShader.SetVector("Resolution", new UnityEngine.Vector4(_Resolution.x, _Resolution.y, _Resolution.z, 0));
        computeShader.SetFloat("ReferencePotentialTemperature", referencePotentialTemperature + 273.15f);
        computeShader.SetFloat("VorticityStrength", vorticityStrength);
        computeShader.SetFloat("BuoyancyScale", buoyancyScale);
        computeShader.SetFloat("DomainHeight", domainHeight);
        computeShader.SetFloat("BubbleRadius", bubbleRadius);
        computeShader.SetFloat("BubbleCenter", bubbleCenter);
        computeShader.SetFloat("BubbleDeltaTheta", bubbleDeltaTheta);
    }

    void DoStep()
    {
        SetUniformVariables();

        if (enableDebug)
        {
            computeShader.SetVector("DebugPoint", new UnityEngine.Vector4(debugPoint.x, debugPoint.y, debugPoint.z, 0));

            computeShader.SetTexture(_debugValues, "R_U", _R_U);
            computeShader.SetTexture(_debugValues, "R_Theta", _R_Theta);
            computeShader.SetTexture(_debugValues, "R_p", _R_p);
            computeShader.SetTexture(_debugValues, "R_Qv", _R_Qv);
            computeShader.SetTexture(_debugValues, "R_Qc", _R_Qc);
            computeShader.SetBuffer(_debugValues, "DebugOutput", _debugBuffer);

            computeShader.Dispatch(_debugValues, 1, 1, 1);

            _debugBuffer.GetData(_debugDataArray);
            DebugData d = _debugDataArray[0];
            Debug.Log($"[CloudSim Debug] Pos: {debugPoint} | Vel: {d.velocity} | T: {d.temperature:F2} | P: {d.pressure:F2} | Qv: {d.qv:F4} | Qc: {d.qc:F4} | B: {d.buoyancy:F4}");
        }

        // 1. Advect Temperature
        // R_Theta, R_U -> RW_ThetaAdvected
        computeShader.SetTexture(_advectTemperature, "R_Theta", _R_Theta);
        computeShader.SetTexture(_advectTemperature, "R_U", _R_U);
        computeShader.SetTexture(_advectTemperature, "RW_ThetaAdvected", _RW_ThetaAdvected);
        Dispatch(_advectTemperature);

        // 2. Advect Mixing Ratios
        // R_Qv, R_Qc, R_U -> RW_QvAdvected, RW_QcAdvected
        computeShader.SetTexture(_advectMixingRatios, "R_Qv", _R_Qv);
        computeShader.SetTexture(_advectMixingRatios, "R_Qc", _R_Qc);
        computeShader.SetTexture(_advectMixingRatios, "R_U", _R_U);
        computeShader.SetTexture(_advectMixingRatios, "RW_QvAdvected", _RW_QvAdvected);
        computeShader.SetTexture(_advectMixingRatios, "RW_QcAdvected", _RW_QcAdvected);
        Dispatch(_advectMixingRatios);

        // 3. Advect Velocity
        // R_U -> RW_UAdvected
        computeShader.SetTexture(_advectVelocity, "R_U", _R_U);
        computeShader.SetTexture(_advectVelocity, "RW_UAdvected", _RW_UAdvected);
        Dispatch(_advectVelocity);

        // 4. Compute Vorticity
        // R_U -> RW_Vorticity
        computeShader.SetTexture(_computeVorticity, "R_U", _R_U);
        computeShader.SetTexture(_computeVorticity, "RW_Vorticity", _RW_Vorticity);
        Dispatch(_computeVorticity);

        // 5. Compute Buoyancy
        // R_Theta, R_Qv, R_Qc -> RW_Buoyancy
        computeShader.SetTexture(_computeBuoyancy, "R_Theta", _R_Theta);
        computeShader.SetTexture(_computeBuoyancy, "R_Qv", _R_Qv);
        computeShader.SetTexture(_computeBuoyancy, "R_Qc", _R_Qc);
        computeShader.SetTexture(_computeBuoyancy, "RW_Buoyancy", _RW_Buoyancy);
        Dispatch(_computeBuoyancy);

        // 6. Accelerate
        // RW_UAdvected, RW_Vorticity, RW_Buoyancy -> RW_U (Intermediate Velocity)
        computeShader.SetTexture(_accelerate, "R_UAdvected", _RW_UAdvected);
        computeShader.SetTexture(_accelerate, "R_Vorticity", _RW_Vorticity);
        computeShader.SetTexture(_accelerate, "R_Buoyancy", _RW_Buoyancy);
        computeShader.SetTexture(_accelerate, "RW_U", _RW_U);
        Dispatch(_accelerate);

        // 7. Update Parameters
        // RW_ThetaAdvected, R_p, R_Theta, RW_QvAdvected, RW_QcAdvected -> RW_Theta, RW_Qv, RW_Qc (Final for this step)
        computeShader.SetTexture(_updateParameters, "RW_ThetaAdvected", _RW_ThetaAdvected);
        computeShader.SetTexture(_updateParameters, "R_p", _R_p);
        computeShader.SetTexture(_updateParameters, "R_Theta", _R_Theta);
        computeShader.SetTexture(_updateParameters, "RW_QvAdvected", _RW_QvAdvected);
        computeShader.SetTexture(_updateParameters, "RW_QcAdvected", _RW_QcAdvected);
        computeShader.SetTexture(_updateParameters, "RW_Theta", _RW_Theta);
        computeShader.SetTexture(_updateParameters, "RW_Qv", _RW_Qv);
        computeShader.SetTexture(_updateParameters, "RW_Qc", _RW_Qc);
        Dispatch(_updateParameters);
        Swap(ref _R_Theta, ref _RW_Theta);
        Swap(ref _R_Qv, ref _RW_Qv);
        Swap(ref _R_Qc, ref _RW_Qc);

        // // 8. Compute Divergence
        // // RW_U (Intermediate) -> RW_Divergence
        // // Note: RW_U holds the unprojected velocity
        // computeShader.SetTexture(_computeDivergence, "R_U", _RW_U);
        // computeShader.SetTexture(_computeDivergence, "RW_Divergence", _RW_Divergence);
        // Dispatch(_computeDivergence);

        // // 9. Solve Pressure
        // // R_p, RW_p
        // for (int i = 0; i < pressureIterations; i++)
        // {
        //     computeShader.SetTexture(_solvePressure, "R_Divergence", _RW_Divergence); // Divergence is constant during solve
        //     computeShader.SetTexture(_solvePressure, "R_p", _R_p);
        //     computeShader.SetTexture(_solvePressure, "RW_p", _RW_p);
        //     Dispatch(_solvePressure);
        //     Swap(ref _R_p, ref _RW_p);
        // }

        // 10. Add Pressure To Velocity
        // R_p (Final), RW_U (Unprojected) -> R_U (Final Projected Velocity for next frame)
        // Note: Using RW_U as input (unprojected) and R_U as output (new time step)
        computeShader.SetTexture(_addPressureToVelocity, "R_p", _R_p);
        computeShader.SetTexture(_addPressureToVelocity, "R_U", _RW_U); // Input: Unprojected
        computeShader.SetTexture(_addPressureToVelocity, "RW_U", _R_U); // Output: Projected
        Dispatch(_addPressureToVelocity);
    }

    void InitializeData()
    {
        SetUniformVariables();

        computeShader.SetTexture(_initFields, "RW_Theta", _R_Theta);
        computeShader.SetTexture(_initFields, "RW_Qv", _R_Qv);
        computeShader.SetTexture(_initFields, "RW_Qc", _R_Qc);
        computeShader.SetTexture(_initFields, "RW_U", _R_U);

        Dispatch(_initFields);
    }

    void Swap(ref RenderTexture a, ref RenderTexture b)
    {
        RenderTexture temp = a;
        a = b;
        b = temp;
    }

    void Dispatch(int kernel, int x = -1, int y = -1, int z = -1)
    {
        if (x == -1) x = _Resolution.x;
        if (y == -1) y = _Resolution.y;
        if (z == -1) z = _Resolution.z;

        uint tx, ty, tz;
        computeShader.GetKernelThreadGroupSizes(kernel, out tx, out ty, out tz);
        computeShader.Dispatch(kernel, Mathf.CeilToInt(x / (float)tx), Mathf.CeilToInt(y / (float)ty), Mathf.CeilToInt(z / (float)tz));
    }

    void InitializeBuffers()
    {
        _dx = cellSize;
        _Resolution = new Vector3Int(
            Mathf.FloorToInt(transform.localScale.x / cellSize),
            Mathf.FloorToInt(transform.localScale.y / cellSize),
            Mathf.FloorToInt(transform.localScale.z / cellSize)
        );

        _R_Theta = CreateBuffer(RenderTextureFormat.RFloat);
        _R_Qv = CreateBuffer(RenderTextureFormat.RFloat);
        _R_Qc = CreateBuffer(RenderTextureFormat.RFloat);
        _R_U = CreateBuffer(RenderTextureFormat.ARGBFloat); // float3
        _R_p = CreateBuffer(RenderTextureFormat.RFloat);

        _RW_ThetaAdvected = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_QvAdvected = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_QcAdvected = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_UAdvected = CreateBuffer(RenderTextureFormat.ARGBFloat);
        _RW_Vorticity = CreateBuffer(RenderTextureFormat.ARGBFloat);
        _RW_Buoyancy = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_U = CreateBuffer(RenderTextureFormat.ARGBFloat);
        _RW_p = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_Divergence = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_Theta = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_Qv = CreateBuffer(RenderTextureFormat.RFloat);
        _RW_Qc = CreateBuffer(RenderTextureFormat.RFloat);

        _debugBuffer = new ComputeBuffer(1, 32); // 32 bytes stride
        _debugDataArray = new DebugData[1];
    }

    RenderTexture CreateBuffer(RenderTextureFormat format)
    {
        RenderTexture rt = new RenderTexture(_Resolution.x, _Resolution.y, 0, format);
        rt.dimension = UnityEngine.Rendering.TextureDimension.Tex3D;
        rt.volumeDepth = _Resolution.z;
        rt.enableRandomWrite = true;
        rt.wrapMode = TextureWrapMode.Clamp;
        rt.filterMode = FilterMode.Bilinear;
        rt.Create();
        return rt;
    }

    void InitializeKernels()
    {
        _advectTemperature = computeShader.FindKernel("AdvectTemperature");
        _advectMixingRatios = computeShader.FindKernel("AdvectMixingRatios");
        _advectVelocity = computeShader.FindKernel("AdvectVelocity");
        _computeVorticity = computeShader.FindKernel("ComputeVorticity");
        _computeBuoyancy = computeShader.FindKernel("ComputeBuoyancy");
        _accelerate = computeShader.FindKernel("Accelerate");
        _updateParameters = computeShader.FindKernel("UpdateParameters");
        _computeDivergence = computeShader.FindKernel("ComputeDivergence");
        _solvePressure = computeShader.FindKernel("SolvePressure");
        _addPressureToVelocity = computeShader.FindKernel("AddPressureToVelocity");
        _initFields = computeShader.FindKernel("InitFields");
        _debugValues = computeShader.FindKernel("DebugValues");
    }

    void OnDestroy()
    {
        if (_R_Theta != null) _R_Theta.Release();
        if (_R_Qv != null) _R_Qv.Release();
        if (_R_Qc != null) _R_Qc.Release();
        if (_R_U != null) _R_U.Release();
        if (_R_p != null) _R_p.Release();
        if (_RW_ThetaAdvected != null) _RW_ThetaAdvected.Release();
        if (_RW_QvAdvected != null) _RW_QvAdvected.Release();
        if (_RW_QcAdvected != null) _RW_QcAdvected.Release();
        if (_RW_UAdvected != null) _RW_UAdvected.Release();
        if (_RW_Vorticity != null) _RW_Vorticity.Release();
        if (_RW_Buoyancy != null) _RW_Buoyancy.Release();
        if (_RW_U != null) _RW_U.Release();
        if (_RW_p != null) _RW_p.Release();
        if (_RW_Theta != null) _RW_Theta.Release();
        if (_RW_Qv != null) _RW_Qv.Release();
        if (_RW_Qc != null) _RW_Qc.Release();
        if (_debugBuffer != null) _debugBuffer.Release();
    }

    void OnDrawGizmos()
    {
        if (enableDebug)
        {
            Gizmos.color = Color.red;
            // Convert grid coordinate to world position
            // Assuming localScale corresponds to the domain size, and 0,0,0 is at transform.position?
            // Actually _Resolution is derived from scale/cellSize.
            // Pos = debugPoint * cellSize + transform.position (if origin is corner)
            // Or if the simulation is in 0..1 space scaled by transform. But let's assume standard grid mapping.

            // Let's assume the grid starts at transform.position and extends by transform.localScale.
            // cell center:
            Vector3 worldPos = transform.position + new Vector3(debugPoint.x * cellSize + cellSize * 0.5f, debugPoint.y * cellSize + cellSize * 0.5f, debugPoint.z * cellSize + cellSize * 0.5f);
            Gizmos.DrawWireSphere(worldPos, cellSize * 0.5f);
        }
    }
}
