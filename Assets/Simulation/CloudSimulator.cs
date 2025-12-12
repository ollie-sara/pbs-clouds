using UnityEngine;

public class CloudSimulator : MonoBehaviour
{

    [Header("Simulation Setup")]
    public ComputeShader computeShader;

    [Header("Simulation Settings")]
    public int resolutionY = 128;
    public float dt = 0.07f;
    public int pressureIterations = 40;
    [Range(15.0f, 30.0f)]
    public float referencePotentialTemperature = 20.0f;
    public float vorticityStrength = 1.0f;
    public float buoyancyScale = 1.0f;
    public Texture2D temperatureMap;
    public float floorTempBase = 293.15f;
    public float floorTempRange = 10.0f;

    public Texture2D humidityMap;
    public float floorHumidBase = 0.01f;
    public float floorHumidRange = 0.02f;

    [Header("Atmosphere Stability")]
    public float inversionHeight = 1200.0f;
    public float inversionStrength = 0.02f; // K/m

    [Header("Obstacles")]
    public LayerMask obstacleLayer; // Layer for static mesh obstacles
    private Texture3D obstacleMap;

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
        public float refTemp;
        public float thetaV;
    };

    // Buffers
    private float _dx;
    private Vector3Int _Resolution;
    private ComputeBuffer _debugBuffer;
    private ComputeBuffer _singleFloatBuffer;
    private DebugData[] _debugDataArray;
    private RenderTexture _Theta; // Temperature
    private RenderTexture _Qv;    // Water Vapor
    private RenderTexture _Qc;    // Cloud Water
    private RenderTexture _U;     // Velocity
    private RenderTexture _p;     // Pressure Read
    private RenderTexture _pWrite; // Pressure Write
    private RenderTexture _Divergence;

    private RenderTexture _AcceleratedU;
    private RenderTexture _ThetaAdvected;
    private RenderTexture _QvAdvected;
    private RenderTexture _QcAdvected;
    private RenderTexture _UAdvected;
    private RenderTexture _Vorticity;
    private RenderTexture _Buoyancy;
    private RenderTexture _New_Theta;
    private RenderTexture _New_Qv;
    private RenderTexture _New_Qc;

    public RenderTexture QcTexture => _Qc;

    // Kernels
    private int _initializeSimulation,
                _applyBoundaryConditions,
                _advectCenter,
                _advectVelocity,
                _computeVorticity,
                _computeBuoyancy,
                _accelerate,
                _updateParameters,
                _computeDivergence,
                _solvePressure,
                _addPressureToVelocity,
                _debugValues,
                _debugValue;

    void Start()
    {
        InitializeBuffers();
        InitializeKernels();
        BakeObstacles();
        InitializeSimulation();
    }

    void InitializeSimulation()
    {
        SetUniformVariables();
        computeShader.SetTexture(_initializeSimulation, "RW_U", _U);
        computeShader.SetTexture(_initializeSimulation, "RW_Theta", _Theta);
        computeShader.SetTexture(_initializeSimulation, "RW_Qv", _Qv);
        computeShader.SetTexture(_initializeSimulation, "RW_Qc", _Qc);
        Dispatch(_initializeSimulation);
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
        computeShader.SetFloat("RefTemp", referencePotentialTemperature + 273.15f);
        computeShader.SetFloat("VorticityStrength", vorticityStrength);
        computeShader.SetFloat("BuoyancyScale", buoyancyScale);
        computeShader.SetFloat("DomainHeight", transform.localScale.y);
        computeShader.SetFloat("FloorTempBase", floorTempBase);
        computeShader.SetFloat("FloorTempRange", floorTempRange);
        computeShader.SetFloat("FloorHumBase", floorHumidBase);
        computeShader.SetFloat("FloorHumRange", floorHumidRange);
        computeShader.SetFloat("InversionHeight", inversionHeight);
        computeShader.SetFloat("InversionStrength", inversionStrength);
    }

    void DoStep()
    {
        SetUniformVariables();

        // 0. Apply Boundary Conditions
        computeShader.SetTexture(_applyBoundaryConditions, "RW_U", _U);
        computeShader.SetTexture(_applyBoundaryConditions, "RW_Theta", _Theta);
        computeShader.SetTexture(_applyBoundaryConditions, "RW_Qv", _Qv);
        computeShader.SetTexture(_applyBoundaryConditions, "RW_Qc", _Qc);

        if (temperatureMap != null) computeShader.SetTexture(_applyBoundaryConditions, "TemperatureMap", temperatureMap);
        if (humidityMap != null) computeShader.SetTexture(_applyBoundaryConditions, "HumidityMap", humidityMap);

        Dispatch(_applyBoundaryConditions);

        LogValue(_Theta, "[0] Theta");

        // if (enableDebug)
        // {
        //     computeShader.SetVector("DebugPoint", new UnityEngine.Vector4(debugPoint.x, debugPoint.y, debugPoint.z, 0));

        //     computeShader.SetTexture(_debugValues, "R_U", _U);
        //     computeShader.SetTexture(_debugValues, "R_Theta", _Theta);
        //     computeShader.SetTexture(_debugValues, "R_p", _p);
        //     computeShader.SetTexture(_debugValues, "R_Qv", _Qv);
        //     computeShader.SetTexture(_debugValues, "R_Qc", _Qc);
        //     computeShader.SetBuffer(_debugValues, "DebugOutput", _debugBuffer);

        //     computeShader.Dispatch(_debugValues, 1, 1, 1);

        //     _debugBuffer.GetData(_debugDataArray);
        //     DebugData d = _debugDataArray[0];
        //     Debug.Log($"[CloudSim Debug] Pos: {debugPoint} | Vel: {d.velocity} | T: {d.temperature:F2} | P: {d.pressure:F2} | Qv: {d.qv:F4} | Qc: {d.qc:F4} | B: {d.buoyancy:F4} | RefT: {d.refTemp:F2} | ThetaV: {d.thetaV:F2}");
        // }

        // 1. Advect Temperature
        // R_Theta, R_U -> RW_ThetaAdvected
        computeShader.SetTexture(_advectCenter, "R_Quantity", _Theta);
        computeShader.SetTexture(_advectCenter, "R_U", _U);
        computeShader.SetTexture(_advectCenter, "RW_QuantityAdvected", _ThetaAdvected);
        Dispatch(_advectCenter);

        LogValue(_ThetaAdvected, "[1] ThetaAdvected");

        // 2. Advect Mixing Ratios
        // R_Qv, R_Qc, R_U -> RW_QvAdvected, RW_QcAdvected
        computeShader.SetTexture(_advectCenter, "R_Quantity", _Qv);
        computeShader.SetTexture(_advectCenter, "R_U", _U);
        computeShader.SetTexture(_advectCenter, "RW_QuantityAdvected", _QvAdvected);
        Dispatch(_advectCenter);

        LogValue(_QvAdvected, "[2] QvAdvected");

        computeShader.SetTexture(_advectCenter, "R_Quantity", _Qc);
        computeShader.SetTexture(_advectCenter, "R_U", _U);
        computeShader.SetTexture(_advectCenter, "RW_QuantityAdvected", _QcAdvected);
        Dispatch(_advectCenter);

        LogValue(_QcAdvected, "[3] QcAdvected");

        // 3. Advect Velocity
        // R_U -> RW_UAdvected
        computeShader.SetTexture(_advectVelocity, "R_U", _U);
        computeShader.SetTexture(_advectVelocity, "RW_UAdvected", _UAdvected);
        Dispatch(_advectVelocity);

        LogValue(_UAdvected, "[4] UAdvected");

        // 4. Compute Vorticity
        // R_U -> RW_Vorticity
        computeShader.SetTexture(_computeVorticity, "R_U", _U);
        computeShader.SetTexture(_computeVorticity, "RW_Vorticity", _Vorticity);
        Dispatch(_computeVorticity);

        LogValue(_Vorticity, "[5] Vorticity");

        // 5. Compute Buoyancy
        // R_Theta, R_Qv, R_Qc -> RW_Buoyancy
        computeShader.SetTexture(_computeBuoyancy, "R_Theta", _Theta);
        computeShader.SetTexture(_computeBuoyancy, "R_Qv", _Qv);
        computeShader.SetTexture(_computeBuoyancy, "R_Qc", _Qc);
        computeShader.SetTexture(_computeBuoyancy, "RW_Buoyancy", _Buoyancy);
        Dispatch(_computeBuoyancy);

        // 6. Accelerate
        // RW_UAdvected, RW_Vorticity, RW_Buoyancy -> RW_U (Intermediate Velocity)
        computeShader.SetTexture(_accelerate, "R_UAdvected", _UAdvected);
        computeShader.SetTexture(_accelerate, "R_Vorticity", _Vorticity);
        computeShader.SetTexture(_accelerate, "R_Buoyancy", _Buoyancy);
        computeShader.SetTexture(_accelerate, "RW_U", _AcceleratedU);
        Dispatch(_accelerate);

        LogValue(_AcceleratedU, "[6] AcceleratedU");

        // 7. Update Parameters
        // RW_ThetaAdvected, R_p, R_Theta, RW_QvAdvected, RW_QcAdvected -> RW_Theta, RW_Qv, RW_Qc (Final for this step)
        computeShader.SetTexture(_updateParameters, "R_ThetaAdvected", _ThetaAdvected);
        computeShader.SetTexture(_updateParameters, "R_p", _p);
        computeShader.SetTexture(_updateParameters, "R_Theta", _Theta);
        computeShader.SetTexture(_updateParameters, "R_QvAdvected", _QvAdvected);
        computeShader.SetTexture(_updateParameters, "R_QcAdvected", _QcAdvected);
        computeShader.SetTexture(_updateParameters, "RW_Theta", _New_Theta);
        computeShader.SetTexture(_updateParameters, "RW_Qv", _New_Qv);
        computeShader.SetTexture(_updateParameters, "RW_Qc", _New_Qc);
        Dispatch(_updateParameters);
        Swap(ref _Theta, ref _New_Theta);
        Swap(ref _Qv, ref _New_Qv);
        Swap(ref _Qc, ref _New_Qc);

        LogValue(_Theta, "[7] Theta");
        LogValue(_Qv, "[7] Qv");
        LogValue(_Qc, "[7] Qc");

        // 7.5 Compute Divergence
        computeShader.SetTexture(_computeDivergence, "R_U", _AcceleratedU);
        computeShader.SetTexture(_computeDivergence, "RW_Divergence", _Divergence);
        Dispatch(_computeDivergence);

        LogValue(_Divergence, "[7.5] Divergence");

        // 7.6 Solve Pressure (Jacobi Iteration)
        // R_p, R_Divergence -> RW_p
        computeShader.SetTexture(_solvePressure, "R_Divergence", _Divergence);
        for (int i = 0; i < pressureIterations; i++)
        {
            computeShader.SetTexture(_solvePressure, "R_p", _p);
            computeShader.SetTexture(_solvePressure, "RW_p", _pWrite);
            Dispatch(_solvePressure);
            Swap(ref _p, ref _pWrite);
        }

        LogValue(_p, "[7.6] p");

        // 8. Add Pressure To Velocity
        // R_p (Final), RW_U (Unprojected) -> R_U (Final Projected Velocity for next frame)
        computeShader.SetTexture(_addPressureToVelocity, "R_p", _p);
        computeShader.SetTexture(_addPressureToVelocity, "R_U", _AcceleratedU);
        computeShader.SetTexture(_addPressureToVelocity, "RW_U", _U);
        Dispatch(_addPressureToVelocity);

        LogValue(_U, "[8] U");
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
        Vector3 domainSize = transform.localScale;
        _dx = domainSize.y / resolutionY;

        // Ensure cubic cells
        _Resolution = new Vector3Int(
            Mathf.RoundToInt(domainSize.x / _dx),
            resolutionY,
            Mathf.RoundToInt(domainSize.z / _dx)
        );

        Debug.Log($"[CloudSim] Initialized Grid: {_Resolution} with CellSize: {_dx}m for Domain: {domainSize}");

        _Theta = CreateBuffer(RenderTextureFormat.RFloat);
        _Qv = CreateBuffer(RenderTextureFormat.RFloat);
        _Qc = CreateBuffer(RenderTextureFormat.RFloat);
        _U = CreateBuffer(RenderTextureFormat.ARGBFloat);
        _p = CreateBuffer(RenderTextureFormat.RFloat);
        _pWrite = CreateBuffer(RenderTextureFormat.RFloat);
        _Divergence = CreateBuffer(RenderTextureFormat.RFloat);
        _ThetaAdvected = CreateBuffer(RenderTextureFormat.RFloat);
        _QvAdvected = CreateBuffer(RenderTextureFormat.RFloat);
        _QcAdvected = CreateBuffer(RenderTextureFormat.RFloat);
        _UAdvected = CreateBuffer(RenderTextureFormat.ARGBFloat);
        _Vorticity = CreateBuffer(RenderTextureFormat.ARGBFloat);
        _Buoyancy = CreateBuffer(RenderTextureFormat.RFloat);
        _New_Theta = CreateBuffer(RenderTextureFormat.RFloat);
        _New_Qc = CreateBuffer(RenderTextureFormat.RFloat);
        _New_Qv = CreateBuffer(RenderTextureFormat.RFloat);
        _AcceleratedU = CreateBuffer(RenderTextureFormat.ARGBFloat);

        _singleFloatBuffer = new ComputeBuffer(1, 4); // 4 bytes for one float
        _debugBuffer = new ComputeBuffer(1, 40); // 40 bytes stride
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
        _initializeSimulation = computeShader.FindKernel("InitializeSimulation");
        _applyBoundaryConditions = computeShader.FindKernel("ApplyBoundaryConditions");
        _advectCenter = computeShader.FindKernel("AdvectCenter");
        _advectVelocity = computeShader.FindKernel("AdvectVelocity");
        _computeVorticity = computeShader.FindKernel("ComputeVorticity");
        _computeBuoyancy = computeShader.FindKernel("ComputeBuoyancy");
        _accelerate = computeShader.FindKernel("Accelerate");
        _updateParameters = computeShader.FindKernel("UpdateParameters");
        _computeDivergence = computeShader.FindKernel("ComputeDivergence");
        _solvePressure = computeShader.FindKernel("SolvePressure");
        _addPressureToVelocity = computeShader.FindKernel("AddPressureToVelocity");
        _debugValues = computeShader.FindKernel("DebugValues");
        _debugValue = computeShader.FindKernel("DebugValue");
    }

    void BakeObstacles()
    {
        if (obstacleMap != null) Destroy(obstacleMap);
        obstacleMap = new Texture3D(_Resolution.x, _Resolution.y, _Resolution.z, TextureFormat.RHalf, false);
        obstacleMap.wrapMode = TextureWrapMode.Clamp;
        obstacleMap.filterMode = FilterMode.Point; // We want hard boundaries

        Color[] colors = new Color[_Resolution.x * _Resolution.y * _Resolution.z];

        Vector3 containerSize = transform.lossyScale;
        Vector3 containerMin = transform.position - containerSize * 0.5f;
        Vector3 voxelSize = new Vector3(containerSize.x / _Resolution.x, containerSize.y / _Resolution.y, containerSize.z / _Resolution.z);
        // Radius: slightly larger than half-voxel to ensure coverage, but not too large to bleed
        float checkRadius = Mathf.Min(voxelSize.x, Mathf.Min(voxelSize.y, voxelSize.z)) * 0.55f;
        for (int z = 0; z < _Resolution.z; z++)
        {
            for (int y = 0; y < _Resolution.y; y++)
            {
                for (int x = 0; x < _Resolution.x; x++)
                {
                    // Center of voxel
                    Vector3 localPos = new Vector3((x + 0.5f) * voxelSize.x, (y + 0.5f) * voxelSize.y, (z + 0.5f) * voxelSize.z);
                    Vector3 worldPos = containerMin + localPos;

                    bool hit = Physics.CheckSphere(worldPos, checkRadius, obstacleLayer);

                    int idx = x + y * _Resolution.x + z * _Resolution.x * _Resolution.y;
                    // White = Obstacle, Black = Empty
                    colors[idx] = hit ? new Color(1, 0, 0, 0) : new Color(0, 0, 0, 0);
                }
            }
        }

        obstacleMap.SetPixels(colors);
        obstacleMap.Apply();

        // Pass to Compute
        computeShader.SetTexture(_applyBoundaryConditions, "ObstacleMap", obstacleMap);
    }

    void OnDestroy()
    {
        if (_singleFloatBuffer != null) _singleFloatBuffer.Release();
        if (_Theta != null) _Theta.Release();
        if (_Qv != null) _Qv.Release();
        if (_Qc != null) _Qc.Release();
        if (_U != null) _U.Release();
        if (_p != null) _p.Release();
        if (_pWrite != null) _pWrite.Release();
        if (_Divergence != null) _Divergence.Release();
        if (_ThetaAdvected != null) _ThetaAdvected.Release();
        if (_QvAdvected != null) _QvAdvected.Release();
        if (_QcAdvected != null) _QcAdvected.Release();
        if (_UAdvected != null) _UAdvected.Release();
        if (_Vorticity != null) _Vorticity.Release();
        if (_Buoyancy != null) _Buoyancy.Release();
        if (_New_Theta != null) _New_Theta.Release();
        if (_New_Qv != null) _New_Qv.Release();
        if (_New_Qc != null) _New_Qc.Release();
        if (_AcceleratedU != null) _AcceleratedU.Release();
    }

    void OnDrawGizmos()
    {
        if (enableDebug)
        {
            Gizmos.color = Color.red;
            // Calculate the world position of the bottom-most negative corner (0,0,0 in grid coordinates)
            // Assuming transform.position is the center of the simulation volume.
            Vector3 worldCorner = transform.position - transform.localScale * 0.5f;

            // Assuming _debugDataArray[0].position holds the grid coordinates of the cell to highlight
            // and that DebugData has a public Vector3Int field named 'position'.
            // Calculate cell size dynamically for gizmos
            float localCellSize = transform.localScale.y / resolutionY;

            Vector3Int debugGridPoint = debugPoint;
            Vector3 debugCellCenter = worldCorner + (Vector3)debugGridPoint * localCellSize + Vector3.one * localCellSize * 0.5f;
            Gizmos.DrawWireCube(debugCellCenter, Vector3.one * localCellSize);
        }
    }

    void LogValue(RenderTexture _Value, string description)
    {
        if (!enableDebug) return;
        computeShader.SetTexture(_debugValue, "R_Value", _Value);
        computeShader.SetBuffer(_debugValue, "DebugBuffer", _singleFloatBuffer);
        computeShader.SetVector("DebugPoint", new UnityEngine.Vector4(debugPoint.x, debugPoint.y, debugPoint.z, 0));
        Dispatch(_debugValue);

        float[] value = new float[1];
        _singleFloatBuffer.GetData(value);
        Debug.Log(description + ": " + value[0]);
    }
}
