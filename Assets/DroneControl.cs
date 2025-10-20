using UnityEngine;

[RequireComponent(typeof(Rigidbody2D))]
public class DroneControl : MonoBehaviour
{
    // PID helper ported from the Python example
    [System.Serializable]
    public class PID
    {
        public float kp;
        public float ki;
        public float kd;
        public float maxOut;
        public float minOut;

        private float _integral;
        private float _prevError;
        private bool _hasPrev;

        public PID(float kp, float ki, float kd, float maxOut, float minOut)
        {
            this.kp = kp;
            this.ki = ki;
            this.kd = kd;
            this.maxOut = maxOut;
            this.minOut = minOut;
        }

        public float Compute(float error, float dt)
        {
            if (dt <= 0f) dt = Time.fixedDeltaTime;

            _integral += error * dt;

            float derivative = 0f;
            if (_hasPrev)
            {
                derivative = (error - _prevError) / dt;
            }
            _prevError = error;
            _hasPrev = true;

            float output = kp * error + ki * _integral + kd * derivative;
            if (output > maxOut) output = maxOut;
            if (output < minOut) output = minOut;
            return output;
        }

        public void Reset()
        {
            _integral = 0f;
            _prevError = 0f;
            _hasPrev = false;
        }
    }

    private Rigidbody2D rb;

    [Header("Thruster model")]
    [Tooltip("Force produced per 1.0 unit of thruster input (Newtons).")]
    public float forcePerUnit = 10f;
    [Tooltip("Torque produced per 1.0 unit of left-right thruster difference (N·m).")]
    public float torquePerUnit = 1.5f;
    [Tooltip("Invert torque sign if it spins the wrong way for your setup.")]
    public bool invertTorque = false;
    [Tooltip("Invert thrust direction if it pushes the wrong way for your setup.")]
    public bool invertThrust = false;

    [Tooltip("Baseline thruster input per side to hover (auto-computed on Start if <= 0).")]
    public float thrusterMean = -1f; // auto if <= 0

    [Header("Action scaling (from Python)")]
    public float thrusterAmplitude = 0.04f;
    public float diffAmplitude = 0.003f;

    [Header("Actuation model")]
    [Tooltip("If true, apply forces at left/right arm positions; otherwise apply a single net force plus torque.")]
    public bool usePerThrusterForces = true;
    [Tooltip("Half-distance between left and right thrusters (meters).")]
    public float armLength = 0.5f;

    [Header("PID gains (mirroring Python)")]
    public PID xPID = new PID(0.2f, 0f, 0.2f, 25f, -25f);
    public PID aPID = new PID(0.02f, 0f, 0.01f, 1f, -1f);
    public PID yPID = new PID(2.5f, 0f, 1.5f, 100f, -100f);
    public PID ydPID = new PID(1f, 0f, 0f, 1f, -1f);

    [Header("Target")]
    public bool useMouseAsTarget = true;
    public Transform explicitTarget; // optional override

    [Header("Debug/Visuals")]
    public bool drawDebug = true;
    public Color errorColor = new Color(1f, 0.4f, 0.2f, 1f);
    public Color velColor = new Color(0.2f, 0.8f, 1f, 1f);
    public float gizmoScale = 1f;

    private Vector3 targetWorld;

    void Start()
    {
        rb = GetComponent<Rigidbody2D>();

        // Auto-compute hover mean based on gravity and chosen force scaling
        if (thrusterMean <= 0f)
        {
            float g = Mathf.Abs(Physics2D.gravity.y);
            float totalHoverUnits = (rb.mass * g) / Mathf.Max(forcePerUnit, 1e-4f);
            thrusterMean = totalHoverUnits * 0.5f; // per side
        }
    }

    void Update()
    {
        // Pick target
        if (!useMouseAsTarget && explicitTarget != null)
        {
            targetWorld = explicitTarget.position;
        }
        else
        {
            var cam = Camera.main;
            if (cam != null)
            {
                Vector3 mp = Input.mousePosition;
                mp.z = Mathf.Abs(cam.transform.position.z - transform.position.z);
                targetWorld = cam.ScreenToWorldPoint(mp);
                targetWorld.z = transform.position.z; // keep in 2D plane
            }
            else
            {
                targetWorld = transform.position; // fallback
            }
        }
    }

    void FixedUpdate()
    {
        float dt = Time.fixedDeltaTime;

        // Measurements in world space
        Vector2 pos = rb.position;
        Vector2 error = (Vector2)targetWorld - pos; // object -> mouse
        float error_x = error.x;
        float error_y = error.y;

    Vector2 v = rb.linearVelocity;
        float xd = v.x;
        float yd = v.y;

        // Angle around Z in radians; Unity stores degrees
        float a = rb.rotation * Mathf.Deg2Rad;
        float ad = rb.angularVelocity * Mathf.Deg2Rad; // deg/s -> rad/s

        // PID logic mirroring the provided Python
        float ac = xPID.Compute(-error_x, dt);
        float error_a = ac - a;
        float action1 = aPID.Compute(-error_a, dt);

    float ydc = yPID.Compute(error_y, dt);
    float error_yd = ydc - yd;
    float action0 = ydPID.Compute(error_yd, dt);

        float thruster_left = thrusterMean;
        float thruster_right = thrusterMean;

        thruster_left += action0 * thrusterAmplitude;
        thruster_right += action0 * thrusterAmplitude;
        thruster_left += action1 * diffAmplitude;
        thruster_right -= action1 * diffAmplitude;

        // Optional clamp to avoid negative thrusters
        thruster_left = Mathf.Max(0f, thruster_left);
        thruster_right = Mathf.Max(0f, thruster_right);

        // Make thrusters go not more than twice the mean
        thruster_left = Mathf.Min(thruster_left, thrusterMean * 2f);
        thruster_right = Mathf.Min(thruster_right, thrusterMean * 2f);

        // Apply to physics
        float totalForceUnits = thruster_left + thruster_right;
        float diffUnits = thruster_left - thruster_right;

        // Thrust direction follows the drone's local 'up' (rotates with body)
        Vector2 thrustDir = invertThrust ? -(Vector2)transform.up : (Vector2)transform.up;

        if (usePerThrusterForces)
        {
            // Apply separate forces at left/right thruster positions
            Vector2 com = rb.worldCenterOfMass;
            Vector2 leftPos = com + (Vector2)(-transform.right * armLength);
            Vector2 rightPos = com + (Vector2)(transform.right * armLength);

            Vector2 leftForce = thrustDir * (thruster_left * forcePerUnit);
            Vector2 rightForce = thrustDir * (thruster_right * forcePerUnit);

            rb.AddForceAtPosition(leftForce, leftPos, ForceMode2D.Force);
            rb.AddForceAtPosition(rightForce, rightPos, ForceMode2D.Force);
        }
        else
        {
            // Single net force and explicit torque
            rb.AddForce(thrustDir * (totalForceUnits * forcePerUnit), ForceMode2D.Force);
            float tSign = invertTorque ? -1f : 1f;
            rb.AddTorque(diffUnits * torquePerUnit * tSign, ForceMode2D.Force);
        }
    
    }

    void OnDrawGizmos()
    {
        if (!drawDebug) return;

        // Draw error vector
        Gizmos.color = errorColor;
        Vector3 from = Application.isPlaying ? (Vector3)rb.position : transform.position;
        Vector3 to = targetWorld;
        Gizmos.DrawLine(from, to);
        Gizmos.DrawSphere(to, 0.05f * gizmoScale);

        // Draw velocity
        if (Application.isPlaying)
        {
            Gizmos.color = velColor;
            Vector3 velEnd = from + (Vector3)(rb.linearVelocity) * 0.2f * gizmoScale;
            Gizmos.DrawLine(from, velEnd);
        }
    }
}
