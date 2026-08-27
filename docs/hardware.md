# Hardware integration

`enterprise_arm_hardware::IArmTransport` is the vendor boundary. Implement it using a documented SDK or protocol, including configuration, activation, bounded read/write, communication health and independent E-stop input. Replace `NullTransport`, add integration tests, and only then set `allow_activation=true` in a private hardware Xacro overlay.

Do not edit planning or application packages for a new transport. The plugin must continue exposing the six position commands and position/velocity/effort states expected by `ros2_control`.

Required acceptance work includes drive-state mapping, units and sign verification, watchdog behavior, deterministic timeouts, limit consistency, fault injection, restart recovery, HIL testing, risk assessment, and safety-system validation. Ethernet/IP, PROFINET, Modbus TCP, CANopen, EtherCAT and proprietary TCP are possible adapters; no packet format is provided or assumed here.
