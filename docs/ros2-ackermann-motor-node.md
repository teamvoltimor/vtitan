ROS2 Ackermann motor node

ROS2 lifecycle node for Ackermann motor control with selectable actuator backends.

Run on: Raspberry Pi Zero (connected to Raspberry Pi 5 via network)

Steering and drive are independent backends, chosen at runtime:
    - Default: servo steering + L298N/BTS7960 drive H-bridge, each paired
      with an independently-wired quadrature encoder
      (``src.hardware.motors.encoder``) for closed-loop RPM control via
      ``ClosedLoopDrive``. The encoder is a separate physical part from the
      H-bridge, so it is wired the same way regardless of which H-bridge is
      selected.
    - Build HAT: one combined steering+drive object, reused for both sides.
      Needs no external encoder -- its LEGO motors report their own
      position/speed through the Build HAT protocol.

Hardware connects in on_configure() and command handling starts in
on_activate(), matching the driver lifecycle pattern used by every hardware
node in this package (see button_node.py for the reference implementation).
Safety-critical: on_deactivate(), on_cleanup(), on_shutdown() and
destroy_node() all route through _stop_motors_safely() so the motors are
always commanded to stop and steering re-centered, regardless of which
teardown path the node takes.

Usage:
    ros2 run vtitan_drivers ackermann_motor_node

Topics:
    Subscribed:
        - /ackermann_cmd (ackermann_msgs/AckermannDriveStamped) - Ackermann drive commands
    Published:
        - /motor/steering_position (std_msgs/Float32) - Current steering position in degrees
        - /motor/drive_speed (std_msgs/Float32) - Current drive speed in degrees/s
        - /motor/status (diagnostic_msgs/DiagnosticStatus) - Motor status diagnostics
        - /joint_states (sensor_msgs/JointState) - Wheel angle + rate and steering
          angle, in SI units. Carries a header timestamp and an accumulating
          wheel angle, neither of which the Float32 topics above can express;
          wheel distance is angle x wheel radius. Published alongside them
          rather than replacing them, because drive_speed and steering_position
          are telemetry payload fields reaching the proto, OpenAPI contract and
          frontend dials.

Environment Variables:
    Note the DOUBLE underscore in the MOTOR_* names: they are nested
    pydantic-settings fields (Config.steering / Config.drive), so the
    delimiter is ``__``. ``MOTOR_DRIVE_REVERSED`` (single) is silently
    ignored; it must be ``MOTOR_DRIVE__REVERSED``.

    STEERING_BACKEND: servo | build_hat (default: servo)
    DRIVE_BACKEND: l298n | bts7960 | build_hat (default: l298n)
    MOTOR_STEERING__OFFSET: Steering center angle offset in degrees
    MOTOR_STEERING__MAX_STEERING_ANGLE: Maximum steering angle in degrees
    MOTOR_STEERING__REVERSED: Invert steering direction
    MOTOR_DRIVE__REVERSED: Invert drive motor direction (true on this robot --
        see .env.example and src/python/docs/sensor-verification.md)
    MOTOR_DRIVE__MIN_SPEED / MOTOR_DRIVE__MAX_SPEED: Drive speed clamp
    MOTOR_DRIVE__SPEED_SCALE: motor_speed = velocity_m_s * scale
    See src.hardware.motors.config.Config for the full set and defaults.

    H-bridge/encoder pin numbers are NOT read here -- they live on
    L298nPwmConfig/Bts7960PwmConfig/EncoderConfig (TOML + env, same pattern
    as the servo's ServoConfig.gpio_pin):
        L298N drive pins: src/config/hardware/motors/l298n.toml
            (env: L298N_PWM_PWM_PIN, L298N_PWM_DIR_A_PIN, L298N_PWM_DIR_B_PIN)
        BTS7960 drive pins: src/config/hardware/motors/bts7960.toml
            (env: BTS7960_PWM_FORWARD_PWM_PIN, BTS7960_PWM_REVERSE_PWM_PIN,
            BTS7960_PWM_R_EN_PIN, BTS7960_PWM_L_EN_PIN; see
            docs/bts7960-ibt2-wiring.md)
        Encoder pins (either H-bridge backend): src/config/hardware/motors/encoder.toml
            (env: ENCODER_PIN_A, ENCODER_PIN_B)
    Servo steering: SERVO_* (see src.hardware.motors.servo.config.ServoConfig)
    Build HAT (when selected): MOTOR_STEERING__PORT, MOTOR_DRIVE__PORT, ...
