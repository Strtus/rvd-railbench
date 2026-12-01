from rvd_railnode.profile import validate

# Synthetic register map; it does not describe any real installation.
PROFILE = validate({
    "driver": "modbus",
    "modbus": {"host": "plc.invalid", "d_base": 1000, "m_base": 100},
    "interlock": {"identity": {"d": 9, "value": 42}, "emergency_m": 0},
    "axes": {
        "x": {"type": "pulse", "target_d": 10, "speed_d": 11, "encoder_d": 12, "start_m": 3, "stop_m": 40,
              "scale": 1e-4, "zero": 0, "min_count": 0, "max_count": 100000, "max_speed": 0.2, "tolerance": 1e-3},
        "z": {"type": "servo", "target_d": 20, "speed_d": 21, "encoder_d": 22, "enable_m": 50, "stop_m": 52,
              "quickstop_m": 51, "enabled_d": 23, "closed_d": 24, "pending_d": 25, "sample_count_d": 26,
              "scale": 1e-5, "zero": 50000, "min_count": 50000, "max_count": 90000, "max_speed": 0.05,
              "tolerance": 1e-4, "ready": [{"d": 27, "value": 2}]},
    },
})
