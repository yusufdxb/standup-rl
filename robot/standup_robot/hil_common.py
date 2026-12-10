"""Shared mock-mode configuration for hardware-in-the-loop tests."""

MOCK_CFG = {"imu_backend": "mock", "servo_backend": "mock", "control_hz": 50, "comm_timeout_ms": 1000,
            "comm_loss_action": "disarm",
            "servo": [{"min_rad": -1.4, "max_rad": 1.4, "max_rate": 6.0},
                      {"min_rad": -1.4, "max_rad": 1.4, "max_rate": 6.0}]}
