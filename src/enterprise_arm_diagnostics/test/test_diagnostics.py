from enterprise_arm_diagnostics.diagnostics_node import memory_available_megabytes


def test_memory_probe_is_nonnegative_when_supported():
    value = memory_available_megabytes()
    assert value is None or value >= 0.0
