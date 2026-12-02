import pytest

from roundabout_row.config_io import update_ros_parameters_file


def test_update_ros_parameters_file_preserves_other_sections_and_comments(tmp_path):
    config = tmp_path / "roundabout.yaml"
    config.write_text(
        "right_of_way_node:\n"
        "  ros__parameters:\n"
        "    exit_row: 0.70\n"
        "centroid_detector_node:\n"
        "  ros__parameters:\n"
        "    crop_width: 0.7 # keep this comment\n"
        "tape_detector_node:\n"
        "  ros__parameters:\n"
        "    exit_hsv_lo: [95, 120, 70] # blue tape\n",
        encoding="utf-8",
    )

    update_ros_parameters_file(config, "centroid_detector_node", {"crop_width": 0.65})
    update_ros_parameters_file(config, "tape_detector_node", {"exit_hsv_lo": [100, 110, 80]})

    saved = config.read_text(encoding="utf-8")
    assert "    exit_row: 0.70\n" in saved
    assert "    crop_width: 0.6500 # keep this comment\n" in saved
    assert "    exit_hsv_lo: [100, 110, 80] # blue tape\n" in saved


def test_update_ros_parameters_file_reports_missing_parameters(tmp_path):
    config = tmp_path / "roundabout.yaml"
    config.write_text("tape_detector_node:\n  ros__parameters:\n    exit_hsv_hi: [1, 2, 3]\n", encoding="utf-8")

    with pytest.raises(ValueError, match="missing_parameter"):
        update_ros_parameters_file(config, "tape_detector_node", {"missing_parameter": 0.2})
