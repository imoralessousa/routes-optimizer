import pytest

from common.validation import (
    find_skipped_nodes,
    parse_clock,
    validate_address,
    validate_coordinates,
    validate_square_matrix,
    validate_vehicle_count,
)


def test_validate_vehicle_count_rejects_non_positive_values():
    with pytest.raises(ValueError):
        validate_vehicle_count(0)
    with pytest.raises(ValueError):
        validate_vehicle_count("invalid")


def test_validate_address_strips_whitespace():
    assert validate_address("  Madrid  ") == "Madrid"


def test_validate_address_rejects_empty_value():
    with pytest.raises(ValueError):
        validate_address(" ")


def test_validate_coordinates_accepts_valid_coordinates():
    assert validate_coordinates([[-3.70379, 40.41678]])


def test_validate_coordinates_rejects_invalid_range():
    assert not validate_coordinates([[181, 40]])


def test_validate_square_matrix_rejects_none_and_negative_values():
    assert not validate_square_matrix([[0, None], [1, 0]])
    assert not validate_square_matrix([[0, -1], [1, 0]])


def test_validate_square_matrix_accepts_complete_matrix():
    assert validate_square_matrix([[0, 10], [10, 0]], 2)


def test_parse_clock():
    assert parse_clock("09:30") == 570
    with pytest.raises(ValueError):
        parse_clock("24:00")


def test_find_skipped_nodes_excludes_the_depot():
    routes = [[0, 1, 0], [0, 3, 0]]

    assert find_skipped_nodes(routes, 5) == [2, 4]
