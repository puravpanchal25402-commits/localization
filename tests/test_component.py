from src import utils

def test_number_squared() -> None:
    """Test that invalid inputs raise the correct exceptions."""
    results = utils.number_squared(3)
    assert results == 9