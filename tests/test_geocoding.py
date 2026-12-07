from common.geocoding import geocode_address


class FakeORSClient:
    def __init__(self, response):
        self.response = response

    def pelias_search(self, text):
        return self.response


def test_geocode_address_returns_lng_lat():
    client = FakeORSClient(
        {
            "features": [
                {"geometry": {"coordinates": [-3.70379, 40.41678]}}
            ]
        }
    )

    assert geocode_address(client, "Madrid") == [-3.70379, 40.41678]


def test_geocode_address_returns_none_for_empty_result():
    client = FakeORSClient({"features": []})

    assert geocode_address(client, "Address") is None
