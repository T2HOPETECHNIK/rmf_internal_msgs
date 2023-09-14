import requests
import json
import enum
from urllib.error import HTTPError


class AlertTypes(enum.IntEnum):
    WARNING = 0
    ERROR = 1


class RMFWebAPI:
    def __init__(self):
        # dummy init first
        self.connected = False
        return
    # def __init__(self, prefix, headers, timeout=10.0, debug=False):
    #     #HTTP connection
    #     self.prefix =  prefix
    #     self.debug = False
    #     self.headers = headers
    #     self.timeout = timeout
    #     self.connected = False

        # Test connectivity
        try:
            response = requests.get(self.prefix + 'wifi/connections', headers=self.headers, timeout=self.timeout)
            self.connected = True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def post_alert(self):
        if not self.connected:
            return
        try:
            response = requests.get(self.prefix + f'status', headers=self.headers, timeout=self.timeout)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def publish_alert(self, alert_type: AlertTypes, message=None):
        # TODO: returns an alert ID to be stored in Pickup()
        pass

    def check_user_response(self, alert_id=None):
        if alert_id is None:
            return None
        pass
