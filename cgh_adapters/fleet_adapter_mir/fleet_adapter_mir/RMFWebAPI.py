import requests
import json
from enum import Enum
from urllib.error import HTTPError


class AlertCategory(str, Enum):
    MISSING = 'missing'
    WRONG = 'wrong'


class AlertTier(str, Enum):
    WARNING = 'warning'
    ERROR = 'error'


class RMFWebAPI:
    def __init__(self, url, port):
        self.prefix = f'http://{url}:{port}/'
        self.connected = False
        self.headers = {}
        self.timeout = 5.0
        self.debug = False

        # Test connectivity
        try:
            response = requests.get(self.prefix + 'delivery_alerts', headers=self.headers, timeout=self.timeout)
            self.connected = True
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")

    def post_alert(self, category: AlertCategory, tier: AlertTier, task_id: str, message=None):
        if not self.connected:
            return
        url = f'delivery_alerts/?category={category.value}&tier={tier.value}&task_id={task_id}&message={message}'
        try:
            response = requests.post(self.prefix + url, headers=self.headers, timeout=self.timeout)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")
        return None

    def get_alert_action(self, alert_id):
        if not self.connected:
            return

        try:
            response = requests.get(self.prefix + f'delivery_alerts/{alert_id}', headers=self.headers, timeout=self.timeout)
            return response.json()
        except HTTPError as http_err:
            print(f"HTTP error: {http_err}")
        except Exception as err:
            print(f"Other error: {err}")
        return None
